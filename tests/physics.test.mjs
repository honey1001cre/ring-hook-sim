import test from 'node:test';
import assert from 'node:assert/strict';

import {
  FIXED_DT,
  R,
  rRing,
  L_CHAIN,
  PLATE_W,
  PLATE_H,
  BOUND_X_MAX,
  BOUND_Z_MIN,
  MAX_RING_VEL,
  MAX_RING_OMEGA,
  N_RING_FLOOR,
  WIN_HOLD_SEC,
  floorCos,
  floorSin,
  createRng,
  randn,
  qRot,
  plateLocalToWorld
} from '../src/constants.js';
import {
  createSimState,
  resetPhysics,
  startMoveX,
  stopMoveX,
  startMoveZ,
  stopMoveZ,
  stepSub,
  stepDemo,
  advanceSimulation,
  getHeadLowY,
  getEstimatedTopFloatCm
} from '../src/physics.js';

function cloneIdealState(seed = 42) {
  const S = createSimState({ rng: createRng(seed) });
  S.nResid = 0;
  S.nJitter = 0;
  S.nVib = 0;
  S.nTwist = 0;
  resetPhysics(S, true);
  return S;
}

test('1. 固定480Hzアキュムレータ：30fps / 60fps / 120fps / 0.3xスローで同一経過時間の物理が一致する', () => {
  const runAtFrameDt = (frameDt, totalSimTime) => {
    const S = cloneIdealState(101);
    S.vx = 18.0;
    S.vz = -7.0;
    let elapsed = 0;
    while (elapsed < totalSimTime - 1e-12) {
      const dt = Math.min(frameDt, totalSimTime - elapsed);
      advanceSimulation(S, dt);
      elapsed += dt;
    }
    return S;
  };

  const s60 = runAtFrameDt(1 / 60, 0.5);
  const s30 = runAtFrameDt(1 / 30, 0.5);
  const s120 = runAtFrameDt(1 / 120, 0.5);
  const sSlow = runAtFrameDt((1 / 60) * 0.3, 0.5);

  for (const [label, other] of [['30fps', s30], ['120fps', s120], ['0.3xSlow', sSlow]]) {
    assert.ok(Math.abs(s60.px - other.px) < 1e-6, `${label}: px mismatch (${s60.px} vs ${other.px})`);
    assert.ok(Math.abs(s60.py - other.py) < 1e-6, `${label}: py mismatch (${s60.py} vs ${other.py})`);
    assert.ok(Math.abs(s60.pz - other.pz) < 1e-6, `${label}: pz mismatch (${s60.pz} vs ${other.pz})`);
    assert.ok(Math.abs(s60.vx - other.vx) < 1e-5, `${label}: vx mismatch (${s60.vx} vs ${other.vx})`);
  }
});

test('2. 入力ジッター(nJitter)：0のときは厳密にtDelay、正のときは実効ラグが確率変動する', () => {
  const S0 = cloneIdealState(7);
  S0.tDelay = 0.20;
  S0.nJitter = 0;
  startMoveX(S0);
  stopMoveX(S0);
  startMoveZ(S0);
  stopMoveZ(S0);
  assert.equal(S0.effectiveDelay, 0.20);
  assert.equal(S0.stopTauX, 0.08);

  const delays = new Set();
  const S1 = createSimState({ rng: createRng(777) });
  S1.tDelay = 0.20;
  S1.nJitter = 0.06;
  for (let i = 0; i < 12; i++) {
    resetPhysics(S1, true);
    startMoveX(S1);
    stopMoveX(S1);
    startMoveZ(S1);
    stopMoveZ(S1);
    delays.add(Number(S1.effectiveDelay.toFixed(5)));
    assert.ok(S1.effectiveDelay >= 0, 'effectiveDelay must be non-negative');
  }
  assert.ok(delays.size >= 5, `expected jittered delays to vary, got ${delays.size} unique values`);
});

test('3. クーロン摩擦：高摩擦(0.6)は低摩擦(0.1)より明確に速く減速し、発散しない', () => {
  const slideOnPlate = (mu) => {
    const S = cloneIdealState(15);
    S.plateFriction = mu;
    S.hx = 0;
    S.hz = 0;
    S.hy = 12.0;
    S.px = -6.0;
    S.py = rRing;
    S.pz = 6.0;
    S.qx = Math.SQRT1_2;
    S.qy = 0;
    S.qz = 0;
    S.qw = Math.SQRT1_2;
    S.vx = 40.0;
    for (let i = 0; i < 60; i++) stepSub(S, FIXED_DT);
    return S;
  };

  const lowFric = slideOnPlate(0.10);
  const highFric = slideOnPlate(0.60);
  assert.ok(Number.isFinite(lowFric.vx) && Number.isFinite(highFric.vx));
  assert.ok(
    highFric.vx < lowFric.vx - 5.0,
    `expected high friction vx (${highFric.vx}) < low friction vx (${lowFric.vx})`
  );
});

test('4. ねじり復元バネ(yaw)：横倒し特異点とチェーンたるみ状態で暴発・不自然な回転をしない', () => {
  const S = cloneIdealState(33);
  S.hx = 0;
  S.hz = 0;
  S.hy = 12.0;
  S.px = 0;
  S.py = 6.0;
  S.pz = 0;
  S.qx = 0;
  S.qy = 0;
  S.qz = Math.SQRT1_2;
  S.qw = Math.SQRT1_2;
  S.wy = 0;

  for (let i = 0; i < 60; i++) stepSub(S, FIXED_DT);
  assert.ok(Number.isFinite(S.wy), 'wy must remain finite near singularity');
  assert.ok(Math.abs(S.wy) < 1.0, `unexpected yaw blow-up near singularity: wy=${S.wy}`);
});

test('5. NaN回復ガード：plateLift/plateVel や位置へ NaN が混入しても次ステップで有限値へ復帰する', () => {
  const S = cloneIdealState(55);
  S.plateLift = Number.NaN;
  S.plateVel = Number.NaN;
  S.plateTiltX = Number.NaN;
  S.plateTiltZ = Number.NaN;
  S.px = Number.NaN;
  S.vx = Number.NaN;

  stepSub(S, FIXED_DT);

  assert.ok(Number.isFinite(S.plateLift), 'plateLift should recover to finite');
  assert.ok(Number.isFinite(S.plateVel), 'plateVel should recover to finite');
  assert.ok(Number.isFinite(S.plateTiltX) && Number.isFinite(S.plateTiltZ));
  assert.ok(Number.isFinite(S.px) && Number.isFinite(S.py) && Number.isFinite(S.pz));
  assert.ok(Number.isFinite(S.vx) && Number.isFinite(S.vy) && Number.isFinite(S.vz));
  assert.ok(Number.isFinite(S.qx) && Number.isFinite(S.qy) && Number.isFinite(S.qz) && Number.isFinite(S.qw));

  for (let i = 0; i < 20; i++) stepSub(S, FIXED_DT);
  assert.ok(Number.isFinite(S.plateLift) && Number.isFinite(S.plateVel));
});

test('6. 単振り子周期検算：外乱0%・小振幅の自由振動周期が理論第1モード(約1.03s)と整合する', () => {
  const S = cloneIdealState(99);
  S.hx = 0;
  S.hz = 0;
  S.hy = 48.0;
  const theta = 0.12;
  const effLen = L_CHAIN + R;
  S.px = effLen * Math.sin(theta);
  S.py = S.hy - effLen * Math.cos(theta);
  S.pz = 0;
  S.qx = 0;
  S.qy = 0;
  S.qz = Math.sin(theta * 0.5);
  S.qw = Math.cos(theta * 0.5);

  let prevVx = 0;
  const zeroCrossTimes = [];
  for (let i = 1; i <= 480 * 3; i++) {
    stepSub(S, FIXED_DT);
    if (prevVx < 0 && S.vx >= 0) {
      zeroCrossTimes.push(i * FIXED_DT);
    }
    prevVx = S.vx;
  }
  assert.ok(zeroCrossTimes.length >= 2, 'should observe at least 2 full oscillations');
  const period = zeroCrossTimes[1] - zeroCrossTimes[0];
  assert.ok(period > 0.90 && period < 1.15, `expected period ~1.03s, got ${period.toFixed(3)}s`);
});

test('7. リフト獲得判定(v5.0)：非接触や瞬間跳ね上げ抜けは非獲得、4.5cm以上を連続保持して獲得になる', () => {
  // (a) 非接触上昇 -> 非獲得
  const S = cloneIdealState(123);
  S.hx = -20.0;
  S.hz = 20.0;
  S.hy = 32.0;
  S.px = -20.0;
  S.py = 32.0 - L_CHAIN - R;
  S.pz = 20.0;
  S.phase = 'UP';
  for (let i = 0; i < 480 * 3 && S.phase !== 'RESULT'; i++) stepSub(S, FIXED_DT);
  assert.equal(S.phase, 'RESULT');
  assert.equal(S.win, false);
  assert.equal(S.everHookHit, false);

  // (b) 瞬間的に5.0cm浮いたが支えがなく即落下（0.25s保持未達）-> 偽GETにならず非獲得
  const S_drop = cloneIdealState(124);
  S_drop.hy = S_drop.homeY - 0.5;
  S_drop.phase = 'UP';
  S_drop.plateLift = 5.0;
  S_drop.maxLift = 5.0;
  for (let i = 0; i < 480 && S_drop.phase !== 'RESULT'; i++) stepSub(S_drop, FIXED_DT);
  assert.equal(S_drop.phase, 'RESULT');
  assert.equal(S_drop.win, false, 'brief unhooked lift that drops before RESULT must not win');

  // (c) 4.5cm以上を連続 WIN_HOLD_SEC (0.25s) 保持 -> 獲得確定
  const S_hold = cloneIdealState(125);
  S_hold.hy = S_hold.homeY - 4.0;
  S_hold.phase = 'UP';
  const holdSteps = Math.ceil(WIN_HOLD_SEC / FIXED_DT) + 5;
  for (let i = 0; i < holdSteps && S_hold.phase !== 'RESULT'; i++) {
    S_hold.plateLift = 6.0;
    S_hold.plateVel = 0;
    stepSub(S_hold, FIXED_DT);
  }
  assert.equal(S_hold.win, true, 'sustained lift >= 4.5cm for >= WIN_HOLD_SEC must win');
});

test('8. v5.0挙動検算：5mmリング・浮き幅3段プリセット(1.5/2.2/3.0cm)・1秒停止・鎖回転・デモ勝敗', () => {
  assert.equal(rRing, 0.25, 'ring wire diameter should be 5.0mm (rRing = 0.25cm)');
  assert.ok(Math.abs(getEstimatedTopFloatCm(6) - 1.5) < 0.1);
  assert.ok(Math.abs(getEstimatedTopFloatCm(10) - 2.2) < 0.1);
  assert.ok(Math.abs(getEstimatedTopFloatCm(15) - 3.0) < 0.1);

  const S = cloneIdealState(200);
  assert.equal(S.targetAngleDeg, 6);
  assert.equal(S.pauseSec, 1.0);
  S.targetAngleDeg = 0;
  assert.ok(Math.abs(getHeadLowY(S) - (L_CHAIN + rRing)) < 1e-6);

  const S_pause = cloneIdealState(201);
  S_pause.phase = 'PAUSE';
  S_pause.hy = getHeadLowY(S_pause);
  S_pause.timer = 0;
  for (let i = 0; i < 470; i++) stepSub(S_pause, FIXED_DT);
  assert.equal(S_pause.phase, 'PAUSE', 'should remain in PAUSE before 1.0s');
  for (let i = 0; i < 20; i++) stepSub(S_pause, FIXED_DT);
  assert.equal(S_pause.phase, 'UP', 'should transition to UP after 1.0s');

  const S_good = cloneIdealState(202);
  S_good.demo = { type: 'good', step: 'X', timer: 0 };
  let maxYawDeg = 0;
  const v = [0, 0, 0];
  for (let i = 0; i < 480 * 14 && S_good.phase !== 'RESULT'; i++) {
    stepDemo(S_good, FIXED_DT);
    stepSub(S_good, FIXED_DT);
    qRot(1, 0, 0, S_good.qx, S_good.qy, S_good.qz, S_good.qw, v);
    const yawDeg = Math.abs(Math.atan2(-v[2], v[0]) * 180 / Math.PI);
    if (yawDeg > maxYawDeg) maxYawDeg = yawDeg;
  }
  assert.equal(S_good.phase, 'RESULT');
  assert.equal(S_good.win, true, `good demo should win, maxLift=${S_good.maxLift}`);
  assert.ok(S_good.maxLift >= 4.5, `good demo maxLift should >= 4.5, got ${S_good.maxLift}`);
  assert.ok(maxYawDeg >= 8.0, `ring should visibly rotate via chain coupling, got maxYaw=${maxYawDeg.toFixed(1)}deg`);

  const S_bad = cloneIdealState(203);
  S_bad.demo = { type: 'bad', step: 'X', timer: 0 };
  for (let i = 0; i < 480 * 14 && S_bad.phase !== 'RESULT'; i++) {
    stepDemo(S_bad, FIXED_DT);
    stepSub(S_bad, FIXED_DT);
  }
  assert.equal(S_bad.phase, 'RESULT');
  assert.equal(S_bad.win, false, `bad demo should not win, maxLift=${S_bad.maxLift}`);
});

test('9. 回帰：プレート外下降で地下落下せず、浮上プレート下面から上へワープ射出されない', () => {
  const S = cloneIdealState(301);
  S.hx = -22.0;
  S.hz = 20.0;
  S.hy = 32.0;
  S.px = -22.0;
  S.py = 32.0 - L_CHAIN - R;
  S.pz = 20.0;
  S.phase = 'DOWN';

  const v = [0, 0, 0];
  let minBottomY = Infinity;
  let maxSpeed = 0;

  for (let i = 0; i < 480 * 2; i++) {
    stepSub(S, FIXED_DT);
    for (let k = 0; k < N_RING_FLOOR; k++) {
      qRot(floorCos[k], floorSin[k], 0, S.qx, S.qy, S.qz, S.qw, v);
      const bottomY = S.py + v[1] - rRing;
      if (bottomY < minBottomY) minBottomY = bottomY;
    }
    const spd = Math.hypot(S.vx, S.vy, S.vz);
    if (spd > maxSpeed) maxSpeed = spd;
  }

  S.vx = 25.0;
  S.vz = -20.0;
  for (let i = 0; i < 240; i++) {
    stepSub(S, FIXED_DT);
    const spd = Math.hypot(S.vx, S.vy, S.vz);
    if (spd > maxSpeed) maxSpeed = spd;
  }

  assert.ok(minBottomY >= -0.4, `ring fell below floor outside plate: minBottomY=${minBottomY.toFixed(3)}`);
  assert.ok(maxSpeed < 120.0, `unexpected ejection speed near plate edge: maxSpeed=${maxSpeed.toFixed(1)}`);

  const S2 = cloneIdealState(302);
  S2.hx = 0.0;
  S2.hy = 15.0;
  S2.hz = 6.0;
  S2.px = 0.0;
  S2.py = 2.0;
  S2.pz = 6.0;
  S2.qx = Math.SQRT1_2;
  S2.qy = 0;
  S2.qz = 0;
  S2.qw = Math.SQRT1_2;
  S2.plateLift = 3.0;
  S2.plateVel = 0;

  stepSub(S2, FIXED_DT);
  assert.ok(S2.vy <= 1.0, `ring should be pushed downward from plate bottom, got vy=${S2.vy.toFixed(2)}`);
  assert.ok(S2.py < S2.plateLift, `ring warped above lifted plate: py=${S2.py}, lift=${S2.plateLift}`);
});

test('10. 回帰：フック湾曲部の多点同時接触で暴発せず、懐掛け上昇で物理リフト獲得できる', () => {
  const S = cloneIdealState(303);
  S.hx = 0.0;
  S.hy = 32.0;
  S.hz = 0.0;
  S.px = 0.0;
  S.py = 2.80 + R + 0.39;
  S.pz = 0.0;
  S.qx = 0;
  S.qy = Math.SQRT1_2;
  S.qz = 0;
  S.qw = Math.SQRT1_2;

  let peakSpeed = 0;
  let peakOmega = 0;
  for (let i = 0; i < 60; i++) {
    stepSub(S, FIXED_DT);
    peakSpeed = Math.max(peakSpeed, Math.hypot(S.vx, S.vy, S.vz));
    peakOmega = Math.max(peakOmega, Math.hypot(S.wx, S.wy, S.wz));
  }
  assert.ok(Number.isFinite(S.px) && Number.isFinite(S.py) && Number.isFinite(S.pz));
  assert.ok(peakSpeed <= Math.min(80.0, MAX_RING_VEL), `excessive bounce on multi-segment contact: ${peakSpeed.toFixed(1)} cm/s`);
  assert.ok(peakOmega <= MAX_RING_OMEGA, `omega exceeded limit: ${peakOmega.toFixed(2)} rad/s`);
  assert.ok(S.py - R > 2.0, `ring tunneled through hook top: bottomY=${(S.py - R).toFixed(2)}`);

  const S2 = cloneIdealState(304);
  S2.hx = 0.25;
  S2.hy = 32.05;
  S2.hz = 0.0;
  S2.px = 0.25;
  S2.py = 7.05;
  S2.pz = 0.0;
  S2.qx = 0;
  S2.qy = Math.SQRT1_2;
  S2.qz = 0;
  S2.qw = Math.SQRT1_2;
  S2.phase = 'UP';

  for (let i = 0; i < 480 * 4 && S2.phase !== 'RESULT'; i++) {
    stepSub(S2, FIXED_DT);
  }
  assert.equal(S2.phase, 'RESULT');
  assert.equal(S2.everHookHit, true);
  assert.ok(S2.maxLift >= 4.5, `expected physical hook lift >= 4.5cm, got ${S2.maxLift.toFixed(2)}cm`);
  assert.equal(S2.win, true);
});

test('11. 回帰：稼働端（BOUND_X_MAX / BOUND_Z_MIN）到達後も押し続けたときヘッド速度が残留しない', () => {
  const S = cloneIdealState(305);
  S.hx = BOUND_X_MAX - 0.1;
  S.px = S.hx;
  startMoveX(S);
  for (let i = 0; i < 240; i++) stepSub(S, FIXED_DT);
  assert.equal(S.hx, BOUND_X_MAX);
  assert.equal(S.hvx, 0, `hvx must be 0 at X boundary, got ${S.hvx}`);

  stopMoveX(S);
  S.hz = BOUND_Z_MIN + 0.1;
  S.pz = S.hz;
  startMoveZ(S);
  for (let i = 0; i < 240; i++) stepSub(S, FIXED_DT);
  assert.equal(S.hz, BOUND_Z_MIN);
  assert.equal(S.hvz, 0, `hvz must be 0 at Z boundary, got ${S.hvz}`);
});

test('12. 回帰：randn は極端なモックRNG（0 / 1 / 範囲外）でもハングせず有限値を返す', () => {
  const v0 = randn(() => 0);
  const v1 = randn(() => 1);
  const vNeg = randn(() => -5);
  const vOver = randn(() => 99);

  for (const [label, val] of [['0', v0], ['1', v1], ['-5', vNeg], ['99', vOver]]) {
    assert.ok(Number.isFinite(val), `randn(${label}) returned non-finite: ${val}`);
  }
});

test('13. 回帰：デモ再生途中の resetPhysics で S.demo が解除され手動操作へ復帰できる', () => {
  const S = cloneIdealState(306);
  S.demo = { type: 'good', step: 'X', timer: 0 };

  for (let i = 0; i < 120; i++) {
    stepDemo(S, FIXED_DT);
    stepSub(S, FIXED_DT);
  }
  assert.ok(S.demo !== null, 'demo should still be running before reset');

  resetPhysics(S, true);
  assert.equal(S.demo, null, 'resetPhysics must clear S.demo');
  assert.equal(S.phase, 'IDLE');

  startMoveX(S);
  stepDemo(S, FIXED_DT);
  assert.equal(S.phase, 'MOVE_X');
  assert.equal(S.holdX, true);
});

test('14. v5.0回帰：即②(waitDur=0)でMOVE_Zへ即移行しても横停止ジッター(stopTauX)が効く', () => {
  const runImmediateZ = (tauVal) => {
    const S = cloneIdealState(401);
    startMoveX(S);
    for (let i = 0; i < 120; i++) stepSub(S, FIXED_DT);
    stopMoveX(S);
    S.stopTauX = tauVal;
    startMoveZ(S); // 即②：WAIT_Zを挟まずMOVE_Zへ移行
    for (let i = 0; i < 30; i++) stepSub(S, FIXED_DT);
    return S.hvx;
  };
  const hvxFastStop = runImmediateZ(0.04);
  const hvxSlowStop = runImmediateZ(0.14);
  assert.ok(
    hvxSlowStop > hvxFastStop + 1.5,
    `expected stopTauX to affect hvx during immediate MOVE_Z (fast=${hvxFastStop.toFixed(2)}, slow=${hvxSlowStop.toFixed(2)})`
  );
});

test('15. v5.0回帰：浮上プレート側面への水平侵入で下面偽リフトが起きず、水平外側へ押し戻される', () => {
  const S = cloneIdealState(402);
  const halfW = PLATE_W * 0.5;
  S.hx = halfW + R;
  S.hy = 15.0; // たるみ状態
  S.hz = 0.0;
  S.plateLift = 3.0;
  S.plateVel = 0;
  // プレート厚み[2.1, 3.0]の下半分(y=2.45)へ+X側面から0.15cm侵入させる
  S.px = halfW + R - 0.15;
  S.py = 3.0 - PLATE_H * 0.6;
  S.pz = 0.0;
  S.qx = Math.SQRT1_2;
  S.qy = 0;
  S.qz = 0;
  S.qw = Math.SQRT1_2;

  const initPx = S.px;
  stepSub(S, FIXED_DT);
  assert.ok(S.plateLift <= 3.0, `side penetration caused false upward plate lift: ${S.plateLift}`);
  assert.ok(S.px > initPx, `ring should be pushed outward in +X from plate side: ${S.px} <= ${initPx}`);
});

test('16. v5.0回帰：速度レベル反発は高速衝突で跳ね返り、低速着地ではチャタリングしない', () => {
  const dropWithVy = (vy0) => {
    const S = cloneIdealState(403);
    S.hx = 0;
    S.hy = 12.0; // たるみ状態
    S.hz = 6.0;
    S.px = 0;
    S.py = rRing + 0.04;
    S.pz = 6.0;
    S.qx = Math.SQRT1_2;
    S.qy = 0;
    S.qz = 0;
    S.qw = Math.SQRT1_2;
    S.vy = vy0;
    S.plateRestitution = 0.30;
    for (let i = 0; i < 6; i++) stepSub(S, FIXED_DT);
    return S.vy;
  };
  const vyHigh = dropWithVy(-45.0);
  const vyLow = dropWithVy(-5.0);
  assert.ok(vyHigh > 2.0, `high-speed impact should rebound upward, got vy=${vyHigh.toFixed(2)}`);
  assert.ok(Math.abs(vyLow) < 1.5, `low-speed landing should not chatter/bounce, got vy=${vyLow.toFixed(2)}`);
});

test('17. v5.0回帰：床32点同時接触時でもフック接触が速度摩擦バッファから追い出されない', () => {
  const S = cloneIdealState(404);
  S.hx = R;
  S.hy = 12.0;
  S.hz = 0;
  S.px = R; // リング左端が(0, py, 0)＝フック根本に接触
  S.py = rRing - 0.05; // 全32点が床へめり込み
  S.pz = 0;
  S.qx = Math.SQRT1_2;
  S.qy = 0;
  S.qz = 0;
  S.qw = Math.SQRT1_2;

  stepSub(S, FIXED_DT);
  assert.equal(S.everHookHit, true, 'hook hit should be detected');
  let hasHookEntry = false;
  for (let k = 0; k < S._fcCount; k++) {
    if (S._fcKey[k] >= 1000) {
      hasHookEntry = true;
      break;
    }
  }
  assert.equal(hasHookEntry, true, 'hook contact must be preserved in velocity contact buffer alongside 32 floor points');
});

test('18. v5.0回帰：プレート傾きが突っ張り棒(z=±8.5, 上面y=-0.9cm)を貫通しない', () => {
  const S = cloneIdealState(405);
  S.demo = { type: 'good', step: 'X', timer: 0 };
  const p = [0, 0, 0];
  const halfW = PLATE_W * 0.5;
  let minBarCornerY = Infinity;

  for (let i = 0; i < 480 * 14 && S.phase !== 'RESULT'; i++) {
    stepDemo(S, FIXED_DT);
    stepSub(S, FIXED_DT);
    for (const lx of [-halfW, halfW]) {
      for (const lz of [-8.95, 8.95]) {
        plateLocalToWorld(lx, -PLATE_H, lz, S.plateTiltX, S.plateTiltZ, S.plateLift, p);
        if (p[1] < minBarCornerY) minBarCornerY = p[1];
      }
    }
  }
  assert.equal(S.win, true, 'good demo should still win with bar support constraint');
  assert.ok(
    minBarCornerY >= -PLATE_H - 0.02,
    `plate penetrated support bars: minBarCornerY=${minBarCornerY.toFixed(3)}cm < -${PLATE_H}cm`
  );
});
