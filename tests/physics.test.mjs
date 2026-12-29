import test from 'node:test';
import assert from 'node:assert/strict';

import { FIXED_DT, R, rRing, L_CHAIN, createRng, qRot } from '../src/constants.js';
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
    // チェーンがたるんだ状態でリングをプレート上へ水平接地させて滑走させる
    S.hx = 0;
    S.hz = 0;
    S.hy = 12.0;
    S.px = -6.0;
    S.py = rRing;
    S.pz = 6.0; // フック(0,0)から離して純粋な床摩擦のみ検証
    S.qx = Math.SQRT1_2;
    S.qy = 0;
    S.qz = 0;
    S.qw = Math.SQRT1_2;
    S.vx = 40.0;
    for (let i = 0; i < 60; i++) stepSub(S, FIXED_DT); // 0.125s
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
  S.hy = 12.0; // たるみ状態
  S.px = 0;
  S.py = 6.0;
  S.pz = 0;
  // Z軸まわりに90度回転（ローカルX軸が(0, 1, 0)＝特異点）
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
  S.px = Number.NaN;
  S.vx = Number.NaN;

  stepSub(S, FIXED_DT);

  assert.ok(Number.isFinite(S.plateLift), 'plateLift should recover to finite');
  assert.ok(Number.isFinite(S.plateVel), 'plateVel should recover to finite');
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

test('7. リフト獲得判定：非接触上昇では獲得にならず、plateLift >= 4.5cm でのみ win=true になる', () => {
  const S = cloneIdealState(123);
  S.hx = -20.0;
  S.hz = 20.0;
  S.hy = 32.0;
  S.px = -20.0;
  S.py = 32.0 - L_CHAIN - R;
  S.pz = 20.0;
  S.phase = 'UP';

  for (let i = 0; i < 480 * 3 && S.phase !== 'RESULT'; i++) {
    stepSub(S, FIXED_DT);
  }
  assert.equal(S.phase, 'RESULT');
  assert.equal(S.win, false);
  assert.equal(S.everHookHit, false);

  const S2 = cloneIdealState(124);
  S2.hy = S2.homeY - 0.5;
  S2.phase = 'UP';
  S2.plateLift = 5.0;
  S2.maxLift = 5.0;
  for (let i = 0; i < 480 && S2.phase !== 'RESULT'; i++) {
    stepSub(S2, FIXED_DT);
  }
  assert.equal(S2.phase, 'RESULT');
  assert.equal(S2.win, true);
});

test('8. v4.6挙動検算：5mmリング・浮き幅3段プリセット(1.5/2.2/3.0cm)・1秒停止・鎖回転・デモ勝敗', () => {
  assert.equal(rRing, 0.25, 'ring wire diameter should be 5.0mm (rRing = 0.25cm)');
  assert.ok(Math.abs(getEstimatedTopFloatCm(6) - 1.5) < 0.1);
  assert.ok(Math.abs(getEstimatedTopFloatCm(10) - 2.2) < 0.1);
  assert.ok(Math.abs(getEstimatedTopFloatCm(15) - 3.0) < 0.1);

  const S = cloneIdealState(200);
  assert.equal(S.targetAngleDeg, 6);
  assert.equal(S.pauseSec, 1.0);
  S.targetAngleDeg = 0;
  assert.ok(Math.abs(getHeadLowY(S) - (L_CHAIN + rRing)) < 1e-6);

  // 下端停止が pauseSec(1.0s) に従うこと
  const S_pause = cloneIdealState(201);
  S_pause.phase = 'PAUSE';
  S_pause.hy = getHeadLowY(S_pause);
  S_pause.timer = 0;
  for (let i = 0; i < 470; i++) stepSub(S_pause, FIXED_DT);
  assert.equal(S_pause.phase, 'PAUSE', 'should remain in PAUSE before 1.0s');
  for (let i = 0; i < 20; i++) stepSub(S_pause, FIXED_DT);
  assert.equal(S_pause.phase, 'UP', 'should transition to UP after 1.0s');

  // 良い例デモ：5mmリングですり抜けず物理リフト獲得＋鎖回転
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

  // 悪い例デモ：非獲得
  const S_bad = cloneIdealState(203);
  S_bad.demo = { type: 'bad', step: 'X', timer: 0 };
  for (let i = 0; i < 480 * 14 && S_bad.phase !== 'RESULT'; i++) {
    stepDemo(S_bad, FIXED_DT);
    stepSub(S_bad, FIXED_DT);
  }
  assert.equal(S_bad.phase, 'RESULT');
  assert.equal(S_bad.win, false, `bad demo should not win, maxLift=${S_bad.maxLift}`);
});
