import test from 'node:test';
import assert from 'node:assert/strict';

import { FIXED_DT, BOUND_X_MAX, BOUND_Z_MIN, createRng } from '../src/constants.js';
import { createSimState, resetPhysics, stepSub } from '../src/physics.js';
import {
  getPlanConfigKey,
  getCachedPlan,
  clearPlanCache,
  computeWilsonCI,
  computeMaxSimSteps,
  createDemoPlannerJob
} from '../src/demo-planner.js';
import {
  snapshotConfig,
  probePhysicsAndGrid,
  evaluateGridSlice
} from '../src/solver-core.js';

function runJobToEnd(S, options = {}) {
  const job = createDemoPlannerJob(S, options);
  let st;
  let guard = 0;
  do {
    st = job.step();
    guard++;
    assert.ok(guard < 500, 'planner job exceeded safety step cap');
  } while (!st.done);
  return st.result;
}

test('P1. 動的タイムアウト：最遅設定（遠め＋vDown=5＋pauseSec=2＋tDelay=0.6）で14秒超の上限が確保される', () => {
  const S = createSimState({ rng: createRng(1) });
  S.homeX = -28;
  S.homeZ = 24;
  S.homeY = 54;
  S.vDown = 5.0;
  S.pauseSec = 2.0;
  S.tDelay = 0.6;
  const maxSteps = computeMaxSimSteps(S, 4.0, 0.9, -2.0);
  const maxSec = maxSteps * FIXED_DT;
  assert.ok(maxSec > 18.0, `expected dynamic timeout > 18s for slowest preset, got ${maxSec.toFixed(1)}s`);
});

test('P2. Wilson 95%信頼区間：0勝・半数・全勝の境界値が妥当なレンジに収まる', () => {
  const ci0 = computeWilsonCI(0, 20);
  const ciHalf = computeWilsonCI(10, 20);
  const ciFull = computeWilsonCI(20, 20);
  assert.equal(ci0.low, 0);
  assert.ok(ci0.high >= 14 && ci0.high <= 20, `unexpected ci0.high=${ci0.high}`);
  assert.ok(ciHalf.low >= 25 && ciHalf.low <= 35 && ciHalf.high >= 65 && ciHalf.high <= 75);
  assert.equal(ciFull.high, 100);
  assert.ok(ciFull.low >= 80 && ciFull.low <= 86, `unexpected ciFull.low=${ciFull.low}`);
});

test('P3. キャッシュキー分離：v5.0/v6.0物理パラメータ（減衰・反発・板傾き・yawDampC等）変更で必ず別キーになる', () => {
  const S = createSimState();
  const base = getPlanConfigKey(S);
  const fields = [
    ['targetAngleDeg', 15],
    ['linDampRate', 0.50],
    ['angDampRate', 0.95],
    ['yawSpringK', 2.4],
    ['yawDampC', 0.90],
    ['hookRestitution', 0.05],
    ['plateRestitution', 0.05],
    ['plateTiltK', 80.0],
    ['mouthScale', 1.25]
  ];
  for (const [k, v] of fields) {
    const prev = S[k];
    S[k] = v;
    assert.notEqual(getPlanConfigKey(S), base, `cache key did not change when ${k} changed`);
    S[k] = prev;
  }
});

test('P4. 標準6°設定：20試行独立ホールドアウトMCで高勝率ルートを発見しキャッシュへ保存する', () => {
  clearPlanCache();
  const S = createSimState({ rng: createRng(10) });
  resetPhysics(S, true);
  const plan = runJobToEnd(S);
  assert.equal(plan.found, true, 'should find winning route at default 6deg');
  assert.equal(plan.trials, 20);
  assert.ok(plan.wins >= 12 && plan.winRate >= 60, `expected high winRate at 6deg, got ${plan.winRate}% (${plan.wins}/${plan.trials})`);
  assert.ok(plan.ciLow <= plan.winRate && plan.winRate <= plan.ciHigh);
  assert.ok(plan.targetX >= S.homeX + 0.5 && plan.targetX <= BOUND_X_MAX);
  assert.ok(plan.targetZ >= BOUND_Z_MIN && plan.targetZ <= S.homeZ - 0.5);
  assert.deepEqual(getCachedPlan(S), plan);
});

test('P5. 不可能設定（上昇ストローク不足）：幾何判定により即座に found=false となり0%最適解を出さない', () => {
  clearPlanCache();
  const S = createSimState({ rng: createRng(11) });
  S.homeY = 33.0;
  resetPhysics(S, true);
  const plan = runJobToEnd(S, { mcTrials: 8 });
  assert.equal(plan.found, false, 'physically impossible lift stroke must return found=false');
  assert.equal(plan.winRate, 0);
  assert.equal(plan.wins, 0);
});

test('P6. 近め設定（homeX=-8, homeZ=8）：境界クランプ＆重複排除しても正常完走する', () => {
  clearPlanCache();
  const S = createSimState({ rng: createRng(12) });
  S.homeX = -8;
  S.homeZ = 8;
  S.homeY = 38;
  resetPhysics(S, true);
  const plan = runJobToEnd(S, { mcTrials: 8 });
  assert.ok(typeof plan.found === 'boolean');
  assert.ok(plan.winRate >= 0 && plan.winRate <= 100);
  if (plan.found) {
    assert.ok(plan.targetX >= -7.5 && plan.targetX <= BOUND_X_MAX);
    assert.ok(plan.targetZ >= BOUND_Z_MIN && plan.targetZ <= 7.5);
  }
});

test('P7. 初期高さ変更（gap=22cm / homeY=52cm）：ハードコードなしで高勝率ルートを発見する', () => {
  clearPlanCache();
  const S = createSimState({ rng: createRng(13) });
  S.homeY = 52.0;
  resetPhysics(S, true);
  const plan = runJobToEnd(S);
  assert.equal(plan.found, true, 'should find winning route at gap=22cm');
  assert.ok(plan.winRate >= 80, `expected winRate >= 80%, got ${plan.winRate}%`);
});

test('P8. 汎用性検証（非標準・低速大ラグ vDown=5.5 / tDelay=0.5 / 10°）：過学習なしで高勝率ルートを発見する', () => {
  clearPlanCache();
  const S = createSimState({ rng: createRng(14) });
  S.vDown = 5.5;
  S.tDelay = 0.50;
  S.targetAngleDeg = 10;
  resetPhysics(S, true);
  const plan = runJobToEnd(S, { mcTrials: 12 });
  assert.equal(plan.found, true, 'should find winning route on slow-down + high-lag config');
  assert.ok(plan.winRate >= 65, `expected winRate >= 65% on non-standard timing config, got ${plan.winRate}%`);
});

test('P9. 並列スライス決定論一致：Web Worker独立スライス実行と単一スレッドX連鎖実行が厳密一致する', () => {
  const S = createSimState({ rng: createRng(15) });
  resetPhysics(S, true);
  const cfg = snapshotConfig(S);
  const probe = probePhysicsAndGrid(cfg);
  const ws = probe.ws.slice(0, 2);
  const zs = probe.zsDesc.slice(0, 2);

  // 単一スレッド連鎖
  const r0 = evaluateGridSlice(cfg, 0, probe.xs[0], ws, zs, null, null);
  const r1Chained = evaluateGridSlice(cfg, 1, probe.xs[1], ws, zs, null, r0.nextMoveXSnap);
  // Web Worker独立実行
  const r1Indep = evaluateGridSlice(cfg, 1, probe.xs[1], ws, zs, null, null);

  assert.equal(r1Chained.results.length, r1Indep.results.length);
  for (let i = 0; i < r1Chained.results.length; i++) {
    assert.equal(r1Chained.results[i].win, r1Indep.results[i].win);
    assert.ok(
      Math.abs(r1Chained.results[i].score - r1Indep.results[i].score) < 1e-6,
      `slice score mismatch at ${i}: ${r1Chained.results[i].score} vs ${r1Indep.results[i].score}`
    );
  }
});

test('P10. 物理3-DOF結合回帰：浮上プレート上面への偏心落下衝突でプレート傾き(plateTiltX/Z)が有限かつ正しく誘起される', () => {
  const S = createSimState({ rng: createRng(16) });
  S.nResid = 0; S.nJitter = 0; S.nVib = 0; S.nTwist = 0;
  resetPhysics(S, true);
  // 浮上中プレートの +X 偏心位置へリングを落下接触させ、3-DOF傾きと速度反発の結合を確認
  S.plateLift = 4.0;
  S.platePrevLift = 4.0;
  S.plateVel = 0;
  S.hx = 6.0;
  S.hy = 30.0;
  S.hz = 0.0;
  S.px = 6.0;
  S.py = 9.2;
  S.pz = 0.0;
  S.vy = -35.0;
  for (let i = 0; i < 20; i++) {
    stepSub(S, FIXED_DT);
  }
  assert.ok(Number.isFinite(S.plateTiltX) && Number.isFinite(S.plateTiltZ));
  assert.ok(Number.isFinite(S.plateWx) && Number.isFinite(S.plateWz));
  assert.ok(S.plateTiltZ < -1e-4, `expected +X eccentric contact to tilt plate right-down (plateTiltZ < 0), got ${S.plateTiltZ}`);
});