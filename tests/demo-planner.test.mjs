import test from 'node:test';
import assert from 'node:assert/strict';

import { FIXED_DT, BOUND_X_MAX, BOUND_Z_MIN, createRng } from '../src/constants.js';
import { createSimState, resetPhysics } from '../src/physics.js';
import {
  getPlanConfigKey,
  getCachedPlan,
  clearPlanCache,
  computeWilsonCI,
  computeMaxSimSteps,
  createDemoPlannerJob
} from '../src/demo-planner.js';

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

test('P3. キャッシュキー分離：v5.0物理パラメータ（減衰・反発・板傾き等）変更で必ず別キーになる', () => {
  const S = createSimState();
  const base = getPlanConfigKey(S);
  const fields = [
    ['targetAngleDeg', 15],
    ['linDampRate', 0.50],
    ['angDampRate', 0.95],
    ['yawSpringK', 2.4],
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

test('P4. 標準6°設定：20試行共通乱数MCで高勝率ルートを発見しキャッシュへ保存する', () => {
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

test('P5. 不可能設定（上昇ストローク不足）：適応フォールバック後もMC0勝なら found=false となり0%最適解を出さない', () => {
  clearPlanCache();
  const S = createSimState({ rng: createRng(11) });
  // homeY=33cm では最大上昇時でもリング下端が約2.75cm止まりとなり、+4.5cmリフト獲得が物理的に不可能
  S.homeY = 33.0;
  resetPhysics(S, true);
  const plan = runJobToEnd(S, { mcTrials: 8 });
  assert.equal(plan.found, false, 'physically impossible lift stroke must return found=false');
  assert.equal(plan.winRate, 0);
  assert.equal(plan.wins, 0);
  assert.equal(plan.fallbackUsed, true, 'fallback grid should trigger when Stage 1 finds 0 winners');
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

test('P7. 初期高さ変更（gap=22cm / homeY=52cm）：位相追従＋広域フォールバックで高勝率ルートを発見する', () => {
  clearPlanCache();
  const S = createSimState({ rng: createRng(13) });
  S.homeY = 52.0; // 標準18cmより+4cm（約半周期ズレ）
  resetPhysics(S, true);
  const plan = runJobToEnd(S);
  assert.equal(plan.found, true, 'should find winning route at gap=22cm');
  assert.ok(plan.winRate >= 80, `expected winRate >= 80% after phase tracking, got ${plan.winRate}%`);
});
