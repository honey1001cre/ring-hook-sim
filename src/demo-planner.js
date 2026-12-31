// 3戦術ゾーン自動探索＋適応フォールバック＋2段階共通乱数20試行MC プランナー (v5.0・DOM非依存)

import {
  FIXED_DT,
  VX_HEAD,
  VZ_HEAD,
  VY_UP,
  BOUND_X_MAX,
  BOUND_Z_MIN,
  R,
  rRing,
  rHook,
  HOOK_TOP_Y,
  clamp,
  createRng
} from './constants.js';
import {
  createSimState,
  resetPhysics,
  stepDemo,
  stepSub,
  getHeadLowY
} from './physics.js';

const PENDULUM_T = 1.03; // 自由振り子実測周期 (s)
const CLEAR_HOOK_Y = HOOK_TOP_Y + rHook + 2.5;
const SAFE_WIN_LIFT = 6.0;
const DEFAULT_MC_TRIALS = 20;
const COARSE_MC_TRIALS = 8;
const MAX_CACHE = 32;

// v5.0 高精細探索（8,820通り＋感度検証）から抽出した3戦術ゾーン代表候補
const ZONE_RIGHT = [
  { group: 'right', zone: '右止め・位相待ち', targetX: 3.25, phaseFrac: 0.67, targetZ: 0.1 },
  { group: 'right', zone: '右止め・位相待ち', targetX: 3.25, phaseFrac: 0.79, targetZ: 0.1 },
  { group: 'right', zone: '右止め・位相待ち', targetX: 3.50, phaseFrac: 0.73, targetZ: 0.5 },
  { group: 'right', zone: '右止め・位相待ち', targetX: 3.20, phaseFrac: 0.87, targetZ: 0.0 },
  { group: 'right', zone: '右止め・即②',     targetX: 3.20, phaseFrac: 0.00, targetZ: 0.0 },
  { group: 'right', zone: '右止め・位相待ち', targetX: 2.50, phaseFrac: 0.65, targetZ: 0.5 }
];

const ZONE_LEFT_FRONT = [
  { group: 'left', zone: '左手前止め・位相待ち', targetX: -2.50, phaseFrac: 0.35, targetZ: 1.1 },
  { group: 'left', zone: '左手前止め・位相待ち', targetX: -2.25, phaseFrac: 0.35, targetZ: 1.1 },
  { group: 'left', zone: '左手前止め・位相待ち', targetX: -3.00, phaseFrac: 0.58, targetZ: 1.5 },
  { group: 'left', zone: '左手前止め・位相待ち', targetX: -2.50, phaseFrac: 0.24, targetZ: 1.5 },
  { group: 'left', zone: '左手前止め・位相待ち', targetX: -3.00, phaseFrac: 0.49, targetZ: 1.0 },
  { group: 'left', zone: '左手前止め・位相待ち', targetX: -3.25, phaseFrac: 0.52, targetZ: 1.1 },
  { group: 'left', zone: '左手前止め・位相待ち', targetX: -2.00, phaseFrac: 0.49, targetZ: 1.0 },
  { group: 'left', zone: '左手前止め・位相待ち', targetX: -2.00, phaseFrac: 0.29, targetZ: 1.5 }
];

const ZONE_FRONT_SWING = [
  { group: 'front', zone: '手前止め・奥振り込み', targetX: -0.75, phaseFrac: 0.06, targetZ: 4.9 },
  { group: 'front', zone: '手前止め・奥振り込み', targetX: -0.25, phaseFrac: 0.06, targetZ: 4.5 },
  { group: 'front', zone: '手前止め・奥振り込み', targetX:  1.50, phaseFrac: 0.29, targetZ: 5.5 },
  { group: 'front', zone: '手前止め・奥振り込み', targetX: -2.00, phaseFrac: 0.24, targetZ: 6.0 },
  { group: 'front', zone: '手前止め・奥振り込み', targetX: -1.50, phaseFrac: 0.24, targetZ: 5.5 },
  { group: 'front', zone: '手前止め・奥振り込み', targetX:  0.50, phaseFrac: 0.12, targetZ: 5.0 }
];

const planCache = new Map();

export function clearPlanCache() {
  planCache.clear();
}

export function computeWilsonCI(wins, n, z = 1.96) {
  if (!Number.isFinite(n) || n <= 0) return { low: 0, high: 0 };
  const p = clamp(wins / n, 0, 1);
  const z2 = z * z;
  const denom = 1 + z2 / n;
  const center = (p + z2 / (2 * n)) / denom;
  const half = (z * Math.sqrt((p * (1 - p) + z2 / (4 * n)) / n)) / denom;
  return {
    low: Math.round(clamp(center - half, 0, 1) * 100),
    high: Math.round(clamp(center + half, 0, 1) * 100)
  };
}

export function computeMaxSimSteps(cfg, tx, tw, tz) {
  const lowY = getHeadLowY(cfg);
  const dx = Math.abs(tx - cfg.homeX);
  const dz = Math.abs(cfg.homeZ - tz);
  const dy = Math.max(1.0, cfg.homeY - lowY);
  const vDown = Math.max(1.0, cfg.vDown);
  const pauseSec = clamp(cfg.pauseSec, 0.1, 5.0);
  const tDelay = Math.max(0, cfg.tDelay);
  const maxSec = (dx / VX_HEAD) + tw + (dz / VZ_HEAD) + tDelay
    + (dy / vDown) + pauseSec + (dy / VY_UP) + 5.0;
  return Math.ceil(maxSec * (1 / FIXED_DT));
}

export function getPlanConfigKey(S) {
  return [
    S.homeX.toFixed(1),
    S.homeZ.toFixed(1),
    S.homeY.toFixed(1),
    S.targetAngleDeg.toFixed(1),
    S.pauseSec.toFixed(2),
    S.vDown.toFixed(1),
    S.tDelay.toFixed(2),
    S.plateFriction.toFixed(2),
    S.hookFriction.toFixed(2),
    S.mouthScale.toFixed(2),
    S.linDampRate.toFixed(2),
    S.angDampRate.toFixed(2),
    S.contactDampRate.toFixed(2),
    S.yawSpringK.toFixed(2),
    S.hookRestitution.toFixed(2),
    S.plateRestitution.toFixed(2),
    S.plateTiltK.toFixed(1),
    S.plateTiltMax.toFixed(2),
    S.nResid.toFixed(2),
    S.nJitter.toFixed(2),
    S.nVib.toFixed(2),
    S.nTwist.toFixed(2)
  ].join('|');
}

export function getCachedPlan(S) {
  return planCache.get(getPlanConfigKey(S)) || null;
}

function saveCachedPlan(key, plan) {
  if (planCache.size >= MAX_CACHE) {
    const oldest = planCache.keys().next().value;
    if (oldest !== undefined) planCache.delete(oldest);
  }
  planCache.set(key, plan);
}

function snapshotConfig(S) {
  return {
    homeX: S.homeX,
    homeZ: S.homeZ,
    homeY: S.homeY,
    targetAngleDeg: S.targetAngleDeg,
    pauseSec: S.pauseSec,
    vDown: S.vDown,
    tDelay: S.tDelay,
    plateFriction: S.plateFriction,
    hookFriction: S.hookFriction,
    mouthScale: S.mouthScale,
    linDampRate: S.linDampRate,
    angDampRate: S.angDampRate,
    contactDampRate: S.contactDampRate,
    yawSpringK: S.yawSpringK,
    yawDampC: S.yawDampC,
    hookRestitution: S.hookRestitution,
    plateRestitution: S.plateRestitution,
    plateTiltK: S.plateTiltK,
    plateTiltMax: S.plateTiltMax,
    nResid: S.nResid,
    nJitter: S.nJitter,
    nVib: S.nVib,
    nTwist: S.nTwist
  };
}

function clampAndDedupeCandidates(rawList, cfg) {
  const out = [];
  const seen = new Set();
  for (const c of rawList) {
    const targetX = Number(clamp(c.targetX, cfg.homeX + 0.5, BOUND_X_MAX - 0.2).toFixed(2));
    const waitDur = Number(Math.max(0, (c.phaseFrac ?? 0) * PENDULUM_T).toFixed(2));
    const targetZ = Number(clamp(c.targetZ, BOUND_Z_MIN + 0.2, cfg.homeZ - 0.5).toFixed(2));
    const k = `${targetX.toFixed(2)}|${waitDur.toFixed(2)}|${targetZ.toFixed(2)}`;
    if (seen.has(k)) continue;
    seen.add(k);
    out.push({
      group: c.group,
      zone: c.zone,
      targetX,
      waitDur,
      targetZ,
      phaseFrac: c.phaseFrac ?? 0
    });
  }
  return out;
}

function buildOrderedCandidates(cfg) {
  const deg = cfg.targetAngleDeg;
  let ordered;
  if (deg <= 8) {
    ordered = [...ZONE_RIGHT, ...ZONE_FRONT_SWING, ...ZONE_LEFT_FRONT];
  } else if (deg <= 24) {
    ordered = [...ZONE_LEFT_FRONT, ...ZONE_FRONT_SWING, ...ZONE_RIGHT];
  } else {
    ordered = [...ZONE_FRONT_SWING, ...ZONE_LEFT_FRONT, ...ZONE_RIGHT];
  }
  return clampAndDedupeCandidates(ordered, cfg);
}

// 標準外設定やMC全敗時に使う適応36点グリッド
function buildFallbackCandidates(cfg, existingKeys) {
  const xs = [-3.5, -2.0, -0.5, 1.0, 2.5, 4.0];
  const phases = [0.00, 0.35, 0.72];
  const zs = [0.5, 4.5];
  const raw = [];
  for (const z of zs) {
    for (const x of xs) {
      for (const phaseFrac of phases) {
        const group = z >= 3.0 ? 'front' : (x < 0 ? 'left' : 'right');
        const zone = group === 'front'
          ? '手前止め・奥振り込み(適応)'
          : (group === 'left' ? '左手前止め(適応)' : '右止め(適応)');
        raw.push({ group, zone, targetX: x, phaseFrac, targetZ: z });
      }
    }
  }
  return clampAndDedupeCandidates(raw, cfg).filter((c) => {
    const k = `${c.targetX.toFixed(2)}|${c.waitDur.toFixed(2)}|${c.targetZ.toFixed(2)}`;
    return !existingKeys.has(k);
  });
}

function describePhaseLabel(waitDur) {
  if (waitDur <= 0.02) return '即②';
  const frac = (waitDur / PENDULUM_T) % 1;
  if (frac < 0.22) return `ちょい待ち(${waitDur.toFixed(2)}s)`;
  if (frac < 0.45) return `左振り戻し待ち(${waitDur.toFixed(2)}s)`;
  if (frac < 0.65) return `半周期待ち(${waitDur.toFixed(2)}s)`;
  return `1往復手前待ち(${waitDur.toFixed(2)}s)`;
}

function runSingleTrial(cfg, cand, { useNoise, hardReset, seed, jx = 0, jw = 0, jz = 0 }) {
  const sim = createSimState({ rng: createRng(seed), mouthScale: cfg.mouthScale });
  sim.homeX = cfg.homeX;
  sim.homeZ = cfg.homeZ;
  sim.homeY = cfg.homeY;
  sim.targetAngleDeg = cfg.targetAngleDeg;
  sim.pauseSec = cfg.pauseSec;
  sim.vDown = cfg.vDown;
  sim.tDelay = cfg.tDelay;
  sim.plateFriction = cfg.plateFriction;
  sim.hookFriction = cfg.hookFriction;
  sim.linDampRate = cfg.linDampRate;
  sim.angDampRate = cfg.angDampRate;
  sim.contactDampRate = cfg.contactDampRate;
  sim.yawSpringK = cfg.yawSpringK;
  sim.yawDampC = cfg.yawDampC;
  sim.hookRestitution = cfg.hookRestitution;
  sim.plateRestitution = cfg.plateRestitution;
  sim.plateTiltK = cfg.plateTiltK;
  sim.plateTiltMax = cfg.plateTiltMax;

  if (useNoise) {
    sim.nResid = cfg.nResid;
    sim.nJitter = cfg.nJitter;
    sim.nVib = cfg.nVib;
    sim.nTwist = cfg.nTwist;
  } else {
    sim.nResid = 0;
    sim.nJitter = 0;
    sim.nVib = 0;
    sim.nTwist = 0;
  }

  resetPhysics(sim, hardReset);

  const tx = clamp(cand.targetX + jx, cfg.homeX + 0.5, BOUND_X_MAX);
  const tw = Math.max(0, cand.waitDur + jw);
  const tz = clamp(cand.targetZ + jz, BOUND_Z_MIN, cfg.homeZ - 0.5);

  sim.demo = {
    type: 'good',
    step: 'X',
    timer: 0,
    targetX: tx,
    waitDur: tw,
    targetZ: tz
  };

  const maxSteps = computeMaxSimSteps(cfg, tx, tw, tz);
  let tMoveX = 0;
  let tMoveZ = 0;

  for (let i = 0; i < maxSteps && sim.phase !== 'RESULT'; i++) {
    stepDemo(sim, FIXED_DT);
    if (sim.phase === 'MOVE_X') tMoveX += FIXED_DT;
    else if (sim.phase === 'MOVE_Z') tMoveZ += FIXED_DT;
    stepSub(sim, FIXED_DT);

    if (sim.phase === 'UP' && sim.win && sim.plateLift >= SAFE_WIN_LIFT) {
      break;
    }
    if (sim.phase === 'UP' && sim.plateLift <= 0.001 && (sim.py - R - rRing) > CLEAR_HOOK_Y) {
      break;
    }
  }

  return {
    win: sim.win,
    maxLift: Math.min(sim.maxLift, SAFE_WIN_LIFT),
    everHookHit: sim.everHookHit,
    tMoveX,
    tMoveZ
  };
}

function pickDiverseWinners(winners, limit) {
  const picked = [];
  const isClose = (a, b) =>
    Math.abs(a.targetX - b.targetX) < 1.0 &&
    Math.abs(a.targetZ - b.targetZ) < 1.0 &&
    Math.abs(a.waitDur - b.waitDur) < 0.2;

  for (const g of ['left', 'right', 'front']) {
    if (picked.length >= limit) break;
    const hit = winners.find((w) => w.group === g && !picked.some((p) => isClose(p, w)));
    if (hit) picked.push(hit);
  }
  for (const w of winners) {
    if (picked.length >= limit) break;
    if (!picked.some((p) => isClose(p, w))) picked.push(w);
  }
  return picked;
}

function buildSharedMcSamples(trials) {
  const rng = createRng(7001);
  const randU = (half) => (rng() * 2 - 1) * half;
  return Array.from({ length: trials }, (_, idx) => ({
    seed: 50000 + idx * 17,
    jx: randU(0.35),
    jw: randU(0.08),
    jz: randU(0.35)
  }));
}

// 1ステップ(=1試行)ずつ進められる非同期・キャンセル可能ジョブを生成
export function createDemoPlannerJob(S, options = {}) {
  const key = getPlanConfigKey(S);
  const cfg = snapshotConfig(S);
  const mcTrials = Math.max(4, Math.floor(options.mcTrials ?? DEFAULT_MC_TRIALS));
  const coarseTrials = Math.min(COARSE_MC_TRIALS, mcTrials);
  const refineExtra = Math.max(0, mcTrials - coarseTrials);

  const candidates = buildOrderedCandidates(cfg);
  const existingKeys = new Set(
    candidates.map((c) => `${c.targetX.toFixed(2)}|${c.waitDur.toFixed(2)}|${c.targetZ.toFixed(2)}`)
  );
  let fallbackCandidates = [];
  let fallbackUsed = false;

  let stage = 'screen'; // screen -> mc_coarse -> (fallback -> mc_coarse) -> mc_refine -> done
  let screenIdx = 0;
  let fallbackIdx = 0;
  let screenWinners = [];

  let finalists = [];
  const mcSamples = buildSharedMcSamples(mcTrials);
  let mcCandIdx = 0;
  let mcTrialIdx = 0;
  let mcWins = 0;
  let mcLiftSum = 0;
  let evaluated = [];
  let bestCand = null;
  let refineIdx = 0;
  let completedSteps = 0;
  let finalResult = null;

  function makeNoRouteResult() {
    const ci = computeWilsonCI(0, mcTrials);
    return {
      found: false,
      winRate: 0,
      wins: 0,
      trials: mcTrials,
      ciLow: ci.low,
      ciHigh: ci.high,
      zone: '獲得ルートなし',
      phaseLabel: '—',
      targetX: 0,
      waitDur: 0,
      targetZ: 0,
      tMoveX: 0,
      tMoveZ: 0,
      fallbackUsed
    };
  }

  function finishWith(res) {
    finalResult = res;
    saveCachedPlan(key, res);
    stage = 'done';
    return {
      done: true,
      progress: Math.max(1, completedSteps),
      total: Math.max(1, completedSteps),
      stageLabel: '完了',
      result: res
    };
  }

  function triggerFallback() {
    fallbackUsed = true;
    screenWinners = [];
    evaluated = [];
    fallbackCandidates = buildFallbackCandidates(cfg, existingKeys);
    if (fallbackCandidates.length === 0) {
      return false;
    }
    stage = 'fallback';
    fallbackIdx = 0;
    return true;
  }

  function enterCoarseMc() {
    finalists = pickDiverseWinners(screenWinners, 3);
    if (finalists.length === 0) return false;
    stage = 'mc_coarse';
    mcCandIdx = 0;
    mcTrialIdx = 0;
    mcWins = 0;
    mcLiftSum = 0;
    evaluated = [];
    return true;
  }

  function buildFinalPlan(cand, wins, trials) {
    const ci = computeWilsonCI(wins, trials);
    return {
      found: true,
      winRate: Math.round((wins / trials) * 100),
      wins,
      trials,
      ciLow: ci.low,
      ciHigh: ci.high,
      zone: cand.zone,
      phaseLabel: describePhaseLabel(cand.waitDur),
      targetX: cand.targetX,
      waitDur: cand.waitDur,
      targetZ: cand.targetZ,
      tMoveX: cand.tMoveX,
      tMoveZ: cand.tMoveZ,
      fallbackUsed
    };
  }

  return {
    key,
    step() {
      if (stage === 'done') {
        return { done: true, progress: 1, total: 1, stageLabel: '完了', result: finalResult };
      }

      if (stage === 'screen') {
        const cand = candidates[screenIdx];
        const r = runSingleTrial(cfg, cand, {
          useNoise: false,
          hardReset: true,
          seed: 1000 + screenIdx
        });
        completedSteps++;
        if (r.win) {
          screenWinners.push({
            ...cand,
            tMoveX: r.tMoveX,
            tMoveZ: r.tMoveZ,
            idealLift: r.maxLift
          });
        }
        screenIdx++;

        if (screenIdx >= candidates.length) {
          if (screenWinners.length > 0) {
            enterCoarseMc();
          } else if (!triggerFallback()) {
            return finishWith(makeNoRouteResult());
          }
        }

        const estRemain = (candidates.length - screenIdx)
          + (stage === 'fallback'
            ? fallbackCandidates.length + coarseTrials + refineExtra
            : Math.min(3, Math.max(1, screenWinners.length)) * coarseTrials + refineExtra);
        return {
          done: false,
          progress: completedSteps,
          total: completedSteps + estRemain,
          stageLabel: '3戦術ゾーン走査中',
          result: null
        };
      }

      if (stage === 'fallback') {
        const cand = fallbackCandidates[fallbackIdx];
        const r = runSingleTrial(cfg, cand, {
          useNoise: false,
          hardReset: true,
          seed: 3000 + fallbackIdx
        });
        completedSteps++;
        if (r.win) {
          screenWinners.push({
            ...cand,
            tMoveX: r.tMoveX,
            tMoveZ: r.tMoveZ,
            idealLift: r.maxLift
          });
        }
        fallbackIdx++;

        if (fallbackIdx >= fallbackCandidates.length) {
          if (!enterCoarseMc()) {
            return finishWith(makeNoRouteResult());
          }
        }

        const estRemain = (fallbackCandidates.length - fallbackIdx)
          + Math.min(3, Math.max(1, screenWinners.length)) * coarseTrials + refineExtra;
        return {
          done: false,
          progress: completedSteps,
          total: completedSteps + estRemain,
          stageLabel: '適応グリッド広域探索中',
          result: null
        };
      }

      if (stage === 'mc_coarse') {
        const cand = finalists[mcCandIdx];
        const sample = mcSamples[mcTrialIdx];
        const r = runSingleTrial(cfg, cand, {
          useNoise: true,
          hardReset: false,
          seed: sample.seed,
          jx: sample.jx,
          jw: sample.jw,
          jz: sample.jz
        });
        completedSteps++;
        if (r.win) mcWins++;
        mcLiftSum += r.maxLift;
        mcTrialIdx++;

        if (mcTrialIdx >= coarseTrials) {
          evaluated.push({
            ...cand,
            wins: mcWins,
            liftSum: mcLiftSum,
            avgLift: mcLiftSum / coarseTrials
          });
          mcCandIdx++;
          mcTrialIdx = 0;
          mcWins = 0;
          mcLiftSum = 0;
        }

        if (mcCandIdx >= finalists.length) {
          evaluated.sort((a, b) => (b.wins - a.wins) || (b.avgLift - a.avgLift));
          const top = evaluated[0];
          if (!top || top.wins <= 0) {
            // Stage 1の針の穴解がMC全敗した場合も、未実行なら適応フォールバックへ進む
            if (!fallbackUsed && triggerFallback()) {
              return {
                done: false,
                progress: completedSteps,
                total: completedSteps + fallbackCandidates.length + coarseTrials,
                stageLabel: '適応グリッド広域探索中',
                result: null
              };
            }
            return finishWith(makeNoRouteResult());
          }
          if (refineExtra <= 0) {
            return finishWith(buildFinalPlan(top, top.wins, coarseTrials));
          }
          bestCand = top;
          refineIdx = 0;
          stage = 'mc_refine';
        }

        const remainCoarse = (finalists.length - mcCandIdx) * coarseTrials - mcTrialIdx;
        return {
          done: false,
          progress: completedSteps,
          total: completedSteps + Math.max(0, remainCoarse) + refineExtra,
          stageLabel: `候補を選別中 (${coarseTrials}試行MC)`,
          result: null
        };
      }

      // Stage 2b: 1位候補のみ追加試行で20試行MCの統計精度を確定
      const sample = mcSamples[coarseTrials + refineIdx];
      const r = runSingleTrial(cfg, bestCand, {
        useNoise: true,
        hardReset: false,
        seed: sample.seed,
        jx: sample.jx,
        jw: sample.jw,
        jz: sample.jz
      });
      completedSteps++;
      if (r.win) bestCand.wins++;
      bestCand.liftSum += r.maxLift;
      refineIdx++;

      if (refineIdx >= refineExtra) {
        return finishWith(buildFinalPlan(bestCand, bestCand.wins, mcTrials));
      }

      return {
        done: false,
        progress: completedSteps,
        total: completedSteps + (refineExtra - refineIdx),
        stageLabel: `最有力ルートの勝率を精査中 (${coarseTrials + refineIdx}/${mcTrials})`,
        result: null
      };
    }
  };
}