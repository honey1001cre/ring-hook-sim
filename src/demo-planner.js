// 3戦術ゾーン自動探索＋誤差耐性モンテカルロ プランナー (v4.8・DOM非依存)

import {
  FIXED_DT,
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
  stepSub
} from './physics.js';

const CLEAR_HOOK_Y = HOOK_TOP_Y + rHook + 2.0;
const SAFE_WIN_LIFT = 6.0;
const MC_TRIALS = 8;
const MAX_CACHE = 24;

// 6°〜30°の実測データから抽出した3戦術ゾーン代表候補
const ZONE_RIGHT = [
  { zone: '右止め・位相待ち', targetX: 5.0, waitDur: 0.90, targetZ: 0.0 },
  { zone: '右止め・即②', targetX: 4.5, waitDur: 0.00, targetZ: 1.5 },
  { zone: '右止め・即②', targetX: 5.0, waitDur: 0.00, targetZ: 2.0 },
  { zone: '右止め・即②', targetX: 4.0, waitDur: 0.00, targetZ: 1.0 },
  { zone: '右止め・位相待ち', targetX: 3.2, waitDur: 0.90, targetZ: 0.0 },
  { zone: '右止め・即②', targetX: 4.5, waitDur: 0.00, targetZ: 0.0 },
  { zone: '右止め・即②', targetX: 3.5, waitDur: 0.00, targetZ: 1.0 },
  { zone: '右止め・即②', targetX: 3.0, waitDur: 0.00, targetZ: 1.0 }
];

const ZONE_LEFT_DEEP = [
  { zone: '左奥止め・即②', targetX: -2.5, waitDur: 0.00, targetZ: -2.5 },
  { zone: '左奥止め・即②', targetX: -3.0, waitDur: 0.00, targetZ: -2.5 },
  { zone: '左奥止め・即②', targetX: -3.0, waitDur: 0.00, targetZ: -3.0 },
  { zone: '左奥止め・位相待ち', targetX: -2.5, waitDur: 0.90, targetZ: -3.5 },
  { zone: '左止め・位相待ち', targetX: -2.0, waitDur: 0.75, targetZ: 1.5 },
  { zone: '左止め・位相待ち', targetX: -3.0, waitDur: 0.40, targetZ: 1.0 }
];

const ZONE_FRONT_SWING = [
  { zone: '手前止め・奥振り込み', targetX: -1.0, waitDur: 0.25, targetZ: 6.0 },
  { zone: '手前止め・奥振り込み', targetX: 0.5, waitDur: 0.10, targetZ: 5.5 },
  { zone: '手前止め・奥振り込み', targetX: 1.0, waitDur: 0.10, targetZ: 5.5 },
  { zone: '手前止め・奥振り込み', targetX: 1.0, waitDur: 0.10, targetZ: 4.5 },
  { zone: '手前止め・奥振り込み', targetX: 3.5, waitDur: 0.40, targetZ: 5.5 },
  { zone: '手前止め・奥振り込み', targetX: -1.5, waitDur: 0.00, targetZ: 6.5 }
];

const planCache = new Map();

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
    nResid: S.nResid,
    nJitter: S.nJitter,
    nVib: S.nVib,
    nTwist: S.nTwist
  };
}

function buildOrderedCandidates(cfg) {
  const deg = cfg.targetAngleDeg;
  let ordered;
  if (deg <= 12) {
    ordered = [...ZONE_RIGHT, ...ZONE_FRONT_SWING, ...ZONE_LEFT_DEEP];
  } else if (deg <= 19) {
    ordered = [
      ZONE_RIGHT[1], ZONE_RIGHT[2], ZONE_RIGHT[3], ZONE_RIGHT[0],
      ZONE_RIGHT[4], ZONE_RIGHT[5], ZONE_RIGHT[6], ZONE_RIGHT[7],
      ...ZONE_LEFT_DEEP,
      ...ZONE_FRONT_SWING
    ];
  } else if (deg <= 27) {
    ordered = [...ZONE_LEFT_DEEP, ...ZONE_FRONT_SWING, ...ZONE_RIGHT];
  } else {
    ordered = [...ZONE_FRONT_SWING, ...ZONE_LEFT_DEEP, ...ZONE_RIGHT];
  }

  return ordered.map((c) => ({
    zone: c.zone,
    targetX: Number(clamp(c.targetX, cfg.homeX + 0.5, BOUND_X_MAX - 0.2).toFixed(2)),
    waitDur: c.waitDur,
    targetZ: Number(clamp(c.targetZ, BOUND_Z_MIN + 0.2, cfg.homeZ - 0.5).toFixed(2))
  }));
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

  let tMoveX = 0;
  let tMoveZ = 0;
  for (let i = 0; i < 480 * 14 && sim.phase !== 'RESULT'; i++) {
    stepDemo(sim, FIXED_DT);
    if (sim.phase === 'MOVE_X') tMoveX += FIXED_DT;
    else if (sim.phase === 'MOVE_Z') tMoveZ += FIXED_DT;
    stepSub(sim, FIXED_DT);

    // 十分なリフト確認で早期勝利確定
    if (sim.phase === 'UP' && sim.plateLift >= SAFE_WIN_LIFT) {
      sim.win = true;
      break;
    }
    // 空振り確定で早期終了
    if (sim.phase === 'UP' && sim.plateLift <= 0.001 && (sim.py - R - rRing) > CLEAR_HOOK_Y) {
      break;
    }
  }

  return {
    win: sim.win,
    maxLift: sim.maxLift,
    everHookHit: sim.everHookHit,
    tMoveX,
    tMoveZ
  };
}

function pickDiverseWinners(winners, limit) {
  const picked = [];
  for (const w of winners) {
    if (picked.length >= limit) break;
    const close = picked.some((p) =>
      Math.abs(p.targetX - w.targetX) < 1.0 &&
      Math.abs(p.targetZ - w.targetZ) < 1.0 &&
      Math.abs(p.waitDur - w.waitDur) < 0.2
    );
    if (!close) picked.push(w);
  }
  return picked;
}

function randUniform(rng, half) {
  return (rng() * 2 - 1) * half;
}

// 1ステップ(=1試行)ずつ進められる非同期・キャンセル可能ジョブを生成
export function createDemoPlannerJob(S) {
  const key = getPlanConfigKey(S);
  const cfg = snapshotConfig(S);
  const candidates = buildOrderedCandidates(cfg);

  let stage = 'screen'; // screen -> mc -> done
  let screenIdx = 0;
  const screenWinners = [];

  let finalists = [];
  let mcCandIdx = 0;
  let mcTrialIdx = 0;
  let mcWins = 0;
  let mcLiftSum = 0;
  let mcRng = createRng(7001);
  const evaluated = [];
  let finalResult = null;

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
          finalists = pickDiverseWinners(screenWinners, 3);
          if (finalists.length === 0) {
            finalResult = {
              found: false,
              winRate: 0,
              zone: '獲得ルートなし',
              targetX: 0,
              waitDur: 0,
              targetZ: 0,
              tMoveX: 0,
              tMoveZ: 0
            };
            saveCachedPlan(key, finalResult);
            stage = 'done';
            return {
              done: true,
              progress: candidates.length,
              total: candidates.length,
              stageLabel: '完了',
              result: finalResult
            };
          }
          stage = 'mc';
          mcCandIdx = 0;
          mcTrialIdx = 0;
          mcWins = 0;
          mcLiftSum = 0;
          mcRng = createRng(7001);
        }

        const estTotal = candidates.length + Math.min(3, Math.max(1, screenWinners.length)) * MC_TRIALS;
        return {
          done: false,
          progress: screenIdx,
          total: estTotal,
          stageLabel: '3戦術ゾーン走査中',
          result: null
        };
      }

      // Stage 2: 上位候補の誤差＋ノイズ耐性評価（モンテカルロ）
      const cand = finalists[mcCandIdx];
      const r = runSingleTrial(cfg, cand, {
        useNoise: true,
        hardReset: false,
        seed: 50000 + mcCandIdx * 100 + mcTrialIdx,
        jx: randUniform(mcRng, 0.35),
        jw: randUniform(mcRng, 0.08),
        jz: randUniform(mcRng, 0.35)
      });
      if (r.win) mcWins++;
      mcLiftSum += r.maxLift;
      mcTrialIdx++;

      if (mcTrialIdx >= MC_TRIALS) {
        evaluated.push({
          ...cand,
          winRate: Math.round((mcWins / MC_TRIALS) * 100),
          avgLift: mcLiftSum / MC_TRIALS
        });
        mcCandIdx++;
        mcTrialIdx = 0;
        mcWins = 0;
        mcLiftSum = 0;
        mcRng = createRng(7001 + mcCandIdx * 131);
      }

      const total = candidates.length + finalists.length * MC_TRIALS;
      const doneCount = candidates.length + mcCandIdx * MC_TRIALS + mcTrialIdx;

      if (mcCandIdx >= finalists.length) {
        evaluated.sort((a, b) => (b.winRate - a.winRate) || (b.avgLift - a.avgLift));
        const best = evaluated[0];
        finalResult = {
          found: best.winRate > 0 || best.idealLift >= 4.5,
          winRate: best.winRate,
          zone: best.zone,
          targetX: best.targetX,
          waitDur: best.waitDur,
          targetZ: best.targetZ,
          tMoveX: best.tMoveX,
          tMoveZ: best.tMoveZ
        };
        saveCachedPlan(key, finalResult);
        stage = 'done';
        return {
          done: true,
          progress: total,
          total,
          stageLabel: '完了',
          result: finalResult
        };
      }

      return {
        done: false,
        progress: doneCount,
        total,
        stageLabel: '実戦勝率を検証中',
        result: null
      };
    }
  };
}