// 任意16設定ベンチマーク＆参照物理上限(Oracle) 並列計測ハーネス (Node.js ESM / worker_threads)
// 使い方:
//   node scripts/bench-solver.mjs --oracle          # Oracle上限を並列算出・保存しつつ現行プランナーを採点
//   node scripts/bench-solver.mjs                   # 保存済みOracleと比較して現行プランナーを採点
//   node scripts/bench-solver.mjs --case=R1         # 単一ケースのみ実行
//   node scripts/bench-solver.mjs --oracle --workers=4

import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { performance } from 'node:perf_hooks';
import { fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort } from 'node:worker_threads';

import {
  FIXED_DT,
  BOUND_X_MAX,
  BOUND_Z_MIN,
  R,
  rRing,
  rHook,
  L_CHAIN,
  HOOK_TOP_Y,
  WIN_LIFT_CM,
  WIN_HOLD_SEC,
  clamp,
  createRng,
  qRot
} from '../src/constants.js';
import {
  createSimState,
  resetPhysics,
  setMouthScale,
  startMoveZ,
  stepDemo,
  stepSub
} from '../src/physics.js';
import {
  clearPlanCache,
  computeMaxSimSteps,
  createDemoPlannerJob
} from '../src/demo-planner.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ORACLE_CACHE_PATH = path.join(__dirname, 'bench-oracle.json');

const CLEAR_HOOK_Y = HOOK_TOP_Y + rHook + 2.5;
const SAFE_WIN_LIFT = 6.0;
const EVAL_TRIALS = 50;

// 独立ホールドアウト検証用の操作ブレサンプル（探索アルゴリズムと完全に別シード）
const EVAL_SAMPLES = (() => {
  const rng = createRng(99123);
  const randU = (half) => (rng() * 2 - 1) * half;
  return Array.from({ length: EVAL_TRIALS }, (_, idx) => ({
    seed: 900000 + idx * 31,
    jx: randU(0.35),
    jw: randU(0.08),
    jz: randU(0.35)
  }));
})();

// Oracle内部選別用サンプル（独立検証50試行とは別シード）
const ORACLE_MC_SAMPLES = (() => {
  const rng = createRng(44117);
  const randU = (half) => (rng() * 2 - 1) * half;
  return Array.from({ length: 10 }, (_, idx) => ({
    seed: 400000 + idx * 29,
    jx: randU(0.35),
    jw: randU(0.08),
    jz: randU(0.35)
  }));
})();

function makeRandomCases() {
  const rng = createRng(20260601);
  const u = (lo, hi, step) => {
    const raw = lo + rng() * (hi - lo);
    return Number((Math.round(raw / step) * step).toFixed(2));
  };
  return [1, 2, 3].map((idx) => {
    const hookRest = u(0.05, 0.45, 0.05);
    return {
      id: `R${idx}`,
      group: 'random',
      name: `未知ランダム#${idx}`,
      overrides: {
        homeX: -u(10, 27, 1),
        homeZ: u(9, 24, 1),
        homeY: 30 + u(10, 25, 1),
        targetAngleDeg: u(4, 34, 1),
        pauseSec: u(0.35, 1.8, 0.05),
        vDown: u(5.5, 16.5, 0.5),
        tDelay: u(0.0, 0.55, 0.05),
        plateFriction: u(0.08, 0.60, 0.02),
        mouthScale: u(0.85, 1.35, 0.05),
        linDampRate: u(0.14, 0.58, 0.02),
        angDampRate: u(0.25, 1.05, 0.05),
        plateTiltK: u(16, 100, 4),
        hookRestitution: hookRest,
        plateRestitution: Number((hookRest * 0.7).toFixed(2))
      }
    };
  });
}

export const BENCH_CASES = [
  { id: 'B1', group: 'base', name: '標準6°', overrides: { targetAngleDeg: 6 } },
  { id: 'B2', group: 'base', name: '標準15°', overrides: { targetAngleDeg: 15 } },
  { id: 'B3', group: 'base', name: '標準25°', overrides: { targetAngleDeg: 25 } },

  { id: 'D1', group: 'dist', name: '近低(X-10,Z10,Y40)', overrides: { homeX: -10, homeZ: 10, homeY: 40, targetAngleDeg: 8 } },
  { id: 'D2', group: 'dist', name: '遠高(X-28,Z24,Y55)', overrides: { homeX: -28, homeZ: 24, homeY: 55, targetAngleDeg: 10 } },
  { id: 'D3', group: 'dist', name: '非対称高(X-12,Z22,Y53)', overrides: { homeX: -12, homeZ: 22, homeY: 53, targetAngleDeg: 14 } },

  { id: 'T1', group: 'timing', name: '低速大ラグ(v5.5,lag0.5)', overrides: { vDown: 5.5, tDelay: 0.50, targetAngleDeg: 10 } },
  { id: 'T2', group: 'timing', name: '高速短停止(v16,p0.35,lag0)', overrides: { vDown: 16.0, pauseSec: 0.35, tDelay: 0.0, targetAngleDeg: 12 } },
  { id: 'T3', group: 'timing', name: '長停止18°(p1.8)', overrides: { pauseSec: 1.8, targetAngleDeg: 18 } },

  { id: 'P1', group: 'phys', name: '低摩擦低減衰', overrides: { plateFriction: 0.07, linDampRate: 0.14, targetAngleDeg: 10 } },
  { id: 'P2', group: 'phys', name: '高摩擦高減衰', overrides: { plateFriction: 0.58, linDampRate: 0.60, targetAngleDeg: 12 } },
  { id: 'P3', group: 'phys', name: '狭開口高角(0.84x,35°)', overrides: { mouthScale: 0.84, targetAngleDeg: 35 } },

  ...makeRandomCases(),

  { id: 'X1', group: 'impossible', name: '不能(上昇不足Y33)', overrides: { homeY: 33.0 } }
];

function applyOverrides(S, overrides = {}) {
  for (const [k, v] of Object.entries(overrides)) {
    if (k === 'mouthScale') setMouthScale(S, v);
    else S[k] = v;
  }
  return S;
}

function makeStateForCase(benchCase, seed = 1) {
  const S = createSimState({ rng: createRng(seed) });
  applyOverrides(S, benchCase.overrides);
  resetPhysics(S, true);
  return S;
}

function captureScalarSnapshot(S) {
  return {
    phase: S.phase, timer: S.timer, holdX: S.holdX, holdZ: S.holdZ,
    hx: S.hx, hy: S.hy, hz: S.hz, hvx: S.hvx, hvz: S.hvz,
    stopTauX: S.stopTauX, effectiveDelay: S.effectiveDelay, lastJitter: S.lastJitter,
    px: S.px, py: S.py, pz: S.pz,
    qx: S.qx, qy: S.qy, qz: S.qz, qw: S.qw,
    vx: S.vx, vy: S.vy, vz: S.vz, wx: S.wx, wy: S.wy, wz: S.wz,
    ppx: S.ppx, ppy: S.ppy, ppz: S.ppz,
    pqx: S.pqx, pqy: S.pqy, pqz: S.pqz, pqw: S.pqw,
    chainTension: S.chainTension,
    plateLift: S.plateLift, platePrevLift: S.platePrevLift, plateVel: S.plateVel,
    plateTiltX: S.plateTiltX, plateTiltZ: S.plateTiltZ, plateWx: S.plateWx, plateWz: S.plateWz,
    maxLift: S.maxLift, winHoldTimer: S.winHoldTimer,
    contacts: S.contacts, everHookHit: S.everHookHit, win: S.win
  };
}

function restoreScalarSnapshot(S, snap) {
  Object.assign(S, snap);
  S.resultText = '';
  S.accum = 0;
  S._fcCount = 0;
  S._fcFloorCount = 0;
  S.contactPoolCount = 0;
  S._floorPoolCount = 0;
  S._hookPoolCount = 0;
}

function getHookPocketCenter(S) {
  const pts = S.hookPts;
  const p2 = pts[2], p4 = pts[4], p6 = pts[6];
  return [
    (p2[0] + p4[0] + p6[0]) / 3,
    (p2[1] + p4[1] + p6[1]) / 3,
    0
  ];
}

function runScoredTrial(S, cand, { useNoise, hardReset, seed, jx = 0, jw = 0, jz = 0, prefixSnap = null }) {
  S.rng = createRng(seed);
  const prevNoise = [S.nResid, S.nJitter, S.nVib, S.nTwist];
  if (!useNoise) {
    S.nResid = 0; S.nJitter = 0; S.nVib = 0; S.nTwist = 0;
  }

  const tx = clamp(cand.targetX + jx, S.homeX + 0.5, BOUND_X_MAX);
  const tw = Math.max(0, cand.waitDur + jw);
  const tz = clamp(cand.targetZ + jz, BOUND_Z_MIN, S.homeZ - 0.5);

  if (prefixSnap) {
    restoreScalarSnapshot(S, prefixSnap);
    startMoveZ(S);
    S.demo = { type: 'good', step: 'Z', timer: 0, targetX: tx, waitDur: 0, targetZ: tz };
  } else {
    S.vx = 0; S.vy = 0; S.vz = 0;
    resetPhysics(S, hardReset);
    S.demo = { type: 'good', step: 'X', timer: 0, targetX: tx, waitDur: tw, targetZ: tz };
  }

  const maxSteps = computeMaxSimSteps(S, tx, prefixSnap ? 0 : tw, tz);
  const pocket = getHookPocketCenter(S);
  const normBuf = [0, 0, 0];
  let minThread = 1e9;
  let minHookDist = 1e9;

  for (let i = 0; i < maxSteps && S.phase !== 'RESULT'; i++) {
    stepDemo(S, FIXED_DT);
    stepSub(S, FIXED_DT);

    if ((i & 7) === 0 && (S.phase === 'DOWN' || S.phase === 'PAUSE' || S.phase === 'UP')) {
      const pky = pocket[1] + S.plateLift;
      if (S.py - R < pky + 4.0) {
        const dx = pocket[0] - S.px;
        const dy = pky - S.py;
        const dz = pocket[2] - S.pz;
        const dCenter = Math.hypot(dx, dy, dz);
        const dApproxRing = Math.abs(dCenter - R);
        if (dApproxRing < minHookDist) minHookDist = dApproxRing;

        qRot(0, 0, 1, S.qx, S.qy, S.qz, S.qw, normBuf);
        const dPerp = Math.abs(dx * normBuf[0] + dy * normBuf[1] + dz * normBuf[2]);
        const dPar = Math.sqrt(Math.max(0, dx * dx + dy * dy + dz * dz - dPerp * dPerp));
        const dThread = Math.hypot(dPerp, Math.max(0, dPar - (R - 1.2)));
        if (dThread < minThread) minThread = dThread;
      }
    }

    if (S.phase === 'UP' && S.win && S.plateLift >= SAFE_WIN_LIFT) break;
    if (S.phase === 'UP' && S.plateLift <= 0.001 && (S.py - R - rRing) > CLEAR_HOOK_Y) break;
    if (S.phase === 'UP' && S.plateLift <= 0.001 && !S.everHookHit && S.timer > 0.12) {
      if (Math.hypot(S.px, S.pz) > 12.5) break;
    }
  }

  [S.nResid, S.nJitter, S.nVib, S.nTwist] = prevNoise;

  let score;
  if (S.win) {
    score = 1000 + 20 * Math.min(S.maxLift, SAFE_WIN_LIFT) + 50 * Math.min(1, S.winHoldTimer / WIN_HOLD_SEC);
  } else if (S.maxLift > 0.05) {
    score = 300 + 120 * S.maxLift;
  } else if (S.everHookHit) {
    score = 120 + 100 / (1 + minHookDist);
  } else {
    score = 100 / (1 + minThread + 0.5 * minHookDist);
  }

  return {
    win: S.win,
    maxLift: Math.min(S.maxLift, SAFE_WIN_LIFT),
    everHookHit: S.everHookHit,
    score
  };
}

function evaluateIndependent(benchCase, plan) {
  if (!plan || !plan.found) {
    return { winRate: 0, wins: 0, avgLift: 0 };
  }
  const S = makeStateForCase(benchCase, 1);
  let wins = 0;
  let liftSum = 0;
  for (const s of EVAL_SAMPLES) {
    const r = runScoredTrial(S, plan, {
      useNoise: true,
      hardReset: false,
      seed: s.seed,
      jx: s.jx,
      jw: s.jw,
      jz: s.jz
    });
    if (r.win) wins++;
    liftSum += r.maxLift;
  }
  return {
    winRate: Number(((wins / EVAL_SAMPLES.length) * 100).toFixed(1)),
    wins,
    avgLift: Number((liftSum / EVAL_SAMPLES.length).toFixed(2))
  };
}

function probePendulumPeriod(benchCase) {
  const S = makeStateForCase(benchCase, 77);
  S.nResid = 0; S.nJitter = 0; S.nVib = 0; S.nTwist = 0;
  resetPhysics(S, true);
  const probeX = clamp(0, S.homeX + 2.0, BOUND_X_MAX);
  S.demo = { type: 'good', step: 'X', timer: 0, targetX: probeX, waitDur: 3.0, targetZ: S.homeZ - 1.0 };

  let waitT = 0;
  let prevRelVx = 0;
  const crossings = [];
  let maxAmp = 0;

  for (let i = 0; i < 6 * 480; i++) {
    stepDemo(S, FIXED_DT);
    stepSub(S, FIXED_DT);
    if (S.phase === 'WAIT_Z') {
      waitT += FIXED_DT;
      const dx = Math.abs(S.px - S.hx);
      if (dx > maxAmp) maxAmp = dx;
      const relVx = S.vx - S.hvx;
      if (waitT > 0.12 && prevRelVx !== 0 && ((prevRelVx < 0 && relVx >= 0) || (prevRelVx > 0 && relVx <= 0))) {
        crossings.push(waitT);
        if (crossings.length >= 4) break;
      }
      prevRelVx = relVx;
    }
  }
  let period = 1.03;
  if (crossings.length >= 3) {
    period = clamp(crossings[2] - crossings[0], 0.75, 1.45);
  } else if (crossings.length >= 2) {
    period = clamp((crossings[1] - crossings[0]) * 2, 0.75, 1.45);
  }
  return { period, maxAmp: clamp(maxAmp, 2.5, 10.0) };
}

function computeOracleForCase(benchCase) {
  const t0 = performance.now();
  const S = makeStateForCase(benchCase, 1);

  const maxRingBottom = S.homeY - L_CHAIN - 2 * R - rRing;
  if (maxRingBottom < WIN_LIFT_CM - 0.5) {
    return {
      winRate: 0,
      wins: 0,
      cand: null,
      ms: Math.round(performance.now() - t0),
      note: 'geometric-impossible'
    };
  }

  const { period, maxAmp } = probePendulumPeriod(benchCase);
  const xMin = Math.max(S.homeX + 0.5, -Math.min(8.5, maxAmp + 3.0));
  const xMax = Math.min(BOUND_X_MAX - 0.2, Math.min(8.5, maxAmp + 3.0));
  const zMin = Math.max(BOUND_Z_MIN + 0.2, -6.0);
  const zMax = Math.min(S.homeZ - 0.5, 7.5);
  const wMax = S.linDampRate < 0.22 ? period * 1.60 : period * 1.08;

  const linSpace = (a, b, n) => Array.from({ length: n }, (_, i) => Number((a + (b - a) * (i / (n - 1))).toFixed(2)));
  const xs = linSpace(xMin, xMax, 10);
  const ws = linSpace(0, wMax, 8);
  const zs = linSpace(zMin, zMax, 10);

  // Stage A: Prefix分岐で 10*8*10 = 800 点を走査
  const scored = [];
  for (const x of xs) {
    S.rng = createRng(100);
    const savedNoise = [S.nResid, S.nJitter, S.nVib, S.nTwist];
    S.nResid = 0; S.nJitter = 0; S.nVib = 0; S.nTwist = 0;
    resetPhysics(S, true);
    S.demo = { type: 'good', step: 'X', timer: 0, targetX: x, waitDur: wMax + 1.0, targetZ: zMin };
    for (let i = 0; i < 4800; i++) {
      stepDemo(S, FIXED_DT);
      if (S.phase === 'WAIT_Z') break;
      stepSub(S, FIXED_DT);
    }

    let curW = 0;
    let snapCur = captureScalarSnapshot(S);
    for (const w of ws) {
      restoreScalarSnapshot(S, snapCur);
      const dw = w - curW;
      if (dw > 1e-6) {
        const waitSteps = Math.round(dw / FIXED_DT);
        S.demo = null;
        for (let i = 0; i < waitSteps; i++) stepSub(S, FIXED_DT);
      }
      curW = w;
      snapCur = captureScalarSnapshot(S);

      for (const z of zs) {
        const r = runScoredTrial(
          S,
          { targetX: x, waitDur: 0, targetZ: z },
          { useNoise: false, hardReset: true, seed: 200, prefixSnap: snapCur }
        );
        scored.push({ targetX: x, waitDur: w, targetZ: z, score: r.score, win: r.win });
      }
    }
    [S.nResid, S.nJitter, S.nVib, S.nTwist] = savedNoise;
  }

  scored.sort((a, b) => b.score - a.score);

  // 多峰性ニッチング：空間的に離れた上位6盆地を抽出
  const basins = [];
  for (const c of scored) {
    if (basins.length >= 6) break;
    const close = basins.some((b) =>
      Math.abs(b.targetX - c.targetX) < 1.2 &&
      Math.abs(b.targetZ - c.targetZ) < 1.4 &&
      Math.abs(b.waitDur - c.waitDur) < 0.16
    );
    if (!close) basins.push({ ...c });
  }

  // まず各盆地を決定論で1段山登りしてニアミス盆地を獲得域へ押し上げる
  for (let bi = 0; bi < basins.length; bi++) {
    let cur = basins[bi];
    const dirs = [[0.5, 0, 0], [-0.5, 0, 0], [0, 0.07, 0], [0, -0.07, 0], [0, 0, 0.6], [0, 0, -0.6]];
    for (const [ox, ow, oz] of dirs) {
      const nxt = {
        targetX: Number(clamp(cur.targetX + ox, S.homeX + 0.5, BOUND_X_MAX - 0.2).toFixed(2)),
        waitDur: Number(Math.max(0, cur.waitDur + ow).toFixed(2)),
        targetZ: Number(clamp(cur.targetZ + oz, BOUND_Z_MIN + 0.2, S.homeZ - 0.5).toFixed(2))
      };
      const r = runScoredTrial(S, nxt, { useNoise: false, hardReset: true, seed: 250 });
      if (r.score > cur.score) cur = { ...nxt, score: r.score, win: r.win };
    }
    basins[bi] = cur;
  }

  // ロバストMC評価（無損失早期枝刈り付き）
  const evalOracleMc = (cand, minWinsToMatch = 0) => {
    let wins = 0;
    let scoreSum = 0;
    const n = ORACLE_MC_SAMPLES.length;
    for (let i = 0; i < n; i++) {
      const s = ORACLE_MC_SAMPLES[i];
      const r = runScoredTrial(S, cand, {
        useNoise: true, hardReset: false, seed: s.seed, jx: s.jx, jw: s.jw, jz: s.jz
      });
      if (r.win) wins++;
      scoreSum += r.score;
      if (wins + (n - 1 - i) < minWinsToMatch) {
        return { wins: -1, avgScore: -1 };
      }
    }
    return { wins, avgScore: scoreSum / n };
  };

  const refined = [];
  for (const b of basins.slice(0, 5)) {
    let cur = { targetX: b.targetX, waitDur: b.waitDur, targetZ: b.targetZ };
    let curEval = evalOracleMc(cur, 0);
    for (const [dx, dw, dz] of [[0.55, 0.07, 0.65], [0.22, 0.035, 0.28]]) {
      const dirs = [
        [dx, 0, 0], [-dx, 0, 0],
        [0, dw, 0], [0, -dw, 0],
        [0, 0, dz], [0, 0, -dz]
      ];
      let best = cur;
      let bestEval = curEval;
      for (const [ox, ow, oz] of dirs) {
        const nxt = {
          targetX: Number(clamp(cur.targetX + ox, S.homeX + 0.5, BOUND_X_MAX - 0.2).toFixed(2)),
          waitDur: Number(Math.max(0, cur.waitDur + ow).toFixed(2)),
          targetZ: Number(clamp(cur.targetZ + oz, BOUND_Z_MIN + 0.2, S.homeZ - 0.5).toFixed(2))
        };
        const ev = evalOracleMc(nxt, bestEval.wins);
        if (ev.wins > bestEval.wins || (ev.wins === bestEval.wins && ev.avgScore > bestEval.avgScore)) {
          best = nxt;
          bestEval = ev;
        }
      }
      cur = best;
      curEval = bestEval;
    }
    refined.push({ ...cur, oracleMcWins: curEval.wins, oracleMcScore: curEval.avgScore });
  }

  refined.sort((a, b) => (b.oracleMcWins - a.oracleMcWins) || (b.oracleMcScore - a.oracleMcScore));

  let bestIndep = { winRate: 0, wins: 0, avgLift: 0, cand: null };
  for (const cand of refined.slice(0, 3)) {
    const ev = evaluateIndependent(benchCase, { found: true, ...cand });
    if (ev.wins > bestIndep.wins || (ev.wins === bestIndep.wins && ev.avgLift > bestIndep.avgLift)) {
      bestIndep = { ...ev, cand };
    }
  }

  return {
    winRate: bestIndep.winRate,
    wins: bestIndep.wins,
    cand: bestIndep.cand,
    ms: Math.round(performance.now() - t0)
  };
}

function runCurrentPlanner(benchCase) {
  clearPlanCache();
  const S = makeStateForCase(benchCase, 10);
  const t0 = performance.now();
  const job = createDemoPlannerJob(S, { mcTrials: 20 });
  let st;
  do {
    st = job.step();
  } while (!st.done);
  const ms = Math.round(performance.now() - t0);
  return { plan: st.result, ms };
}

function runCaseTask({ benchCase, doOracle, cachedOracle }) {
  const oracle = doOracle ? computeOracleForCase(benchCase) : cachedOracle;
  const { plan, ms } = runCurrentPlanner(benchCase);
  const indep = evaluateIndependent(benchCase, plan);
  return { id: benchCase.id, benchCase, oracle, plan, ms, indep };
}

function formatRow(r) {
  const rep = r.plan.found ? r.plan.winRate : 0;
  const orc = r.oracle ? r.oracle.winRate : null;
  const gap = orc !== null ? Number((orc - r.indep.winRate).toFixed(1)) : null;
  const coord = r.plan.found
    ? `(${r.plan.targetX.toFixed(2)}, ${r.plan.waitDur.toFixed(2)}, ${r.plan.targetZ.toFixed(2)})`
    : '(ルートなし)';
  return (
    `${r.benchCase.id.padEnd(2)} | ${r.benchCase.name.padEnd(27)} | ${String(rep).padStart(4)}% | ` +
    `${r.indep.winRate.toFixed(1).padStart(6)}% | ` +
    `${orc !== null ? orc.toFixed(1).padStart(6) + '%' : '   N/A '} | ` +
    `${gap !== null ? (gap >= 0 ? '+' : '') + gap.toFixed(1).padStart(6) + 'pt' : '     N/A'} | ` +
    `${String(r.ms).padStart(8)} | ${coord}`
  );
}

if (!isMainThread) {
  parentPort.on('message', (msg) => {
    if (msg.type === 'task') {
      const result = runCaseTask(msg);
      parentPort.postMessage({ type: 'done', result });
    }
  });
} else {
  const args = process.argv.slice(2);
  const doOracle = args.includes('--oracle');
  const caseArg = args.find((a) => a.startsWith('--case='));
  const targetId = caseArg ? caseArg.split('=')[1] : null;
  const workersArg = args.find((a) => a.startsWith('--workers='));
  const cpuCount = typeof os.availableParallelism === 'function' ? os.availableParallelism() : os.cpus().length;
  const requestedWorkers = workersArg ? parseInt(workersArg.split('=')[1], 10) : Math.max(1, Math.min(cpuCount - 2, 8));

  const cases = targetId ? BENCH_CASES.filter((c) => c.id === targetId) : BENCH_CASES;
  const workerCount = Math.max(1, Math.min(requestedWorkers, cases.length));

  let oracleMap = {};
  if (fs.existsSync(ORACLE_CACHE_PATH)) {
    oracleMap = JSON.parse(fs.readFileSync(ORACLE_CACHE_PATH, 'utf8'));
  }

  const tAll = performance.now();
  console.log(`実行開始: ${cases.length}件 / 並列ワーカー数=${workerCount} / Oracle計算=${doOracle ? 'ON' : 'OFF'}`);
  console.log('進捗  | ID | 設定名                      | 申告% | 実測50% | Oracle% | ギャップ | 時間(ms) | 座標(X, W, Z)');
  console.log('------+----+-----------------------------+-------+---------+---------+----------+----------+-------------------------');

  const resultsById = new Map();
  let nextIdx = 0;
  let doneCount = 0;

  const finalize = () => {
    console.log('\n=== 整理表（ケース順） ===');
    console.log('ID | 設定名                      | 申告% | 実測50% | Oracle% | ギャップ | 時間(ms) | 座標(X, W, Z)');
    console.log('---+-----------------------------+-------+---------+---------+----------+----------+-------------------------');

    const gaps = [];
    const biases = [];
    const times = [];
    let impossibleOk = true;

    for (const bc of cases) {
      const r = resultsById.get(bc.id);
      console.log(formatRow(r));
      times.push(r.ms);
      const rep = r.plan.found ? r.plan.winRate : 0;
      const orc = r.oracle ? r.oracle.winRate : null;
      if (bc.group === 'impossible') {
        if (r.plan.found || r.indep.winRate > 0) impossibleOk = false;
      } else if (orc !== null && orc >= 20) {
        gaps.push(Number((orc - r.indep.winRate).toFixed(1)));
        biases.push(rep - r.indep.winRate);
      }
    }

    times.sort((a, b) => a - b);
    const medTime = times[Math.floor(times.length / 2)] || 0;
    const mean = (arr) => (arr.length ? arr.reduce((a, b) => a + b, 0) / arr.length : 0);

    console.log('\n--- サマリー ---');
    if (gaps.length) {
      console.log(`可解ケース(Oracle>=20%): ${gaps.length}件`);
      console.log(`平均対Oracleギャップ : ${mean(gaps).toFixed(1)} pt (目標 <= 5.0 pt)`);
      console.log(`最大対Oracleギャップ : ${Math.max(...gaps).toFixed(1)} pt (目標 <= 12.0 pt)`);
      console.log(`平均申告バイアス     : ${(mean(biases) >= 0 ? '+' : '') + mean(biases).toFixed(1)} pt (目標 ±4.0 pt以内)`);
    }
    console.log(`不能検知(X1)         : ${impossibleOk ? 'PASS' : 'FAIL'}`);
    console.log(`探索時間 中央値      : ${medTime} ms (Node単一スレッド目標 <= 3500 ms)`);
    console.log(`ベンチ総所要時間     : ${((performance.now() - tAll) / 1000).toFixed(1)} s`);
  };

  const workers = [];
  const dispatch = (w) => {
    if (nextIdx >= cases.length) {
      w.terminate();
      return;
    }
    const bc = cases[nextIdx++];
    w.postMessage({
      type: 'task',
      benchCase: bc,
      doOracle,
      cachedOracle: oracleMap[bc.id] || null
    });
  };

  for (let i = 0; i < workerCount; i++) {
    const w = new Worker(new URL(import.meta.url));
    workers.push(w);
    w.on('message', (msg) => {
      if (msg.type === 'done') {
        const r = msg.result;
        doneCount++;
        resultsById.set(r.id, r);
        if (doOracle && r.oracle) {
          oracleMap[r.id] = r.oracle;
          fs.writeFileSync(ORACLE_CACHE_PATH, JSON.stringify(oracleMap, null, 2));
        }
        const tag = `[${String(doneCount).padStart(2)}/${String(cases.length).padStart(2)}]`;
        console.log(`${tag} ${formatRow(r)}`);
        if (doneCount === cases.length) {
          workers.forEach((wk) => wk.terminate());
          finalize();
        } else {
          dispatch(w);
        }
      }
    });
    w.on('error', (err) => {
      console.error('Worker error:', err);
      process.exitCode = 1;
    });
    dispatch(w);
  }
}