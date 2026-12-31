// 汎用3段階ハイブリッド最適ルート探索コア v6.6
// （ハードコード座標ゼロ・全工程厳密480Hz/4反復・11点X高密度グリッド・3層完全分離サンプル[10/14/20]）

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
  L_CHAIN,
  HOOK_TOP_Y,
  WIN_LIFT_CM,
  WIN_HOLD_SEC,
  clamp,
  createRng
} from './constants.js';
import {
  createSimState,
  resetPhysics,
  setMouthScale,
  clearFrictionBuffer,
  startMoveX,
  stopMoveX,
  startMoveZ,
  stopMoveZ,
  stepDemo,
  stepSub,
  getHeadLowY
} from './physics.js';

const CLEAR_HOOK_Y = HOOK_TOP_Y + rHook + 2.5;
const SAFE_WIN_LIFT = 6.0;
const DEFAULT_MC_TRIALS = 20;

const SEARCH_MC_TRIALS = 10;  // 12盆地スクリーニング＋上位4盆地ロバスト最適化用
const SELECT_MC_TRIALS = 14;  // 磨き込み済み上位4盆地の過適合排除・最終勝者選別用（完全独立）

// 3層完全分離ソルト（探索 / モデル選別 / 最終ホールドアウト検証）
const SEARCH_SALT = 0x51A7B3;
const SELECT_SALT = 0xC2B2AE;
const HOLDOUT_SALT = 0x9E3779;

function hashString32(str, salt = 0) {
  let h = (2166136261 ^ salt) >>> 0;
  for (let i = 0; i < str.length; i++) {
    h ^= str.charCodeAt(i);
    h = Math.imul(h, 16777619) >>> 0;
  }
  return h || 1;
}

export function snapshotConfig(S) {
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
    S.yawDampC.toFixed(2),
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

export function buildStratifiedMcSamples(trials, baseSeed, humanMargin = true) {
  const rng = createRng(baseSeed);
  const makeStratAxis = (half) => {
    if (!humanMargin) return new Array(trials).fill(0);
    const arr = Array.from({ length: trials }, (_, i) => {
      const u = (i + rng()) / trials;
      return (u * 2 - 1) * half;
    });
    for (let i = arr.length - 1; i > 0; i--) {
      const j = Math.floor(rng() * (i + 1));
      const tmp = arr[i]; arr[i] = arr[j]; arr[j] = tmp;
    }
    return arr;
  };
  const jxArr = makeStratAxis(0.35);
  const jwArr = makeStratAxis(0.08);
  const jzArr = makeStratAxis(0.35);
  return Array.from({ length: trials }, (_, idx) => ({
    seed: ((baseSeed ^ ((idx + 1) * 2654435761)) >>> 0) || (idx + 1),
    jx: jxArr[idx],
    jw: jwArr[idx],
    jz: jzArr[idx]
  }));
}

export function createConfiguredSim(cfg, seed = 1) {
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
  setMouthScale(sim, cfg.mouthScale);
  sim.linDampRate = cfg.linDampRate;
  sim.angDampRate = cfg.angDampRate;
  sim.contactDampRate = cfg.contactDampRate;
  sim.yawSpringK = cfg.yawSpringK;
  sim.yawDampC = cfg.yawDampC;
  sim.hookRestitution = cfg.hookRestitution;
  sim.plateRestitution = cfg.plateRestitution;
  sim.plateTiltK = cfg.plateTiltK;
  sim.plateTiltMax = cfg.plateTiltMax;
  sim.nResid = cfg.nResid;
  sim.nJitter = cfg.nJitter;
  sim.nVib = cfg.nVib;
  sim.nTwist = cfg.nTwist;
  return sim;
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
  S.phase = snap.phase; S.timer = snap.timer; S.holdX = snap.holdX; S.holdZ = snap.holdZ;
  S.hx = snap.hx; S.hy = snap.hy; S.hz = snap.hz; S.hvx = snap.hvx; S.hvz = snap.hvz;
  S.stopTauX = snap.stopTauX; S.effectiveDelay = snap.effectiveDelay; S.lastJitter = snap.lastJitter;
  S.px = snap.px; S.py = snap.py; S.pz = snap.pz;
  S.qx = snap.qx; S.qy = snap.qy; S.qz = snap.qz; S.qw = snap.qw;
  S.vx = snap.vx; S.vy = snap.vy; S.vz = snap.vz; S.wx = snap.wx; S.wy = snap.wy; S.wz = snap.wz;
  S.ppx = snap.ppx; S.ppy = snap.ppy; S.ppz = snap.ppz;
  S.pqx = snap.pqx; S.pqy = snap.pqy; S.pqz = snap.pqz; S.pqw = snap.pqw;
  S.chainTension = snap.chainTension;
  S.plateLift = snap.plateLift; S.platePrevLift = snap.platePrevLift; S.plateVel = snap.plateVel;
  S.plateTiltX = snap.plateTiltX; S.plateTiltZ = snap.plateTiltZ; S.plateWx = snap.plateWx; S.plateWz = snap.plateWz;
  S.maxLift = snap.maxLift; S.winHoldTimer = snap.winHoldTimer;
  S.contacts = snap.contacts; S.everHookHit = snap.everHookHit; S.win = snap.win;
  S.resultText = '';
  S.accum = 0;
  clearFrictionBuffer(S);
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

function computeContinuousScore(S, minThread, minHookDist) {
  if (S.win) {
    return 1000
      + 20 * Math.min(S.maxLift, SAFE_WIN_LIFT)
      + 50 * Math.min(1, S.winHoldTimer / WIN_HOLD_SEC);
  }
  if (S.maxLift > 0.05) {
    return 300 + 120 * S.maxLift;
  }
  if (S.everHookHit) {
    return 120 + 100 / (1 + minHookDist);
  }
  return 100 / (1 + minThread + 0.5 * minHookDist);
}

function canEarlyAbortMiss(S) {
  if (S.plateLift > 0.001 || S.everHookHit) return false;
  if (S.phase === 'PAUSE' && S.timer >= 0.16) {
    const r2 = S.px * S.px + S.pz * S.pz;
    const h2 = S.hx * S.hx + S.hz * S.hz;
    if (r2 > 110.25 && h2 > 90.25) {
      const radialDot = S.px * S.vx + S.pz * S.vz;
      if (radialDot >= -4.0 * Math.sqrt(r2)) return true;
    }
  } else if (S.phase === 'UP') {
    if ((S.py - R - rRing) > CLEAR_HOOK_Y) return true;
    if (S.timer > 0.12 && (S.px * S.px + S.pz * S.pz) > 125.0) return true;
  }
  return false;
}

function runDescentAndLiftExact(S, maxSteps, pocket) {
  let minThread = 1e9;
  let minHookDist = 1e9;
  const w = S._w;

  for (let i = 0; i < maxSteps && S.phase !== 'RESULT'; i++) {
    stepSub(S, FIXED_DT);

    if ((i & 7) === 0 && (S.phase === 'DOWN' || S.phase === 'PAUSE' || S.phase === 'UP')) {
      const pky = pocket[1] + S.plateLift;
      if (S.py - R < pky + 4.0) {
        const dx = pocket[0] - S.px;
        const dy = pky - S.py;
        const dz = pocket[2] - S.pz;
        const dCenter = Math.sqrt(dx * dx + dy * dy + dz * dz);
        const dApproxRing = Math.abs(dCenter - R);
        if (dApproxRing < minHookDist) minHookDist = dApproxRing;

        const dPerp = Math.abs(dx * w.nx + dy * w.ny + dz * w.nz);
        const dPar = Math.sqrt(Math.max(0, dx * dx + dy * dy + dz * dz - dPerp * dPerp));
        const dR = Math.max(0, dPar - (R - 1.2));
        const dThread = Math.sqrt(dPerp * dPerp + dR * dR);
        if (dThread < minThread) minThread = dThread;
      }
    }

    if (S.phase === 'UP' && S.win && S.plateLift >= SAFE_WIN_LIFT) break;
    if ((i & 15) === 0 && canEarlyAbortMiss(S)) break;
  }

  return {
    win: S.win,
    maxLift: Math.min(S.maxLift, SAFE_WIN_LIFT),
    everHookHit: S.everHookHit,
    score: computeContinuousScore(S, minThread, minHookDist)
  };
}

export function runTrialOnSim(
  S, cfg, cand,
  { useNoise, hardReset, seed, jx = 0, jw = 0, jz = 0, trackMoveTimes = false }
) {
  S.rng = createRng(seed);
  if (useNoise) {
    S.nResid = cfg.nResid; S.nJitter = cfg.nJitter; S.nVib = cfg.nVib; S.nTwist = cfg.nTwist;
  } else {
    S.nResid = 0; S.nJitter = 0; S.nVib = 0; S.nTwist = 0;
  }

  S.vx = 0; S.vy = 0; S.vz = 0;
  resetPhysics(S, hardReset);

  const tx = clamp(cand.targetX + jx, cfg.homeX + 0.5, BOUND_X_MAX);
  const tw = Math.max(0, cand.waitDur + jw);
  const tz = clamp(cand.targetZ + jz, BOUND_Z_MIN, cfg.homeZ - 0.5);

  S.demo = {
    type: 'good',
    step: 'X',
    timer: 0,
    targetX: tx,
    waitDur: tw,
    targetZ: tz
  };

  const maxSteps = computeMaxSimSteps(cfg, tx, tw, tz);
  const pocket = getHookPocketCenter(S);
  const w = S._w;
  let minThread = 1e9;
  let minHookDist = 1e9;
  let tMoveX = 0;
  let tMoveZ = 0;

  for (let i = 0; i < maxSteps && S.phase !== 'RESULT'; i++) {
    stepDemo(S, FIXED_DT);
    if (trackMoveTimes) {
      if (S.phase === 'MOVE_X') tMoveX += FIXED_DT;
      else if (S.phase === 'MOVE_Z') tMoveZ += FIXED_DT;
    }
    stepSub(S, FIXED_DT);

    if ((i & 7) === 0 && (S.phase === 'DOWN' || S.phase === 'PAUSE' || S.phase === 'UP')) {
      const pky = pocket[1] + S.plateLift;
      if (S.py - R < pky + 4.0) {
        const dx = pocket[0] - S.px;
        const dy = pky - S.py;
        const dz = pocket[2] - S.pz;
        const dCenter = Math.sqrt(dx * dx + dy * dy + dz * dz);
        const dApproxRing = Math.abs(dCenter - R);
        if (dApproxRing < minHookDist) minHookDist = dApproxRing;

        const dPerp = Math.abs(dx * w.nx + dy * w.ny + dz * w.nz);
        const dPar = Math.sqrt(Math.max(0, dx * dx + dy * dy + dz * dz - dPerp * dPerp));
        const dR = Math.max(0, dPar - (R - 1.2));
        const dThread = Math.sqrt(dPerp * dPerp + dR * dR);
        if (dThread < minThread) minThread = dThread;
      }
    }

    if (S.phase === 'UP' && S.win && S.plateLift >= SAFE_WIN_LIFT) break;
    if ((i & 15) === 0 && canEarlyAbortMiss(S)) break;
  }

  return {
    win: S.win,
    maxLift: Math.min(S.maxLift, SAFE_WIN_LIFT),
    everHookHit: S.everHookHit,
    score: computeContinuousScore(S, minThread, minHookDist),
    tMoveX,
    tMoveZ
  };
}

export function probePhysicsAndGrid(cfg) {
  const maxRingBottom = cfg.homeY - L_CHAIN - 2 * R - rRing;
  if (maxRingBottom < WIN_LIFT_CM - 0.6) {
    return {
      impossible: true,
      period: 1.03,
      maxAmp: 4.0,
      bounds: null,
      xs: [],
      ws: [],
      zsDesc: []
    };
  }

  const sim = createConfiguredSim(cfg, 77);
  sim.nResid = 0; sim.nJitter = 0; sim.nVib = 0; sim.nTwist = 0;
  resetPhysics(sim, true);

  const probeX = clamp(0, cfg.homeX + 2.0, BOUND_X_MAX - 0.2);
  sim.demo = { type: 'good', step: 'X', timer: 0, targetX: probeX, waitDur: 3.2, targetZ: cfg.homeZ - 1.0 };

  let waitT = 0;
  let prevRelVx = 0;
  const crossings = [];
  let maxAmp = 0;

  for (let i = 0; i < 6 * 480; i++) {
    stepDemo(sim, FIXED_DT);
    stepSub(sim, FIXED_DT);
    if (sim.phase === 'WAIT_Z') {
      waitT += FIXED_DT;
      const dx = Math.abs(sim.px - sim.hx);
      if (dx > maxAmp) maxAmp = dx;
      const relVx = sim.vx - sim.hvx;
      if (waitT > 0.12 && prevRelVx !== 0 && ((prevRelVx < 0 && relVx >= 0) || (prevRelVx > 0 && relVx <= 0))) {
        crossings.push(waitT);
        if (crossings.length >= 4) break;
      }
      prevRelVx = relVx;
    }
  }

  let period = 1.03;
  if (crossings.length >= 3) {
    period = clamp(crossings[2] - crossings[0], 0.72, 1.50);
  } else if (crossings.length >= 2) {
    period = clamp((crossings[1] - crossings[0]) * 2, 0.72, 1.50);
  }
  const amp = clamp(maxAmp, 2.2, 9.0);

  const xSpan = clamp(amp + 2.2, 5.2, 7.2);
  const xMin = Math.max(cfg.homeX + 0.5, -xSpan);
  const xMax = Math.min(BOUND_X_MAX - 0.2, xSpan);
  const zMin = Math.max(BOUND_Z_MIN + 0.2, -3.5);
  const zMax = Math.min(cfg.homeZ - 0.5, 6.8);
  const lowDamp = cfg.linDampRate < 0.22;
  const wMax = lowDamp ? period * 1.48 : period * 1.18;

  const linSpace = (a, b, n) => {
    if (n <= 1 || b <= a) return [Number(a.toFixed(2))];
    return Array.from({ length: n }, (_, i) => Number((a + (b - a) * (i / (n - 1))).toFixed(2)));
  };

  // 厳密480Hz 3重Prefix共有グリッド: 11(X) × 9(W) × 8(Z) = 792点 (ΔX ≈ 1.15cm)
  const xs = linSpace(xMin, xMax, 11);
  const ws = linSpace(0, wMax, lowDamp ? 10 : 9);
  const zsAsc = linSpace(zMin, zMax, 8);
  const zsDesc = [...zsAsc].reverse();

  return {
    impossible: false,
    period,
    maxAmp: amp,
    bounds: {
      xMin: cfg.homeX + 0.5,
      xMax: BOUND_X_MAX - 0.2,
      zMin: BOUND_Z_MIN + 0.2,
      zMax: cfg.homeZ - 0.5,
      wMax: Math.max(wMax + 0.35, period * 1.8)
    },
    xs,
    ws,
    zsDesc
  };
}

export function evaluateGridSlice(cfg, ix, targetX, ws, zsDesc, simReuse = null, preMoveXSnap = null) {
  const S = simReuse || createConfiguredSim(cfg, 100);
  S.rng = createRng(100);
  S.nResid = 0; S.nJitter = 0; S.nVib = 0; S.nTwist = 0;

  if (preMoveXSnap) {
    restoreScalarSnapshot(S, preMoveXSnap);
  } else {
    S.vx = 0; S.vy = 0; S.vz = 0;
    resetPhysics(S, true);
    startMoveX(S);
  }

  S.demo = null;
  const maxXSteps = Math.ceil((Math.abs(targetX - S.hx) / VX_HEAD + 1.5) / FIXED_DT);
  for (let i = 0; i < maxXSteps && S.hx < targetX && S.hx < BOUND_X_MAX; i++) {
    stepSub(S, FIXED_DT);
  }
  const nextMoveXSnap = captureScalarSnapshot(S);

  stopMoveX(S);
  let curW = 0;
  let snapW = captureScalarSnapshot(S);

  const pocket = getHookPocketCenter(S);
  const lowY = getHeadLowY(cfg);
  const dy = Math.max(1.0, cfg.homeY - lowY);
  const descentMaxSteps = Math.ceil(
    (Math.max(0, cfg.tDelay) + dy / Math.max(1.0, cfg.vDown) + clamp(cfg.pauseSec, 0.1, 5.0) + dy / VY_UP + 4.5) / FIXED_DT
  );

  const results = [];

  for (let wi = 0; wi < ws.length; wi++) {
    const w = ws[wi];
    restoreScalarSnapshot(S, snapW);
    const dw = w - curW;
    if (dw > 1e-6) {
      const waitSteps = Math.round(dw / FIXED_DT);
      for (let i = 0; i < waitSteps; i++) stepSub(S, FIXED_DT);
    }
    curW = w;
    snapW = captureScalarSnapshot(S);

    startMoveZ(S);
    let snapZ = captureScalarSnapshot(S);

    for (let zi = 0; zi < zsDesc.length; zi++) {
      const z = zsDesc[zi];
      restoreScalarSnapshot(S, snapZ);
      const maxZSteps = Math.ceil((Math.abs(S.hz - z) / VZ_HEAD + 1.5) / FIXED_DT);
      for (let i = 0; i < maxZSteps && S.hz > z && S.hz > BOUND_Z_MIN; i++) {
        stepSub(S, FIXED_DT);
      }
      snapZ = captureScalarSnapshot(S);

      stopMoveZ(S);
      const r = runDescentAndLiftExact(S, descentMaxSteps, pocket);
      results.push({
        ix,
        iw: wi,
        iz: zi,
        targetX,
        waitDur: w,
        targetZ: z,
        win: r.win,
        maxLift: r.maxLift,
        score: r.score
      });
    }
  }

  return { results, nextMoveXSnap };
}

function clampCand(cand, bounds) {
  return {
    targetX: Number(clamp(cand.targetX, bounds.xMin, bounds.xMax).toFixed(2)),
    waitDur: Number(clamp(cand.waitDur, 0, bounds.wMax).toFixed(2)),
    targetZ: Number(clamp(cand.targetZ, bounds.zMin, bounds.zMax).toFixed(2))
  };
}

// 3D台地密度スコアリング＋6セクター多様性ニッチング（未検証シフトなし・グリッド検証済み点をそのまま採用）
export function selectPlateauBasins(gridResults, nx, nw, nz, limit = 12) {
  const table = new Array(nx * nw * nz).fill(null);
  const idxOf = (ix, iw, iz) => (ix * nw + iw) * nz + iz;
  for (const r of gridResults) {
    table[idxOf(r.ix, r.iw, r.iz)] = r;
  }

  const enriched = gridResults.map((c) => {
    let winWeight = 0;
    let scoreWeighted = 0;
    let totalW = 0;
    for (let dx = -1; dx <= 1; dx++) {
      const nix = c.ix + dx;
      if (nix < 0 || nix >= nx) continue;
      for (let dw = -1; dw <= 1; dw++) {
        const niw = c.iw + dw;
        if (niw < 0 || niw >= nw) continue;
        for (let dz = -1; dz <= 1; dz++) {
          const niz = c.iz + dz;
          if (niz < 0 || niz >= nz) continue;
          const nb = table[idxOf(nix, niw, niz)];
          if (!nb) continue;
          const distMan = Math.abs(dx) + Math.abs(dw) + Math.abs(dz);
          const w = distMan === 0 ? 2.5 : (distMan === 1 ? 1.0 : (distMan === 2 ? 0.45 : 0.2));
          totalW += w;
          scoreWeighted += nb.score * w;
          if (nb.win) winWeight += w;
        }
      }
    }
    const density = totalW > 0 ? winWeight / totalW : 0;
    const smoothScore = totalW > 0 ? scoreWeighted / totalW : c.score;
    const plateauScore = (c.win ? 1000 : 0) + density * 950 + smoothScore * 0.45 + c.score * 0.15;
    return { ...c, density, smoothScore, plateauScore };
  });

  enriched.sort((a, b) => (b.plateauScore - a.plateauScore) || (b.score - a.score));

  const isClose = (a, b) =>
    Math.abs(a.targetX - b.targetX) < 1.20 &&
    Math.abs(a.targetZ - b.targetZ) < 1.30 &&
    Math.abs(a.waitDur - b.waitDur) < 0.13;

  const sectorKey = (c) => {
    if (c.targetZ > 3.0) return c.targetX < 0 ? 'F_L' : 'F_R';
    if (c.targetX <= -3.5) return 'L_OUT';
    if (c.targetX < 0) return 'L_IN';
    if (c.targetX < 3.5) return 'R_IN';
    return 'R_OUT';
  };

  const basins = [];
  for (const sk of ['R_IN', 'R_OUT', 'L_IN', 'L_OUT', 'F_R', 'F_L']) {
    if (basins.length >= limit) break;
    const hit = enriched.find((c) => sectorKey(c) === sk && !basins.some((b) => isClose(b, c)));
    if (hit) basins.push(hit);
  }
  for (const c of enriched) {
    if (basins.length >= limit) break;
    if (!basins.some((b) => isClose(b, c))) basins.push(c);
  }

  basins.sort((a, b) => b.plateauScore - a.plateauScore);
  return basins;
}

export function hillClimbDeterministic(cfg, basin, bounds, extraRound = false, simReuse = null) {
  const S = simReuse || createConfiguredSim(cfg, 250);
  let cur = { ...clampCand(basin, bounds), score: basin.score ?? -1, win: !!basin.win, plateauScore: basin.plateauScore ?? 0 };
  if (cur.win) return cur;

  const rounds = extraRound
    ? [[0.70, 0.07, 0.70], [0.35, 0.035, 0.35]]
    : [[0.65, 0.065, 0.65]];

  for (const [dx, dw, dz] of rounds) {
    const dirs = [
      [dx, 0, 0], [-dx, 0, 0],
      [0, dw, 0], [0, -dw, 0],
      [0, 0, dz], [0, 0, -dz]
    ];
    let best = cur;
    for (const [ox, ow, oz] of dirs) {
      const nxt = clampCand({
        targetX: cur.targetX + ox,
        waitDur: cur.waitDur + ow,
        targetZ: cur.targetZ + oz
      }, bounds);
      if (nxt.targetX === cur.targetX && nxt.waitDur === cur.waitDur && nxt.targetZ === cur.targetZ) continue;
      const r = runTrialOnSim(S, cfg, nxt, { useNoise: false, hardReset: true, seed: 250 });
      if (r.score > best.score) {
        best = { ...nxt, score: r.score, win: r.win, plateauScore: cur.plateauScore };
      }
    }
    cur = best;
    if (cur.win) break;
  }
  return cur;
}

export function evaluateCandMc(cfg, cand, samples, { minWinsToMatch = 0, simReuse = null } = {}) {
  const S = simReuse || createConfiguredSim(cfg, 500);
  const n = samples.length;
  let wins = 0;
  let scoreSum = 0;
  let liftSum = 0;

  for (let i = 0; i < n; i++) {
    const s = samples[i];
    const r = runTrialOnSim(S, cfg, cand, {
      useNoise: true,
      hardReset: false,
      seed: s.seed,
      jx: s.jx,
      jw: s.jw,
      jz: s.jz
    });
    if (r.win) wins++;
    scoreSum += r.score;
    liftSum += r.maxLift;
    if (minWinsToMatch > 0 && wins + (n - 1 - i) < minWinsToMatch) {
      return {
        pruned: true,
        wins,
        trials: i + 1,
        avgScore: scoreSum / (i + 1),
        avgLift: liftSum / (i + 1)
      };
    }
  }

  return {
    pruned: false,
    wins,
    trials: n,
    avgScore: scoreSum / n,
    avgLift: liftSum / n
  };
}

export function isBetterMc(a, b) {
  if (!b) return true;
  if (a.pruned) return false;
  if (b.pruned) return true;
  if (a.wins !== b.wins) return a.wins > b.wins;
  if (Math.abs(a.avgLift - b.avgLift) > 0.05) return a.avgLift > b.avgLift;
  return a.avgScore > b.avgScore;
}

// 2段ロバスト座標最適化（各軸で正負両方向を無損失枝刈り付きで比較）
export function polishBasinRobust(cfg, basin, bounds, searchSamples, simReuse = null, initialEval = null) {
  const S = simReuse || createConfiguredSim(cfg, 600);
  let cur = clampCand(basin, bounds);
  let curEval = initialEval && !initialEval.pruned && initialEval.trials === searchSamples.length
    ? initialEval
    : evaluateCandMc(cfg, cur, searchSamples, { minWinsToMatch: 0, simReuse: S });

  const steps = [[0.62, 0.062, 0.68], [0.25, 0.026, 0.28]];
  for (const [dx, dw, dz] of steps) {
    if (curEval.wins >= searchSamples.length && curEval.avgLift >= 5.9) break;
    const axes = [
      [[dx, 0, 0], [-dx, 0, 0]],
      [[0, dw, 0], [0, -dw, 0]],
      [[0, 0, dz], [0, 0, -dz]]
    ];
    for (const pair of axes) {
      let best = cur;
      let bestEval = curEval;
      for (const [ox, ow, oz] of pair) {
        const nxt = clampCand({
          targetX: cur.targetX + ox,
          waitDur: cur.waitDur + ow,
          targetZ: cur.targetZ + oz
        }, bounds);
        if (nxt.targetX === cur.targetX && nxt.waitDur === cur.waitDur && nxt.targetZ === cur.targetZ) continue;
        const ev = evaluateCandMc(cfg, nxt, searchSamples, { minWinsToMatch: bestEval.wins, simReuse: S });
        if (isBetterMc(ev, bestEval)) {
          best = nxt;
          bestEval = ev;
        }
      }
      cur = best;
      curEval = bestEval;
    }
  }

  return { ...cur, ...curEval };
}

export function describeRoute(cand, period) {
  let zone;
  if (cand.targetZ >= 3.2) {
    zone = '手前止め・奥振り込み';
  } else if (cand.targetZ <= -2.0) {
    zone = '奥止め・手前振り戻し';
  } else if (cand.targetX >= 1.2) {
    zone = cand.waitDur <= 0.03 ? '右止め・即②' : '右止め・位相待ち';
  } else if (cand.targetX <= -1.2) {
    zone = cand.waitDur <= 0.03 ? '左止め・即②' : '左止め・位相待ち';
  } else {
    zone = '中央止め・振り合わせ';
  }

  let phaseLabel;
  if (cand.waitDur <= 0.02) {
    phaseLabel = '即②';
  } else {
    const T = Math.max(0.5, period || 1.03);
    const cycles = Math.floor(cand.waitDur / T);
    const frac = (cand.waitDur % T) / T;
    if (cycles >= 1) {
      phaseLabel = `揺れ調整待ち(${cand.waitDur.toFixed(2)}s)`;
    } else if (frac < 0.22) {
      phaseLabel = `ちょい待ち(${cand.waitDur.toFixed(2)}s)`;
    } else if (frac < 0.45) {
      phaseLabel = `左振り戻し待ち(${cand.waitDur.toFixed(2)}s)`;
    } else if (frac < 0.65) {
      phaseLabel = `半周期待ち(${cand.waitDur.toFixed(2)}s)`;
    } else {
      phaseLabel = `1往復手前待ち(${cand.waitDur.toFixed(2)}s)`;
    }
  }
  return { zone, phaseLabel };
}

export function buildPlanResult(cfg, cand, wins, trials, period, simReuse = null) {
  if (!cand || wins <= 0) {
    const ci = computeWilsonCI(0, trials);
    return {
      found: false,
      winRate: 0,
      wins: 0,
      trials,
      ciLow: ci.low,
      ciHigh: ci.high,
      zone: '獲得ルートなし',
      phaseLabel: '—',
      targetX: 0,
      waitDur: 0,
      targetZ: 0,
      tMoveX: 0,
      tMoveZ: 0,
      fallbackUsed: true
    };
  }

  const S = simReuse || createConfiguredSim(cfg, 900);
  const timing = runTrialOnSim(S, cfg, cand, {
    useNoise: false,
    hardReset: true,
    seed: 900,
    trackMoveTimes: true
  });
  const ci = computeWilsonCI(wins, trials);
  const { zone, phaseLabel } = describeRoute(cand, period);

  return {
    found: true,
    winRate: Math.round((wins / trials) * 100),
    wins,
    trials,
    ciLow: ci.low,
    ciHigh: ci.high,
    zone,
    phaseLabel,
    targetX: cand.targetX,
    waitDur: cand.waitDur,
    targetZ: cand.targetZ,
    tMoveX: timing.tMoveX,
    tMoveZ: timing.tMoveZ,
    fallbackUsed: true
  };
}

export function buildThreeStageSamples(key, mcTrials, humanMargin = true) {
  const searchSeed = hashString32(key, SEARCH_SALT);
  const selectSeed = hashString32(key, SELECT_SALT);
  const holdoutSeed = hashString32(key, HOLDOUT_SALT);
  const searchN = Math.min(SEARCH_MC_TRIALS, mcTrials);
  const selectN = Math.min(SELECT_MC_TRIALS, Math.max(8, mcTrials));
  return {
    searchSamples: buildStratifiedMcSamples(searchN, searchSeed, humanMargin),
    selectSamples: buildStratifiedMcSamples(selectN, selectSeed, humanMargin),
    holdoutSamples: buildStratifiedMcSamples(mcTrials, holdoutSeed, humanMargin)
  };
}

export function createSolverJob(S, options = {}) {
  const key = getPlanConfigKey(S);
  const cfg = snapshotConfig(S);
  const mcTrials = Math.max(4, Math.floor(options.mcTrials ?? DEFAULT_MC_TRIALS));
  const humanMargin = options.humanMargin !== false;
  const { searchSamples, selectSamples, holdoutSamples } =
    buildThreeStageSamples(key, mcTrials, humanMargin);

  const sharedSim = createConfiguredSim(cfg, 1);

  let stage = 'probe';
  let probe = null;
  let gridIdx = 0;
  let prevMoveXSnap = null;
  const gridScored = [];

  let basins = [];
  let climbIdx = 0;
  let climbed = [];

  let screenIdx = 0;
  let screened = [];
  let topBasins = [];

  let polishIdx = 0;
  let polished = [];

  let selectIdx = 0;
  let selected = [];

  let finalCand = null;
  let backupCand = null;
  let holdoutIdx = 0;
  let holdoutWins = 0;
  let tryingBackup = false;

  let completedSteps = 0;
  let finalResult = null;

  const estTotal = () => {
    const gridN = probe ? probe.xs.length : 11;
    return 1 + gridN + 12 + 12 + 4 + 4 + mcTrials;
  };

  function finish(res) {
    finalResult = res;
    stage = 'done';
    if (typeof options.onComplete === 'function') options.onComplete(key, res);
    return {
      done: true,
      progress: Math.max(1, completedSteps),
      total: Math.max(1, completedSteps),
      stageLabel: '完了',
      result: res
    };
  }

  return {
    key,
    step() {
      if (stage === 'done') {
        return { done: true, progress: 1, total: 1, stageLabel: '完了', result: finalResult };
      }

      if (stage === 'probe') {
        probe = probePhysicsAndGrid(cfg);
        completedSteps++;
        if (probe.impossible) {
          return finish(buildPlanResult(cfg, null, 0, mcTrials, probe.period, sharedSim));
        }
        stage = 'grid';
        return {
          done: false,
          progress: completedSteps,
          total: estTotal(),
          stageLabel: '物理特性プローブ完了・全空間を走査中',
          result: null
        };
      }

      if (stage === 'grid') {
        const x = probe.xs[gridIdx];
        const { results, nextMoveXSnap } = evaluateGridSlice(
          cfg, gridIdx, x, probe.ws, probe.zsDesc, sharedSim, prevMoveXSnap
        );
        prevMoveXSnap = nextMoveXSnap;
        for (const r of results) gridScored.push(r);
        gridIdx++;
        completedSteps++;

        if (gridIdx >= probe.xs.length) {
          basins = selectPlateauBasins(
            gridScored, probe.xs.length, probe.ws.length, probe.zsDesc.length, 12
          );
          stage = 'climb';
          climbIdx = 0;
        }
        return {
          done: false,
          progress: completedSteps,
          total: estTotal(),
          stageLabel: `全空間グリッド走査中 (${gridIdx}/${probe.xs.length})`,
          result: null
        };
      }

      if (stage === 'climb') {
        const anyGridWin = basins.some((b) => b.win);
        const c = hillClimbDeterministic(cfg, basins[climbIdx], probe.bounds, !anyGridWin && climbIdx < 3, sharedSim);
        climbed.push(c);
        climbIdx++;
        completedSteps++;

        if (climbIdx >= basins.length) {
          climbed.sort((a, b) => (b.plateauScore - a.plateauScore) || (b.score - a.score));
          const uniq = [];
          for (const item of climbed) {
            const dup = uniq.some((u) =>
              Math.abs(u.targetX - item.targetX) < 0.70 &&
              Math.abs(u.targetZ - item.targetZ) < 0.80 &&
              Math.abs(u.waitDur - item.waitDur) < 0.09
            );
            if (!dup) uniq.push(item);
          }
          climbed = uniq;
          stage = 'screen_mc';
          screenIdx = 0;
        }
        return {
          done: false,
          progress: completedSteps,
          total: estTotal(),
          stageLabel: `有力盆地を抽出中 (${climbIdx}/${basins.length})`,
          result: null
        };
      }

      if (stage === 'screen_mc') {
        const cand = climbed[screenIdx];
        let cutoffWins = 0;
        if (screened.length >= 4) {
          const sortedW = screened.map((e) => e.wins).sort((a, b) => b - a);
          cutoffWins = Math.max(0, sortedW[3] - 1);
        }
        const ev = evaluateCandMc(cfg, cand, searchSamples, { minWinsToMatch: cutoffWins, simReuse: sharedSim });
        if (!ev.pruned) {
          screened.push({ ...cand, ...ev, _initEval: ev });
        }
        screenIdx++;
        completedSteps++;

        if (screenIdx >= climbed.length) {
          screened.sort((a, b) => (isBetterMc(a, b) ? -1 : 1));
          topBasins = [];
          for (const item of screened) {
            if (topBasins.length >= 4) break;
            const dup = topBasins.some((u) =>
              Math.abs(u.targetX - item.targetX) < 0.85 &&
              Math.abs(u.targetZ - item.targetZ) < 0.95 &&
              Math.abs(u.waitDur - item.waitDur) < 0.09
            );
            if (!dup) topBasins.push(item);
          }
          if (topBasins.length === 0) {
            return finish(buildPlanResult(cfg, null, 0, mcTrials, probe.period, sharedSim));
          }
          stage = 'polish';
          polishIdx = 0;
        }
        return {
          done: false,
          progress: completedSteps,
          total: estTotal(),
          stageLabel: `実戦ノイズ込みで盆地を選別中 (${screenIdx}/${climbed.length})`,
          result: null
        };
      }

      if (stage === 'polish') {
        const b = topBasins[polishIdx];
        const p = polishBasinRobust(cfg, b, probe.bounds, searchSamples, sharedSim, b._initEval);
        polished.push(p);
        polishIdx++;
        completedSteps++;

        if (polishIdx >= topBasins.length) {
          polished.sort((a, b2) => (isBetterMc(a, b2) ? -1 : 1));
          const uniqP = [];
          for (const item of polished) {
            const dup = uniqP.some((u) =>
              Math.abs(u.targetX - item.targetX) < 0.25 &&
              Math.abs(u.targetZ - item.targetZ) < 0.25 &&
              Math.abs(u.waitDur - item.waitDur) < 0.03
            );
            if (!dup) uniqP.push(item);
          }
          polished = uniqP;
          if (polished.length <= 1) {
            finalCand = polished[0] || null;
            backupCand = null;
            if (!finalCand || finalCand.wins <= 0) {
              return finish(buildPlanResult(cfg, null, 0, mcTrials, probe.period, sharedSim));
            }
            stage = 'holdout';
            holdoutIdx = 0;
            holdoutWins = 0;
            tryingBackup = false;
          } else {
            stage = 'select';
            selectIdx = 0;
            selected = [];
          }
        }
        return {
          done: false,
          progress: completedSteps,
          total: estTotal(),
          stageLabel: `上位盆地をロバスト最適化中 (${polishIdx}/${topBasins.length})`,
          result: null
        };
      }

      // Stage 2d: 探索に完全未使用の selectSamples(14試行) で最終勝者を無損失選別
      if (stage === 'select') {
        const cand = polished[selectIdx];
        const leaderWins = selected.length > 0 ? Math.max(...selected.map((s) => s.wins)) : 0;
        const ev = evaluateCandMc(cfg, cand, selectSamples, {
          minWinsToMatch: leaderWins,
          simReuse: sharedSim
        });
        selected.push({ ...cand, ...ev, _selectPruned: ev.pruned });
        selectIdx++;
        completedSteps++;

        if (selectIdx >= polished.length) {
          selected.sort((a, b) => (isBetterMc(a, b) ? -1 : 1));
          finalCand = selected[0];
          backupCand = selected[1] || null;
          if (!finalCand || (finalCand.wins <= 0 && (!backupCand || backupCand.wins <= 0))) {
            return finish(buildPlanResult(cfg, null, 0, mcTrials, probe.period, sharedSim));
          }
          stage = 'holdout';
          holdoutIdx = 0;
          holdoutWins = 0;
          tryingBackup = false;
        }
        return {
          done: false,
          progress: completedSteps,
          total: estTotal(),
          stageLabel: `最終候補を独立比較中 (${selectIdx}/${polished.length})`,
          result: null
        };
      }

      // Stage 3: 完全独立ホールドアウト検証
      const activeCand = tryingBackup ? backupCand : finalCand;
      const sample = holdoutSamples[holdoutIdx];
      const r = runTrialOnSim(sharedSim, cfg, activeCand, {
        useNoise: true,
        hardReset: false,
        seed: sample.seed,
        jx: sample.jx,
        jw: sample.jw,
        jz: sample.jz
      });
      if (r.win) holdoutWins++;
      holdoutIdx++;
      completedSteps++;

      if (holdoutIdx >= mcTrials) {
        if (holdoutWins === 0 && !tryingBackup && backupCand && backupCand.wins > 0) {
          tryingBackup = true;
          holdoutIdx = 0;
          holdoutWins = 0;
          return {
            done: false,
            progress: completedSteps,
            total: completedSteps + mcTrials,
            stageLabel: '次点候補を独立検証中',
            result: null
          };
        }
        return finish(buildPlanResult(cfg, activeCand, holdoutWins, mcTrials, probe.period, sharedSim));
      }

      return {
        done: false,
        progress: completedSteps,
        total: Math.max(estTotal(), completedSteps + (mcTrials - holdoutIdx)),
        stageLabel: `独立検証(480Hz)で再現率を確定中 (${holdoutIdx}/${mcTrials})`,
        result: null
      };
    }
  };
}