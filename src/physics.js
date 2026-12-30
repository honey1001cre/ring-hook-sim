// 6-DOF XPBD剛体物理コア v4.6.1（DOM / Three.js 完全非依存・Web Worker対応設計）

import {
  G,
  R,
  rRing,
  rHook,
  L_CHAIN,
  N_RING_FLOOR,
  N_RING_SEG,
  FIXED_DT,
  MAX_STEPS_PER_FRAME,
  SOLVER_ITERS,
  INV_M_RING,
  INV_M_PLATE,
  INV_IX,
  INV_IY,
  INV_IZ,
  PLATE_W,
  PLATE_H,
  PLATE_D,
  VX_HEAD,
  VZ_HEAD,
  VY_UP,
  BOUND_X_MIN,
  BOUND_X_MAX,
  BOUND_Z_MIN,
  BOUND_Z_MAX,
  WIN_LIFT_CM,
  MAX_PLATE_LIFT,
  CONTACT_POOL_CAP,
  HOOK_CONTACT_CAP,
  FLOOR_CONTACT_CAP,
  HOOK_TOP_Y,
  MAX_POS_ROT_STEP,
  MAX_RING_VEL,
  MAX_RING_OMEGA,
  MAX_FRIC_CONTACTS,
  clamp,
  safeSqrt,
  randn,
  computeHookPts,
  qRot,
  qRotConj,
  segSegClosest,
  floorCos,
  floorSin,
  segCos,
  segSin
} from './constants.js';

const SIGMA_VIB = 4.5;          // cm / s^(3/2) 相当（sqrt(h)スケール）
const SIGMA_TWIST = 0.50;       // rad / s^(3/2) 相当（sqrt(h)スケール）
const LIN_DAMP_RATE = 0.09;     // 1/s（鉄リングの自然な空気抵抗）
const ANG_DAMP_RATE = 0.22;     // 1/s（振り子傾きを阻害しない回転減衰）
const CONTACT_DAMP_RATE = 3.8;  // 1/s（FPS独立の接触時エネルギー減衰）

// 鎖のねじり復元・回転カップリング（実機の柔らかいボールチェーン/スイベル相当）
const YAW_SPRING_K = 1.4;       // rad/s^2 per rad
const YAW_DAMP_C = 0.55;        // 1/s
const YAW_MOVE_TORQUE = 0.032;  // ヘッド加減速からのねじれ誘起
const YAW_SWING_COUPLE = 0.045; // 斜め揺れ時の異方性回転カップリング

const ACCUM_EPS = 1e-12;

export function createSimState(options = {}) {
  const rng = typeof options.rng === 'function' ? options.rng : Math.random;
  const mouthScale = options.mouthScale ?? 1.0;

  const S = {
    // 乱数源（テスト・Monte Carlo用に差し替え可能）
    rng,

    // 台・距離設定（実機標準デフォルト v4.6）
    homeX: -22.0,
    homeZ: 20.0,
    homeY: 48.0,        // リング下端中心=18cm、フック外径との実隙間約14.7cm
    targetAngleDeg: 6,  // リング上部が面から約1.5cm少し浮く深さ（6°≒1.5cm / 10°≒2.2cm / 15°≒3.0cm）
    pauseSec: 1.0,      // 下降しきった後の下端停止時間 (s)
    vDown: 8.5,
    tDelay: 0.15,
    plateFriction: 0.22,
    hookFriction: 0.20,
    mouthScale,
    hookPts: computeHookPts(mouthScale),

    // 外乱ノイズ
    nResid: 0.20,
    nJitter: 0.03,
    nVib: 0.15,
    nTwist: 0.20,

    // クレーン状態
    phase: 'IDLE', // IDLE, MOVE_X, WAIT_Z, MOVE_Z, LAG, DOWN, PAUSE, UP, RESULT
    timer: 0,
    holdX: false,
    holdZ: false,
    hx: -22.0,
    hy: 48.0,
    hz: 20.0,
    hvx: 0,
    hvz: 0,
    stopTauX: 0.08,
    effectiveDelay: 0.15,
    lastJitter: 0,

    // リング6-DOF剛体
    px: -22.0,
    py: 48.0 - L_CHAIN - R,
    pz: 20.0,
    qx: 0,
    qy: 0,
    qz: 0,
    qw: 1,
    vx: 0,
    vy: 0,
    vz: 0,
    wx: 0,
    wy: 0,
    wz: 0,
    ppx: -22.0,
    ppy: 48.0 - L_CHAIN - R,
    ppz: 20.0,
    pqx: 0,
    pqy: 0,
    pqz: 0,
    pqw: 1,
    chainTension: 1.0,

    // プレート垂直リフト
    plateLift: 0,
    platePrevLift: 0,
    plateVel: 0,
    maxLift: 0,

    // 結果・統計
    contacts: 0,
    everHookHit: false,
    win: false,
    resultText: '',
    demo: null,

    // 固定刻みアキュムレータ
    accum: 0,

    // 作業バッファ（GC回避のため状態内に保持）
    _tA: [0, 0, 0],
    _tB: [0, 0, 0],
    _tC: [0, 0, 0],
    _closest: [0, 0, 0, 0, 0, 0],
    _segWorldX: new Float64Array(N_RING_SEG),
    _segWorldY: new Float64Array(N_RING_SEG),
    _segWorldZ: new Float64Array(N_RING_SEG),

    // 速度レベル摩擦用の接触累積バッファ（同一接触点のλNを4反復で合算）
    _fcKey: new Int32Array(MAX_FRIC_CONTACTS),
    _fcRx: new Float64Array(MAX_FRIC_CONTACTS),
    _fcRy: new Float64Array(MAX_FRIC_CONTACTS),
    _fcRz: new Float64Array(MAX_FRIC_CONTACTS),
    _fcNx: new Float64Array(MAX_FRIC_CONTACTS),
    _fcNy: new Float64Array(MAX_FRIC_CONTACTS),
    _fcNz: new Float64Array(MAX_FRIC_CONTACTS),
    _fcLam: new Float64Array(MAX_FRIC_CONTACTS),
    _fcMu: new Float64Array(MAX_FRIC_CONTACTS),
    _fcCanPlate: new Uint8Array(MAX_FRIC_CONTACTS),
    _fcCount: 0,

    // 接触点プール（フック優先枠＋床枠）
    contactPoolX: new Float64Array(CONTACT_POOL_CAP),
    contactPoolY: new Float64Array(CONTACT_POOL_CAP),
    contactPoolZ: new Float64Array(CONTACT_POOL_CAP),
    contactPoolIsHook: new Uint8Array(CONTACT_POOL_CAP),
    contactPoolCount: 0,
    _floorPoolCount: 0,
    _hookPoolCount: 0
  };

  return S;
}

export function setMouthScale(S, mouthScale) {
  S.mouthScale = clamp(mouthScale, 0.8, 1.5);
  computeHookPts(S.mouthScale, S.hookPts);
}

export function getHeadLowY(S) {
  // 目標傾き角 α (0°〜80°) からリング上端高さ h = 2R * sin(α) -> headLowY = L_CHAIN + h + rRing
  const rad = clamp(S.targetAngleDeg, 0, 80) * Math.PI / 180;
  const hPin = 2.0 * R * Math.sin(rad) + rRing;
  return L_CHAIN + hPin;
}

export function getEstimatedTopFloatCm(targetAngleDeg) {
  // 3D接地時の鎖のわずかな傾き分(+0.45cm)を含めた上部浮き幅目安
  const rad = clamp(targetAngleDeg, 0, 80) * Math.PI / 180;
  return 2.0 * R * Math.sin(rad) + 0.45;
}

export function getRingHookClearance(S) {
  // リング下端外径とフック上端外径の実隙間 (cm)
  return (S.py - R - rRing) - (HOOK_TOP_Y + rHook + S.plateLift);
}

function normalizeQuat(S) {
  const l = safeSqrt(S.qx * S.qx + S.qy * S.qy + S.qz * S.qz + S.qw * S.qw);
  if (l > 1e-8) {
    const inv = 1 / l;
    S.qx *= inv;
    S.qy *= inv;
    S.qz *= inv;
    S.qw *= inv;
  } else {
    S.qx = 0;
    S.qy = 0;
    S.qz = 0;
    S.qw = 1;
  }
}

function updateRingSegWorld(S) {
  for (let i = 0; i < N_RING_SEG; i++) {
    qRot(segCos[i], segSin[i], 0, S.qx, S.qy, S.qz, S.qw, S._tA);
    S._segWorldX[i] = S.px + S._tA[0];
    S._segWorldY[i] = S.py + S._tA[1];
    S._segWorldZ[i] = S.pz + S._tA[2];
  }
}

function recordFricContact(S, key, rx, ry, rz, nx, ny, nz, lam, mu, canPlate) {
  if (lam <= 0 || mu <= 0 || !Number.isFinite(lam)) return;
  const count = S._fcCount;
  for (let k = 0; k < count; k++) {
    if (S._fcKey[k] === key) {
      S._fcLam[k] += lam;
      S._fcRx[k] = rx;
      S._fcRy[k] = ry;
      S._fcRz[k] = rz;
      S._fcNx[k] = nx;
      S._fcNy[k] = ny;
      S._fcNz[k] = nz;
      S._fcMu[k] = mu;
      S._fcCanPlate[k] = canPlate;
      return;
    }
  }
  if (count < MAX_FRIC_CONTACTS) {
    S._fcKey[count] = key;
    S._fcRx[count] = rx;
    S._fcRy[count] = ry;
    S._fcRz[count] = rz;
    S._fcNx[count] = nx;
    S._fcNy[count] = ny;
    S._fcNz[count] = nz;
    S._fcLam[count] = lam;
    S._fcMu[count] = mu;
    S._fcCanPlate[count] = canPlate;
    S._fcCount = count + 1;
  }
}

function computeGenInvMass(S, rx, ry, rz, nx, ny, nz) {
  const tqx = ry * nz - rz * ny;
  const tqy = rz * nx - rx * nz;
  const tqz = rx * ny - ry * nx;
  qRotConj(tqx, tqy, tqz, S.qx, S.qy, S.qz, S.qw, S._tB);
  const rot = S._tB[0] * S._tB[0] * INV_IX
    + S._tB[1] * S._tB[1] * INV_IY
    + S._tB[2] * S._tB[2] * INV_IZ;
  return INV_M_RING + (rot > 0 && Number.isFinite(rot) ? rot : 0);
}

function applyPosImpulse(S, rx, ry, rz, nx, ny, nz, lambda) {
  if (!Number.isFinite(lambda) || Math.abs(lambda) < 1e-10) return false;
  S.px += nx * lambda * INV_M_RING;
  S.py += ny * lambda * INV_M_RING;
  S.pz += nz * lambda * INV_M_RING;

  const tqx = (ry * nz - rz * ny) * lambda;
  const tqy = (rz * nx - rx * nz) * lambda;
  const tqz = (rx * ny - ry * nx) * lambda;
  qRotConj(tqx, tqy, tqz, S.qx, S.qy, S.qz, S.qw, S._tB);
  qRot(S._tB[0] * INV_IX, S._tB[1] * INV_IY, S._tB[2] * INV_IZ, S.qx, S.qy, S.qz, S.qw, S._tC);

  let dkx = S._tC[0];
  let dky = S._tC[1];
  let dkz = S._tC[2];
  const mag = safeSqrt(dkx * dkx + dky * dky + dkz * dkz);
  if (mag > MAX_POS_ROT_STEP) {
    const s = MAX_POS_ROT_STEP / mag;
    dkx *= s;
    dky *= s;
    dkz *= s;
  }
  const hx = dkx * 0.5;
  const hy = dky * 0.5;
  const hz = dkz * 0.5;
  const qx = S.qx, qy = S.qy, qz = S.qz, qw = S.qw;
  S.qx = qx + (hx * qw + hy * qz - hz * qy);
  S.qy = qy + (hy * qw + hz * qx - hx * qz);
  S.qz = qz + (hz * qw + hx * qy - hy * qx);
  S.qw = qw + (-hx * qx - hy * qy - hz * qz);
  normalizeQuat(S);
  return true;
}

// XPBD 速度レベル摩擦パス（累積法線インパルス λN / h を上限とした厳密クーロン摩擦）
function applyVelFriction(S, rx, ry, rz, nx, ny, nz, mu, lamN, h, canPlate) {
  if (lamN <= 0 || mu <= 0 || h <= 0) return;

  const vRotX = S.wy * rz - S.wz * ry;
  const vRotY = S.wz * rx - S.wx * rz;
  const vRotZ = S.wx * ry - S.wy * rx;
  const plateVelY = canPlate ? S.plateVel : 0;

  const vpx = S.vx + vRotX;
  const vpy = S.vy + vRotY - plateVelY;
  const vpz = S.vz + vRotZ;

  const vn = vpx * nx + vpy * ny + vpz * nz;
  const vtx = vpx - vn * nx;
  const vty = vpy - vn * ny;
  const vtz = vpz - vn * nz;
  const vt = safeSqrt(vtx * vtx + vty * vty + vtz * vtz);
  if (vt < 1e-4) return;

  const invVt = 1 / vt;
  const tx = vtx * invVt;
  const ty = vty * invVt;
  const tz = vtz * invVt;

  // プレート静止時（plateLift <= 0.001）は下向き(ty < 0)へ動けないため有効質量を無限大扱い
  const plateCanMoveTan = canPlate && (ty > 0 || S.plateLift > 0.001);
  const wRingTan = computeGenInvMass(S, rx, ry, rz, tx, ty, tz);
  const wPlateTan = plateCanMoveTan ? INV_M_PLATE * (ty * ty) : 0;
  const wTan = wRingTan + wPlateTan;
  if (wTan < 1e-9) return;

  const jMax = mu * (lamN / h);
  const jT = Math.min(vt / wTan, jMax);

  S.vx -= tx * jT * INV_M_RING;
  S.vy -= ty * jT * INV_M_RING;
  S.vz -= tz * jT * INV_M_RING;

  const tqx = -(ry * tz - rz * ty) * jT;
  const tqy = -(rz * tx - rx * tz) * jT;
  const tqz = -(rx * ty - ry * tx) * jT;
  qRotConj(tqx, tqy, tqz, S.qx, S.qy, S.qz, S.qw, S._tB);
  qRot(S._tB[0] * INV_IX, S._tB[1] * INV_IY, S._tB[2] * INV_IZ, S.qx, S.qy, S.qz, S.qw, S._tC);
  S.wx += S._tC[0];
  S.wy += S._tC[1];
  S.wz += S._tC[2];

  if (plateCanMoveTan && ty !== 0) {
    S.plateVel += ty * jT * INV_M_PLATE;
  }
}

export function startMoveX(S) {
  if (S.phase === 'IDLE') {
    S.holdX = true;
    S.phase = 'MOVE_X';
  }
}

export function stopMoveX(S) {
  if (S.phase === 'MOVE_X') {
    S.holdX = false;
    S.phase = 'WAIT_Z';
    S.timer = 0;
    const jx = S.nJitter > 0 ? clamp(randn(S.rng) * S.nJitter * 0.5, -0.035, 0.045) : 0;
    S.stopTauX = clamp(0.08 + jx, 0.04, 0.14);
  }
}

export function startMoveZ(S) {
  if (S.phase === 'WAIT_Z') {
    S.holdZ = true;
    S.phase = 'MOVE_Z';
  }
}

export function stopMoveZ(S) {
  if (S.phase === 'MOVE_Z') {
    S.holdZ = false;
    S.phase = 'LAG';
    S.timer = 0;
    const jz = S.nJitter > 0 ? clamp(randn(S.rng) * S.nJitter, -0.20, 0.20) : 0;
    S.lastJitter = jz;
    S.effectiveDelay = Math.max(0, S.tDelay + jz);
  }
}

export function resetPhysics(S, hard = false) {
  const oldVx = S.vx;
  const oldVz = S.vz;
  S.demo = null;
  S.phase = 'IDLE';
  S.timer = 0;
  S.holdX = false;
  S.holdZ = false;
  S.hx = S.homeX;
  S.hy = S.homeY;
  S.hz = S.homeZ;
  S.hvx = 0;
  S.hvz = 0;
  S.stopTauX = 0.08;
  S.effectiveDelay = S.tDelay;
  S.lastJitter = 0;

  S.px = S.homeX;
  S.py = S.homeY - L_CHAIN - R;
  S.pz = S.homeZ;
  S.qx = 0;
  S.qy = 0;
  S.qz = 0;
  S.qw = 1;
  S.vx = 0;
  S.vy = 0;
  S.vz = 0;
  S.wx = 0;
  S.wy = 0;
  S.wz = 0;
  S.ppx = S.px;
  S.ppy = S.py;
  S.ppz = S.pz;
  S.pqx = 0;
  S.pqy = 0;
  S.pqz = 0;
  S.pqw = 1;
  S.chainTension = 1.0;

  if (!hard) {
    if (S.nResid > 0) {
      S.vx = clamp(oldVx * 0.16 + randn(S.rng) * 4.5 * S.nResid, -14, 14);
      S.vz = clamp(oldVz * 0.16 + randn(S.rng) * 3.5 * S.nResid, -12, 12);
    }
    if (S.nTwist > 0) {
      S.wy = clamp(randn(S.rng) * 0.7 * S.nTwist, -2.0, 2.0);
    }
  }

  S.plateLift = 0;
  S.platePrevLift = 0;
  S.plateVel = 0;
  S.maxLift = 0;
  S.contacts = 0;
  S.everHookHit = false;
  S.win = false;
  S.resultText = '';
  S.accum = 0;
  S._fcCount = 0;
  S.contactPoolCount = 0;
  S._floorPoolCount = 0;
  S._hookPoolCount = 0;
}

export function stepDemo(S, dt) {
  if (!S.demo) return;
  const d = S.demo;
  const targetX = d.type === 'good' ? 3.2 : 0.0;
  const waitDur = d.type === 'good' ? 0.90 : 0.20;
  if (d.step === 'X') {
    if (S.phase === 'IDLE') startMoveX(S);
    if (S.hx >= targetX) {
      stopMoveX(S);
      d.step = 'WAIT';
      d.timer = 0;
    }
  } else if (d.step === 'WAIT') {
    d.timer += dt;
    if (d.timer >= waitDur) {
      startMoveZ(S);
      d.step = 'Z';
    }
  } else if (d.step === 'Z') {
    if (S.hz <= 0.0) {
      stopMoveZ(S);
      d.step = 'RUN';
    }
  } else if (d.step === 'RUN') {
    if (S.phase === 'RESULT') S.demo = null;
  }
}

export function stepSub(S, h = FIXED_DT) {
  // サブステップごとに接触プールと摩擦接触バッファを初期化
  S.contactPoolCount = 0;
  S._floorPoolCount = 0;
  S._hookPoolCount = 0;
  S._fcCount = 0;

  // クレーン状態機械（稼働端クランプ時は速度と擬似加速度を0に落とす）
  const prevHvx = S.hvx;
  const prevHvz = S.hvz;
  const targetHvx = (S.phase === 'MOVE_X' && S.holdX) ? VX_HEAD : 0;
  const targetHvz = (S.phase === 'MOVE_Z' && S.holdZ) ? -VZ_HEAD : 0;
  const tauX = (S.phase === 'WAIT_Z') ? S.stopTauX : 0.08;
  const kAccX = clamp(h / tauX, 0, 1);
  const kAccZ = clamp(h / 0.08, 0, 1);
  S.hvx += (targetHvx - S.hvx) * kAccX;
  S.hvz += (targetHvz - S.hvz) * kAccZ;

  let accX = (S.hvx - prevHvx) / h;
  let accZ = (S.hvz - prevHvz) / h;

  const rawNextHx = S.hx + S.hvx * h;
  const rawNextHz = S.hz + S.hvz * h;
  S.hx = clamp(rawNextHx, BOUND_X_MIN, BOUND_X_MAX);
  S.hz = clamp(rawNextHz, BOUND_Z_MIN, BOUND_Z_MAX);
  if ((rawNextHx <= BOUND_X_MIN && S.hvx < 0) || (rawNextHx >= BOUND_X_MAX && S.hvx > 0)) {
    S.hvx = 0;
    accX = 0;
  }
  if ((rawNextHz <= BOUND_Z_MIN && S.hvz < 0) || (rawNextHz >= BOUND_Z_MAX && S.hvz > 0)) {
    S.hvz = 0;
    accZ = 0;
  }

  const lowY = getHeadLowY(S);
  const pauseDuration = clamp(S.pauseSec, 0.1, 5.0);
  if (S.phase === 'LAG') {
    S.timer += h;
    if (S.timer >= S.effectiveDelay) {
      S.phase = 'DOWN';
      S.timer = 0;
    }
  } else if (S.phase === 'DOWN') {
    S.hy -= S.vDown * h;
    if (S.hy <= lowY) {
      S.hy = lowY;
      S.phase = 'PAUSE';
      S.timer = 0;
    }
  } else if (S.phase === 'PAUSE') {
    S.timer += h;
    if (S.timer >= pauseDuration) {
      S.phase = 'UP';
      S.timer = 0;
    }
  } else if (S.phase === 'UP') {
    S.hy += VY_UP * h;
    if (S.plateLift >= WIN_LIFT_CM) S.win = true;
    if (S.hy >= S.homeY) {
      S.hy = S.homeY;
      S.phase = 'RESULT';
      S.timer = 0;
      if (S.win || S.maxLift >= WIN_LIFT_CM) {
        S.win = true;
        S.resultText = `獲得！GET（持上 +${S.maxLift.toFixed(1)}cm）`;
      } else if (S.maxLift >= 0.5) {
        S.resultText = `抜け（最大持上 +${S.maxLift.toFixed(1)}cm）`;
      } else if (S.everHookHit) {
        S.resultText = '弾かれ（フック接触）';
      } else {
        S.resultText = '空振り（非接触）';
      }
    }
  } else if (S.phase === 'RESULT') {
    S.timer += h;
  }

  // 前状態退避（非有限チェック用の安全な直前値）
  const safePpx = Number.isFinite(S.px) ? S.px : S.homeX;
  const safePpy = Number.isFinite(S.py) ? S.py : S.homeY - L_CHAIN - R;
  const safePpz = Number.isFinite(S.pz) ? S.pz : S.homeZ;
  const safePqx = Number.isFinite(S.qx) ? S.qx : 0;
  const safePqy = Number.isFinite(S.qy) ? S.qy : 0;
  const safePqz = Number.isFinite(S.qz) ? S.qz : 0;
  const safePqw = Number.isFinite(S.qw) ? S.qw : 1;
  const safePrevLift = Number.isFinite(S.plateLift) ? clamp(S.plateLift, 0, MAX_PLATE_LIFT) : 0;

  S.ppx = safePpx;
  S.ppy = safePpy;
  S.ppz = safePpz;
  S.pqx = safePqx;
  S.pqy = safePqy;
  S.pqz = safePqz;
  S.pqw = safePqw;
  S.platePrevLift = safePrevLift;

  // 予測ステップ（低空気抵抗の自然振り子＋sqrt(h)スケールの確率外乱）
  const sqrtH = Math.sqrt(h);
  const linDamp = Math.exp(-LIN_DAMP_RATE * h);
  const angDamp = Math.exp(-ANG_DAMP_RATE * h);
  const dvVibX = S.nVib > 0 ? randn(S.rng) * SIGMA_VIB * S.nVib * sqrtH : 0;
  const dvVibZ = S.nVib > 0 ? randn(S.rng) * SIGMA_VIB * S.nVib * sqrtH : 0;
  S.vx = (S.vx + dvVibX) * linDamp;
  S.vy = (S.vy - G * h) * linDamp;
  S.vz = (S.vz + dvVibZ) * linDamp;
  S.wx *= angDamp;
  S.wy *= angDamp;
  S.wz *= angDamp;

  // チェーン張力連動・特異点ガード付きの自然なねじり回転モデル
  qRot(0, R, 0, S.qx, S.qy, S.qz, S.qw, S._tA);
  const pinDist = safeSqrt(
    (S.hx - (S.px + S._tA[0])) ** 2
    + (S.hy - (S.py + S._tA[1])) ** 2
    + (S.hz - (S.pz + S._tA[2])) ** 2
  );
  const tensionFactor = clamp((pinDist - (L_CHAIN - 0.25)) / 0.25, 0, 1);
  S.chainTension = tensionFactor;

  qRot(1, 0, 0, S.qx, S.qy, S.qz, S.qw, S._tA);
  const horizLen = Math.hypot(S._tA[0], S._tA[2]);
  const horizFactor = clamp((horizLen - 0.15) / 0.35, 0, 1);
  const yawWeight = tensionFactor * horizFactor;
  if (yawWeight > 0) {
    const yaw = Math.atan2(-S._tA[2], S._tA[0]);
    const dwTwist = S.nTwist > 0 ? randn(S.rng) * SIGMA_TWIST * S.nTwist * sqrtH : 0;
    const moveTorque = -accX * YAW_MOVE_TORQUE + accZ * YAW_MOVE_TORQUE;
    const swingCouple = ((S.vx - S.hvx) * S._tA[2] + (S.vz - S.hvz) * S._tA[0]) * YAW_SWING_COUPLE;
    S.wy += (-YAW_SPRING_K * yaw - YAW_DAMP_C * S.wy + moveTorque + swingCouple) * yawWeight * h
      + dwTwist * yawWeight;
  }

  S.px += S.vx * h;
  S.py += S.vy * h;
  S.pz += S.vz * h;
  const hwx = S.wx * h * 0.5;
  const hwy = S.wy * h * 0.5;
  const hwz = S.wz * h * 0.5;
  const qx = S.qx, qy = S.qy, qz = S.qz, qw = S.qw;
  S.qx = qx + (hwx * qw + hwy * qz - hwz * qy);
  S.qy = qy + (hwy * qw + hwz * qx - hwx * qz);
  S.qz = qz + (hwz * qw + hwx * qy - hwy * qx);
  S.qw = qw + (-hwx * qx - hwy * qy - hwz * qz);
  normalizeQuat(S);

  if (!Number.isFinite(S.plateVel)) S.plateVel = 0;
  S.plateVel -= G * h;
  S.plateLift = (Number.isFinite(S.plateLift) ? S.plateLift : safePrevLift) + S.plateVel * h;
  if (S.plateLift < 0) {
    S.plateLift = 0;
    S.plateVel = 0;
  }

  // XPBD 4反復（位置法線制約のみを解き、累積λNを摩擦パスへ渡す）
  let frameContacts = 0;
  const halfW = PLATE_W * 0.5;
  const halfD = PLATE_D * 0.5;
  const minSep = rRing + rHook;
  const minSepSq = minSep * minSep;
  const hookPts = S.hookPts;
  const closest = S._closest;

  for (let iter = 0; iter < SOLVER_ITERS; iter++) {
    // (a) 片側ボールチェーン拘束
    qRot(0, R, 0, S.qx, S.qy, S.qz, S.qw, S._tA);
    const ax = S.px + S._tA[0];
    const ay = S.py + S._tA[1];
    const az = S.pz + S._tA[2];
    const dx = S.hx - ax;
    const dy = S.hy - ay;
    const dz = S.hz - az;
    const dist = safeSqrt(dx * dx + dy * dy + dz * dz);
    if (dist > L_CHAIN && dist > 1e-6) {
      const invD = 1 / dist;
      const nx = dx * invD;
      const ny = dy * invD;
      const nz = dz * invD;
      const wSum = computeGenInvMass(S, S._tA[0], S._tA[1], S._tA[2], nx, ny, nz);
      if (wSum > 1e-9) {
        applyPosImpulse(S, S._tA[0], S._tA[1], S._tA[2], nx, ny, nz, (dist - L_CHAIN) / wSum);
      }
    }

    // (b) 32点リング vs プレート（厚み付きスラブ）＋ 全域筐体底面 y=0
    for (let i = 0; i < N_RING_FLOOR; i++) {
      qRot(floorCos[i], floorSin[i], 0, S.qx, S.qy, S.qz, S.qw, S._tA);
      let wx = S.px + S._tA[0];
      let wy = S.py + S._tA[1];
      let wz = S.pz + S._tA[2];
      const inPlate = Math.abs(wx) <= halfW && Math.abs(wz) <= halfD;
      const plateFloating = S.plateLift > 0.001;
      let hitThisPoint = false;

      if (inPlate) {
        if (!plateFloating) {
          // 静止プレート上面 (= y=0)
          const pen = S.plateLift - (wy - rRing);
          if (pen > 0) {
            const wRing = computeGenInvMass(S, S._tA[0], S._tA[1], S._tA[2], 0, 1, 0);
            if (wRing > 1e-9) {
              const lam = pen / wRing;
              applyPosImpulse(S, S._tA[0], S._tA[1], S._tA[2], 0, 1, 0, lam);
              recordFricContact(S, i, S._tA[0], S._tA[1], S._tA[2], 0, 1, 0, lam, S.plateFriction, 0);
              hitThisPoint = true;
            }
          }
        } else {
          // 浮上プレート：上面／下面スラブ判定（下面からのワープ射出を防止）
          const plateBot = S.plateLift - PLATE_H;
          const plateMid = S.plateLift - PLATE_H * 0.5;
          if (wy >= plateMid) {
            const penTop = S.plateLift - (wy - rRing);
            if (penTop > 0) {
              const wRing = computeGenInvMass(S, S._tA[0], S._tA[1], S._tA[2], 0, 1, 0);
              const wSum = wRing + INV_M_PLATE;
              if (wSum > 1e-9) {
                const lam = penTop / wSum;
                applyPosImpulse(S, S._tA[0], S._tA[1], S._tA[2], 0, 1, 0, lam);
                S.plateLift = Math.max(0, S.plateLift - lam * INV_M_PLATE);
                recordFricContact(S, i, S._tA[0], S._tA[1], S._tA[2], 0, 1, 0, lam, S.plateFriction, 1);
                hitThisPoint = true;
              }
            }
          } else {
            const penBot = (wy + rRing) - plateBot;
            if (penBot > 0) {
              const wRing = computeGenInvMass(S, S._tA[0], S._tA[1], S._tA[2], 0, -1, 0);
              const wSum = wRing + INV_M_PLATE;
              if (wSum > 1e-9) {
                const lam = penBot / wSum;
                applyPosImpulse(S, S._tA[0], S._tA[1], S._tA[2], 0, -1, 0, lam);
                S.plateLift = Math.min(MAX_PLATE_LIFT, S.plateLift + lam * INV_M_PLATE);
                recordFricContact(S, 100 + i, S._tA[0], S._tA[1], S._tA[2], 0, -1, 0, lam, S.plateFriction, 1);
                hitThisPoint = true;
              }
            }
          }
        }
      }

      // プレート外、または浮上プレートの下にある筐体底面 y=0（地下潜り込み防止）
      if (!inPlate || plateFloating) {
        if (hitThisPoint) {
          qRot(floorCos[i], floorSin[i], 0, S.qx, S.qy, S.qz, S.qw, S._tA);
          wx = S.px + S._tA[0];
          wy = S.py + S._tA[1];
          wz = S.pz + S._tA[2];
        }
        const penFloor = -(wy - rRing);
        if (penFloor > 0) {
          const wRing = computeGenInvMass(S, S._tA[0], S._tA[1], S._tA[2], 0, 1, 0);
          if (wRing > 1e-9) {
            const lam = penFloor / wRing;
            applyPosImpulse(S, S._tA[0], S._tA[1], S._tA[2], 0, 1, 0, lam);
            recordFricContact(S, 200 + i, S._tA[0], S._tA[1], S._tA[2], 0, 1, 0, lam, S.plateFriction, 0);
            hitThisPoint = true;
          }
        }
      }

      if (hitThisPoint && iter === SOLVER_ITERS - 1) {
        frameContacts++;
        if (S._floorPoolCount < FLOOR_CONTACT_CAP && S.contactPoolCount < CONTACT_POOL_CAP) {
          S.contactPoolX[S.contactPoolCount] = wx;
          S.contactPoolY[S.contactPoolCount] = inPlate && !plateFloating ? S.plateLift : 0;
          S.contactPoolZ[S.contactPoolCount] = wz;
          S.contactPoolIsHook[S.contactPoolCount] = 0;
          S.contactPoolCount++;
          S._floorPoolCount++;
        }
      }
    }

    // (c) 24分割リングカプセル vs 7分割 HOOK_PTS フックカプセル厳密衝突
    const dyHook = S.py - (S.plateLift + 1.5);
    const dHookSq = S.px * S.px + dyHook * dyHook + S.pz * S.pz;
    const rejectR = R + 5.2;
    if (dHookSq <= rejectR * rejectR) {
      updateRingSegWorld(S);
      for (let i = 0; i < N_RING_SEG; i++) {
        const i2 = (i + 1) % N_RING_SEG;
        let p1x = S._segWorldX[i], p1y = S._segWorldY[i], p1z = S._segWorldZ[i];
        let q1x = S._segWorldX[i2], q1y = S._segWorldY[i2], q1z = S._segWorldZ[i2];
        for (let j = 0; j < hookPts.length - 1; j++) {
          const p2x = hookPts[j][0];
          const p2y = hookPts[j][1] + S.plateLift;
          const p2z = hookPts[j][2];
          const q2x = hookPts[j + 1][0];
          const q2y = hookPts[j + 1][1] + S.plateLift;
          const q2z = hookPts[j + 1][2];

          segSegClosest(p1x, p1y, p1z, q1x, q1y, q1z, p2x, p2y, p2z, q2x, q2y, q2z, closest);
          const cAx = closest[0], cAy = closest[1], cAz = closest[2];
          const cBx = closest[3], cBy = closest[4], cBz = closest[5];
          const dfx = cAx - cBx;
          const dfy = cAy - cBy;
          const dfz = cAz - cBz;
          const dSq = dfx * dfx + dfy * dfy + dfz * dfz;
          if (dSq < minSepSq) {
            const d = safeSqrt(dSq);
            const nx = d > 1e-6 ? dfx / d : 0;
            const ny = d > 1e-6 ? dfy / d : 1;
            const nz = d > 1e-6 ? dfz / d : 0;
            const pen = minSep - d;
            const rx = cAx - S.px;
            const ry = cAy - S.py;
            const rz = cAz - S.pz;
            const wRing = computeGenInvMass(S, rx, ry, rz, nx, ny, nz);
            const canLift = (-ny > 0 || S.plateLift > 0.001);
            const wPlate = canLift ? INV_M_PLATE * (ny * ny) : 0;
            const wSum = wRing + wPlate;
            if (wSum > 1e-9) {
              const lam = pen / wSum;
              const moved = applyPosImpulse(S, rx, ry, rz, nx, ny, nz, lam);
              if (canLift) {
                S.plateLift = clamp(S.plateLift + (-ny) * lam * INV_M_PLATE, 0, MAX_PLATE_LIFT);
              }
              recordFricContact(
                S, 1000 + i * 16 + j,
                rx, ry, rz, nx, ny, nz, lam, S.hookFriction,
                canLift ? 1 : 0
              );
              // 位置・姿勢変更直後にリング頂点キャッシュを同期（多重押し出し・腕ズレ防止）
              if (moved) {
                updateRingSegWorld(S);
                p1x = S._segWorldX[i]; p1y = S._segWorldY[i]; p1z = S._segWorldZ[i];
                q1x = S._segWorldX[i2]; q1y = S._segWorldY[i2]; q1z = S._segWorldZ[i2];
              }
              if (iter === SOLVER_ITERS - 1) {
                frameContacts++;
                S.everHookHit = true;
                if (S._hookPoolCount < HOOK_CONTACT_CAP && S.contactPoolCount < CONTACT_POOL_CAP) {
                  S.contactPoolX[S.contactPoolCount] = cBx;
                  S.contactPoolY[S.contactPoolCount] = cBy;
                  S.contactPoolZ[S.contactPoolCount] = cBz;
                  S.contactPoolIsHook[S.contactPoolCount] = 1;
                  S.contactPoolCount++;
                  S._hookPoolCount++;
                }
              }
            }
          }
        }
      }
    }
  }

  // 速度復元
  S.vx = (S.px - S.ppx) / h;
  S.vy = (S.py - S.ppy) / h;
  S.vz = (S.pz - S.ppz) / h;

  const pqx = -S.pqx, pqy = -S.pqy, pqz = -S.pqz, pqw = S.pqw;
  let dqx = S.qw * pqx + S.qx * pqw + S.qy * pqz - S.qz * pqy;
  let dqy = S.qw * pqy - S.qx * pqz + S.qy * pqw + S.qz * pqx;
  let dqz = S.qw * pqz + S.qx * pqy - S.qy * pqx + S.qz * pqw;
  let dqw = S.qw * pqw - S.qx * pqx - S.qy * pqy - S.qz * pqz;
  if (dqw < 0) {
    dqx = -dqx;
    dqy = -dqy;
    dqz = -dqz;
    dqw = -dqw;
  }
  S.wx = (2 * dqx) / h;
  S.wy = (2 * dqy) / h;
  S.wz = (2 * dqz) / h;

  S.plateVel = (S.plateLift - S.platePrevLift) / h;
  if (!Number.isFinite(S.plateLift) || !Number.isFinite(S.plateVel)) {
    S.plateLift = safePrevLift;
    S.plateVel = 0;
  }

  // XPBD 速度レベル摩擦パス（全反復の累積λNに対して1回適用）
  for (let k = 0; k < S._fcCount; k++) {
    applyVelFriction(
      S,
      S._fcRx[k], S._fcRy[k], S._fcRz[k],
      S._fcNx[k], S._fcNy[k], S._fcNz[k],
      S._fcMu[k], S._fcLam[k], h,
      S._fcCanPlate[k] === 1
    );
  }

  if (S.plateLift <= 0) {
    S.plateLift = 0;
    if (S.plateVel < 0) S.plateVel = 0;
  } else if (S.plateLift >= MAX_PLATE_LIFT) {
    S.plateLift = MAX_PLATE_LIFT;
    if (S.plateVel > 0) S.plateVel = 0;
  }
  if (S.plateLift > S.maxLift) S.maxLift = S.plateLift;

  // FPS独立の接触減衰
  if (frameContacts > 0) {
    const cd = Math.exp(-CONTACT_DAMP_RATE * h);
    S.vx *= cd;
    S.vy *= cd;
    S.vz *= cd;
  }

  const vSq = S.vx * S.vx + S.vy * S.vy + S.vz * S.vz;
  if (vSq > MAX_RING_VEL * MAX_RING_VEL) {
    const s = MAX_RING_VEL / Math.sqrt(vSq);
    S.vx *= s;
    S.vy *= s;
    S.vz *= s;
  }
  const wSq = S.wx * S.wx + S.wy * S.wy + S.wz * S.wz;
  if (wSq > MAX_RING_OMEGA * MAX_RING_OMEGA) {
    const s = MAX_RING_OMEGA / Math.sqrt(wSq);
    S.wx *= s;
    S.wy *= s;
    S.wz *= s;
  }

  // 全状態 isFinite ガード（NaN 永久張り付き防止）
  const ringOk = Number.isFinite(S.px) && Number.isFinite(S.py) && Number.isFinite(S.pz)
    && Number.isFinite(S.qx) && Number.isFinite(S.qy) && Number.isFinite(S.qz) && Number.isFinite(S.qw)
    && Number.isFinite(S.vx) && Number.isFinite(S.vy) && Number.isFinite(S.vz)
    && Number.isFinite(S.wx) && Number.isFinite(S.wy) && Number.isFinite(S.wz);

  if (!ringOk) {
    S.px = safePpx;
    S.py = safePpy;
    S.pz = safePpz;
    S.qx = safePqx;
    S.qy = safePqy;
    S.qz = safePqz;
    S.qw = safePqw;
    S.vx = 0;
    S.vy = 0;
    S.vz = 0;
    S.wx = 0;
    S.wy = 0;
    S.wz = 0;
    normalizeQuat(S);
  }

  S.contacts = frameContacts;
}

// 固定480Hzアキュムレータで simDt 秒進める（FPS・スロー倍率非依存）
export function advanceSimulation(S, simDt) {
  if (!Number.isFinite(simDt) || simDt <= 0) return 0;
  S.accum = Math.min(S.accum + simDt, FIXED_DT * MAX_STEPS_PER_FRAME);

  let steps = 0;
  while (S.accum + ACCUM_EPS >= FIXED_DT && steps < MAX_STEPS_PER_FRAME) {
    stepDemo(S, FIXED_DT);
    stepSub(S, FIXED_DT);
    S.accum = Math.max(0, S.accum - FIXED_DT);
    steps++;
  }
  return steps;
}