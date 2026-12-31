// 6-DOF XPBD剛体物理コア v5.0（DOM / Three.js 完全非依存・現実減衰・反発・プレート3-DOF傾き対応）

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
  PLATE_INV_IX,
  PLATE_INV_IZ,
  PLATE_TILT_MAX,
  PLATE_TILT_K,
  PLATE_FLOOR_TILT_K,
  PLATE_TILT_DAMP,
  PLATE_PIVOT_Y,
  VX_HEAD,
  VZ_HEAD,
  VY_UP,
  BOUND_X_MIN,
  BOUND_X_MAX,
  BOUND_Z_MIN,
  BOUND_Z_MAX,
  WIN_LIFT_CM,
  WIN_HOLD_SEC,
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
  plateLocalToWorld,
  plateWorldToLocal,
  plateVecLocalToWorld,
  segSegClosest,
  floorCos,
  floorSin,
  segCos,
  segSin
} from './constants.js';

const SIGMA_VIB = 4.5;           // cm / s^(3/2) 相当（sqrt(h)スケール）
const SIGMA_TWIST = 0.50;        // rad / s^(3/2) 相当（sqrt(h)スケール）
const REST_CUTOFF = 10.0;        // cm/s（低速チャタリング防止カットオフ）
const YAW_MOVE_TORQUE = 0.032;   // ヘッド加減速からのねじれ誘起
const YAW_SWING_COUPLE = 0.045;  // 斜め揺れ時の異方性回転カップリング
const FLOOR_FRIC_CAP = 48;       // 床接触の上限（残り48枠をフック接触へ常時保証）
const SUPPORT_BAR_Z_EFF = 9.8;   // 突っ張り棒(z=±8.5, r=0.45)の傾き時有効Z範囲
const SUPPORT_BAR_TOP_Y = -PLATE_H; // 突っ張り棒上面 y = -0.90cm
const ACCUM_EPS = 1e-12;

export function createSimState(options = {}) {
  const rng = typeof options.rng === 'function' ? options.rng : Math.random;
  const mouthScale = options.mouthScale ?? 1.0;

  const S = {
    rng,

    // 台・距離設定（実機標準デフォルト）
    homeX: -22.0,
    homeZ: 20.0,
    homeY: 48.0,
    targetAngleDeg: 6,
    pauseSec: 1.0,
    vDown: 8.5,
    tDelay: 0.15,
    plateFriction: 0.22,
    hookFriction: 0.20,
    mouthScale,
    hookPts: computeHookPts(mouthScale),

    // v5.0 可変リアリティ物理パラメータ（振り子減衰・リング傾きやすさ・反発・板傾き）
    linDampRate: 0.34,          // 1/s（自由振り子半減期 ≈ 4.1s）
    angDampRate: 0.62,          // 1/s（リング回転減衰・傾き収まり）
    contactDampRate: 4.2,       // 1/s（接触時エネルギー減衰）
    yawSpringK: 1.4,            // rad/s^2 per rad（鎖ねじり復元剛性）
    yawDampC: 0.55,             // 1/s（鎖ねじり減衰）
    hookRestitution: 0.26,      // 鉄リング vs 真鍮フック反発係数
    plateRestitution: 0.18,     // 鉄リング vs プレート反発係数
    plateTiltK: PLATE_TILT_K,   // 浮上中プレート傾き復元剛性
    plateTiltMax: PLATE_TILT_MAX,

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

    // プレート3-DOF（垂直リフト＋ロール/ピッチ傾き）
    plateLift: 0,
    platePrevLift: 0,
    plateVel: 0,
    plateTiltX: 0,
    plateTiltZ: 0,
    plateWx: 0,
    plateWz: 0,
    maxLift: 0,
    winHoldTimer: 0,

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
    _tmpL: [0, 0, 0],
    _tmpN: [0, 0, 0],
    _closest: [0, 0, 0, 0, 0, 0],
    _segWorldX: new Float64Array(N_RING_SEG),
    _segWorldY: new Float64Array(N_RING_SEG),
    _segWorldZ: new Float64Array(N_RING_SEG),
    _hookWorldX: new Float64Array(8),
    _hookWorldY: new Float64Array(8),
    _hookWorldZ: new Float64Array(8),

    // 速度レベル摩擦・反発用の接触累積バッファ
    _fcKey: new Int32Array(MAX_FRIC_CONTACTS),
    _fcRx: new Float64Array(MAX_FRIC_CONTACTS),
    _fcRy: new Float64Array(MAX_FRIC_CONTACTS),
    _fcRz: new Float64Array(MAX_FRIC_CONTACTS),
    _fcNx: new Float64Array(MAX_FRIC_CONTACTS),
    _fcNy: new Float64Array(MAX_FRIC_CONTACTS),
    _fcNz: new Float64Array(MAX_FRIC_CONTACTS),
    _fcLam: new Float64Array(MAX_FRIC_CONTACTS),
    _fcMu: new Float64Array(MAX_FRIC_CONTACTS),
    _fcRest: new Float64Array(MAX_FRIC_CONTACTS),
    _fcCanPlate: new Uint8Array(MAX_FRIC_CONTACTS),
    _fcCount: 0,
    _fcFloorCount: 0,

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
  const rad = clamp(S.targetAngleDeg, 0, 80) * Math.PI / 180;
  const hPin = 2.0 * R * Math.sin(rad) + rRing;
  return L_CHAIN + hPin;
}

export function getEstimatedTopFloatCm(targetAngleDeg) {
  const rad = clamp(targetAngleDeg, 0, 80) * Math.PI / 180;
  return 2.0 * R * Math.sin(rad) + 0.45;
}

export function getRingHookClearance(S) {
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


// プレート下面が2本の突っ張り棒(z=±8.5, 上面y=-0.90cm)を貫通しないよう傾きを拘束
function plateMinBarY(lift, tx, tz) {
  const cz = Math.cos(tz);
  const sz = Math.sin(tz);
  const cx = Math.cos(tx);
  const sx = Math.sin(tx);
  return lift + (-(PLATE_W * 0.5) * Math.abs(sz) - PLATE_H * cz) * cx - SUPPORT_BAR_Z_EFF * Math.abs(sx);
}

function clampPlateTiltToBars(S) {
  const tx = S.plateTiltX;
  const tz = S.plateTiltZ;
  if (tx === 0 && tz === 0) return;
  if (plateMinBarY(S.plateLift, tx, tz) >= SUPPORT_BAR_TOP_Y) return;
  if (S.plateLift <= 1e-6) {
    S.plateTiltX = 0;
    S.plateTiltZ = 0;
    return;
  }
  let lo = 0.0;
  let hi = 1.0;
  for (let i = 0; i < 12; i++) {
    const mid = 0.5 * (lo + hi);
    if (plateMinBarY(S.plateLift, tx * mid, tz * mid) >= SUPPORT_BAR_TOP_Y) lo = mid;
    else hi = mid;
  }
  S.plateTiltX = tx * lo;
  S.plateTiltZ = tz * lo;
}

function updateHookWorld(S) {
  const pts = S.hookPts;
  const tx = S.plateTiltX;
  const tz = S.plateTiltZ;
  const lift = S.plateLift;
  for (let i = 0; i < pts.length; i++) {
    const p = pts[i];
    plateLocalToWorld(p[0], p[1], p[2], tx, tz, lift, S._tmpL);
    S._hookWorldX[i] = S._tmpL[0];
    S._hookWorldY[i] = S._tmpL[1];
    S._hookWorldZ[i] = S._tmpL[2];
  }
}

function recordContact(S, key, rx, ry, rz, nx, ny, nz, lam, mu, rest, canPlate, isHook) {
  if (lam <= 0 || !Number.isFinite(lam)) return;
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
      S._fcRest[k] = rest;
      S._fcCanPlate[k] = canPlate;
      return;
    }
  }
  if (!isHook && S._fcFloorCount >= FLOOR_FRIC_CAP) return;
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
    S._fcRest[count] = rest;
    S._fcCanPlate[count] = canPlate;
    S._fcCount = count + 1;
    if (!isHook) S._fcFloorCount++;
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

// 速度レベル法線反発（低速ランプカットオフ付き）
function applyVelRestitution(
  S, rx, ry, rz, nx, ny, nz, rest, canPlate,
  preVx, preVy, preVz, preWx, preWy, preWz, prePlateVel
) {
  if (rest <= 0) return;
  const vnPre = (preVx + (preWy * rz - preWz * ry)) * nx
    + (preVy + (preWz * rx - preWx * rz) - (canPlate ? prePlateVel : 0)) * ny
    + (preVz + (preWx * ry - preWy * rx)) * nz;
  if (vnPre >= -REST_CUTOFF) return;

  const ramp = clamp((-vnPre - REST_CUTOFF) / REST_CUTOFF, 0, 1);
  const eEff = rest * ramp;
  if (eEff <= 0) return;

  const vnPost = (S.vx + (S.wy * rz - S.wz * ry)) * nx
    + (S.vy + (S.wz * rx - S.wx * rz) - (canPlate ? S.plateVel : 0)) * ny
    + (S.vz + (S.wx * ry - S.wy * rx)) * nz;
  const dvN = (-eEff * vnPre) - vnPost;
  if (dvN <= 0) return;

  const wRing = computeGenInvMass(S, rx, ry, rz, nx, ny, nz);
  const wPlate = canPlate ? INV_M_PLATE * (ny * ny) : 0;
  const wSum = wRing + wPlate;
  if (wSum < 1e-9) return;

  const jN = dvN / wSum;
  S.vx += nx * jN * INV_M_RING;
  S.vy += ny * jN * INV_M_RING;
  S.vz += nz * jN * INV_M_RING;

  const tqx = (ry * nz - rz * ny) * jN;
  const tqy = (rz * nx - rx * nz) * jN;
  const tqz = (rx * ny - ry * nx) * jN;
  qRotConj(tqx, tqy, tqz, S.qx, S.qy, S.qz, S.qw, S._tB);
  qRot(S._tB[0] * INV_IX, S._tB[1] * INV_IY, S._tB[2] * INV_IZ, S.qx, S.qy, S.qz, S.qw, S._tC);
  S.wx += S._tC[0];
  S.wy += S._tC[1];
  S.wz += S._tC[2];

  if (canPlate) {
    S.plateVel -= ny * jN * INV_M_PLATE;
  }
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
  S.plateTiltX = 0;
  S.plateTiltZ = 0;
  S.plateWx = 0;
  S.plateWz = 0;
  S.maxLift = 0;
  S.winHoldTimer = 0;
  S.contacts = 0;
  S.everHookHit = false;
  S.win = false;
  S.resultText = '';
  S.accum = 0;
  S._fcCount = 0;
  S._fcFloorCount = 0;
  S.contactPoolCount = 0;
  S._floorPoolCount = 0;
  S._hookPoolCount = 0;
}

export function stepDemo(S, dt) {
  if (!S.demo) return;
  const d = S.demo;
  const targetX = Number.isFinite(d.targetX) ? d.targetX : (d.type === 'good' ? 3.2 : 0.0);
  const waitDur = Number.isFinite(d.waitDur) ? Math.max(0, d.waitDur) : (d.type === 'good' ? 0.90 : 0.20);
  const targetZ = Number.isFinite(d.targetZ) ? d.targetZ : 0.0;

  if (d.step === 'X') {
    if (S.phase === 'IDLE') startMoveX(S);
    if (S.hx >= targetX || S.hx >= BOUND_X_MAX) {
      stopMoveX(S);
      if (waitDur <= 0) {
        startMoveZ(S);
        d.step = 'Z';
      } else {
        d.step = 'WAIT';
        d.timer = 0;
      }
    }
  } else if (d.step === 'WAIT') {
    d.timer += dt;
    if (d.timer >= waitDur) {
      startMoveZ(S);
      d.step = 'Z';
    }
  } else if (d.step === 'Z') {
    if (S.hz <= targetZ || S.hz <= BOUND_Z_MIN) {
      stopMoveZ(S);
      d.step = 'RUN';
    }
  } else if (d.step === 'RUN') {
    if (S.phase === 'RESULT') S.demo = null;
  }
}

export function stepSub(S, h = FIXED_DT) {
  S.contactPoolCount = 0;
  S._floorPoolCount = 0;
  S._hookPoolCount = 0;
  S._fcCount = 0;
  S._fcFloorCount = 0;

  const prevHvx = S.hvx;
  const prevHvz = S.hvz;
  const targetHvx = (S.phase === 'MOVE_X' && S.holdX) ? VX_HEAD : 0;
  const targetHvz = (S.phase === 'MOVE_Z' && S.holdZ) ? -VZ_HEAD : 0;
  // 即②(waitDur=0)でMOVE_Zへ即移行しても横停止ジッター(stopTauX)が効くように修正
  const tauX = (S.phase === 'MOVE_X' && S.holdX) ? 0.08 : S.stopTauX;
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
    if (S.plateLift >= WIN_LIFT_CM) {
      S.winHoldTimer += h;
      if (S.winHoldTimer >= WIN_HOLD_SEC) S.win = true;
    } else {
      S.winHoldTimer = 0;
    }
    if (S.hy >= S.homeY) {
      S.hy = S.homeY;
      S.phase = 'RESULT';
      S.timer = 0;
      if (S.win || S.plateLift >= WIN_LIFT_CM) {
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

  const safePpx = Number.isFinite(S.px) ? S.px : S.homeX;
  const safePpy = Number.isFinite(S.py) ? S.py : S.homeY - L_CHAIN - R;
  const safePpz = Number.isFinite(S.pz) ? S.pz : S.homeZ;
  const safePqx = Number.isFinite(S.qx) ? S.qx : 0;
  const safePqy = Number.isFinite(S.qy) ? S.qy : 0;
  const safePqz = Number.isFinite(S.qz) ? S.qz : 0;
  const safePqw = Number.isFinite(S.qw) ? S.qw : 1;
  const safePrevLift = Number.isFinite(S.plateLift) ? clamp(S.plateLift, 0, MAX_PLATE_LIFT) : 0;
  const tiltMax = clamp(S.plateTiltMax, 0.05, 0.65);
  const safePrevTx = Number.isFinite(S.plateTiltX) ? clamp(S.plateTiltX, -tiltMax, tiltMax) : 0;
  const safePrevTz = Number.isFinite(S.plateTiltZ) ? clamp(S.plateTiltZ, -tiltMax, tiltMax) : 0;

  S.ppx = safePpx;
  S.ppy = safePpy;
  S.ppz = safePpz;
  S.pqx = safePqx;
  S.pqy = safePqy;
  S.pqz = safePqz;
  S.pqw = safePqw;
  S.platePrevLift = safePrevLift;
  S.plateTiltX = safePrevTx;
  S.plateTiltZ = safePrevTz;

  const sqrtH = Math.sqrt(h);
  const linDamp = Math.exp(-clamp(S.linDampRate, 0.02, 2.0) * h);
  const angDamp = Math.exp(-clamp(S.angDampRate, 0.05, 4.0) * h);
  const dvVibX = S.nVib > 0 ? randn(S.rng) * SIGMA_VIB * S.nVib * sqrtH : 0;
  const dvVibZ = S.nVib > 0 ? randn(S.rng) * SIGMA_VIB * S.nVib * sqrtH : 0;
  S.vx = (S.vx + dvVibX) * linDamp;
  S.vy = (S.vy - G * h) * linDamp;
  S.vz = (S.vz + dvVibZ) * linDamp;
  S.wx *= angDamp;
  S.wy *= angDamp;
  S.wz *= angDamp;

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
    S.wy += (-S.yawSpringK * yaw - S.yawDampC * S.wy + moveTorque + swingCouple) * yawWeight * h
      + dwTwist * yawWeight;
  }

  // 反発計算用の衝突前速度スナップショット
  const preVx = S.vx;
  const preVy = S.vy;
  const preVz = S.vz;
  const preWx = S.wx;
  const preWy = S.wy;
  const preWz = S.wz;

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
  let prePlateVel = S.plateVel;
  S.plateLift = (Number.isFinite(S.plateLift) ? S.plateLift : safePrevLift) + S.plateVel * h;
  if (S.plateLift < 0) {
    S.plateLift = 0;
    S.plateVel = 0;
    prePlateVel = 0;
  }

  if (!Number.isFinite(S.plateWx)) S.plateWx = 0;
  if (!Number.isFinite(S.plateWz)) S.plateWz = 0;
  const kTilt = S.plateLift > 0.05 ? clamp(S.plateTiltK, 5.0, 200.0) : PLATE_FLOOR_TILT_K;
  S.plateWx += (-kTilt * S.plateTiltX - PLATE_TILT_DAMP * S.plateWx) * h;
  S.plateWz += (-kTilt * S.plateTiltZ - PLATE_TILT_DAMP * S.plateWz) * h;
  S.plateTiltX = clamp(S.plateTiltX + S.plateWx * h, -tiltMax, tiltMax);
  S.plateTiltZ = clamp(S.plateTiltZ + S.plateWz * h, -tiltMax, tiltMax);
  clampPlateTiltToBars(S);

  let frameContacts = 0;
  const halfW = PLATE_W * 0.5;
  const halfD = PLATE_D * 0.5;
  const minSep = rRing + rHook;
  const minSepSq = minSep * minSep;
  const closest = S._closest;
  const tmpL = S._tmpL;
  const tmpN = S._tmpN;
  const hookLen = S.hookPts.length;
  const plateRest = clamp(S.plateRestitution, 0, 0.7);
  const hookRest = clamp(S.hookRestitution, 0, 0.7);

  for (let iter = 0; iter < SOLVER_ITERS; iter++) {
    // (a) 片側ボールチェーン拘束
    qRot(0, R, 0, S.qx, S.qy, S.qz, S.qw, S._tA);
    const dx = S.hx - (S.px + S._tA[0]);
    const dy = S.hy - (S.py + S._tA[1]);
    const dz = S.hz - (S.pz + S._tA[2]);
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

    // (b) 32点リング vs プレート（側面含む3-DOF OBB）＋ 全域筐体底面 y=0
    const plateActive = S.plateLift > 0.001 || Math.abs(S.plateTiltX) > 1e-4 || Math.abs(S.plateTiltZ) > 1e-4;
    if (S.py - R - rRing < S.plateLift + 3.5) {
      for (let i = 0; i < N_RING_FLOOR; i++) {
        qRot(floorCos[i], floorSin[i], 0, S.qx, S.qy, S.qz, S.qw, S._tA);
        let wx = S.px + S._tA[0];
        let wy = S.py + S._tA[1];
        let wz = S.pz + S._tA[2];
        let hitThisPoint = false;

        if (!plateActive) {
          const pen = -(wy - rRing);
          if (pen > 0) {
            const wRing = computeGenInvMass(S, S._tA[0], S._tA[1], S._tA[2], 0, 1, 0);
            if (wRing > 1e-9) {
              const lam = pen / wRing;
              applyPosImpulse(S, S._tA[0], S._tA[1], S._tA[2], 0, 1, 0, lam);
              recordContact(S, i, S._tA[0], S._tA[1], S._tA[2], 0, 1, 0, lam, S.plateFriction, plateRest, 0, false);
              hitThisPoint = true;
            }
          }
        } else {
          // 浮上・傾き中のプレートOBB（上面・下面・X/Z側面の最短押し出し）
          plateWorldToLocal(wx, wy, wz, S.plateTiltX, S.plateTiltZ, S.plateLift, tmpL);
          const lx = tmpL[0], ly = tmpL[1], lz = tmpL[2];
          const cx = clamp(lx, -halfW, halfW);
          const cy = clamp(ly, -PLATE_H, 0.0);
          const cz = clamp(lz, -halfD, halfD);
          const dlx = lx - cx, dly = ly - cy, dlz = lz - cz;
          const dSq = dlx * dlx + dly * dly + dlz * dlz;
          if (dSq < rRing * rRing) {
            let lnx, lny, lnz, pen;
            if (dSq > 1e-10) {
              const d = Math.sqrt(dSq);
              lnx = dlx / d; lny = dly / d; lnz = dlz / d;
              pen = rRing - d;
            } else {
              const dTop = -ly;
              const dBot = ly + PLATE_H;
              const dR = halfW - lx;
              const dL = lx + halfW;
              const dF = halfD - lz;
              const dB = lz + halfD;
              const m = Math.min(dTop, dBot, dR, dL, dF, dB);
              pen = m + rRing;
              if (m === dTop) { lnx = 0; lny = 1; lnz = 0; }
              else if (m === dBot) { lnx = 0; lny = -1; lnz = 0; }
              else if (m === dR) { lnx = 1; lny = 0; lnz = 0; }
              else if (m === dL) { lnx = -1; lny = 0; lnz = 0; }
              else if (m === dF) { lnx = 0; lny = 0; lnz = 1; }
              else { lnx = 0; lny = 0; lnz = -1; }
            }
            plateVecLocalToWorld(lnx, lny, lnz, S.plateTiltX, S.plateTiltZ, tmpN);
            const nx = tmpN[0], ny = tmpN[1], nz = tmpN[2];
            const wRing = computeGenInvMass(S, S._tA[0], S._tA[1], S._tA[2], nx, ny, nz);
            const canMovePlate = S.plateLift > 0.001 || -ny > 0;
            const wSum = wRing + (canMovePlate ? INV_M_PLATE * (ny * ny) : 0);
            if (wSum > 1e-9) {
              const lam = pen / wSum;
              applyPosImpulse(S, S._tA[0], S._tA[1], S._tA[2], nx, ny, nz, lam);
              if (canMovePlate) {
                S.plateLift = clamp(S.plateLift + (-ny) * lam * INV_M_PLATE, 0, MAX_PLATE_LIFT);
              }
              recordContact(S, 100 + i, S._tA[0], S._tA[1], S._tA[2], nx, ny, nz, lam, S.plateFriction, plateRest, canMovePlate ? 1 : 0, false);
              hitThisPoint = true;
            }
          }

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
              recordContact(S, 200 + i, S._tA[0], S._tA[1], S._tA[2], 0, 1, 0, lam, S.plateFriction, plateRest, 0, false);
              hitThisPoint = true;
            }
          }
        }

        if (hitThisPoint && iter === SOLVER_ITERS - 1) {
          frameContacts++;
          if (S._floorPoolCount < FLOOR_CONTACT_CAP && S.contactPoolCount < CONTACT_POOL_CAP) {
            S.contactPoolX[S.contactPoolCount] = wx;
            S.contactPoolY[S.contactPoolCount] = plateActive ? Math.max(0, wy - rRing) : 0;
            S.contactPoolZ[S.contactPoolCount] = wz;
            S.contactPoolIsHook[S.contactPoolCount] = 0;
            S.contactPoolCount++;
            S._floorPoolCount++;
          }
        }
      }
    }

    // (c) 24分割リングカプセル vs 7分割 HOOK_PTS フックカプセル厳密衝突（プレート傾き反映）
    const dyHook = S.py - (S.plateLift + 1.5);
    const dHookSq = S.px * S.px + dyHook * dyHook + S.pz * S.pz;
    const rejectR = R + 5.6;
    if (dHookSq <= rejectR * rejectR) {
      updateHookWorld(S);
      updateRingSegWorld(S);
      for (let i = 0; i < N_RING_SEG; i++) {
        const i2 = (i + 1) % N_RING_SEG;
        let p1x = S._segWorldX[i], p1y = S._segWorldY[i], p1z = S._segWorldZ[i];
        let q1x = S._segWorldX[i2], q1y = S._segWorldY[i2], q1z = S._segWorldZ[i2];
        let segDirty = false;

        for (let j = 0; j < hookLen - 1; j++) {
          const p2x = S._hookWorldX[j], p2y = S._hookWorldY[j], p2z = S._hookWorldZ[j];
          const q2x = S._hookWorldX[j + 1], q2y = S._hookWorldY[j + 1], q2z = S._hookWorldZ[j + 1];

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
            const prx = cBx;
            const pry = cBy - (S.plateLift + PLATE_PIVOT_Y);
            const prz = cBz;
            const ptqx = -(pry * nz - prz * ny);
            const ptqz = -(prx * ny - pry * nx);
            const wPlate = canLift
              ? (INV_M_PLATE * (ny * ny) + ptqx * ptqx * PLATE_INV_IX + ptqz * ptqz * PLATE_INV_IZ)
              : 0;
            const wSum = wRing + wPlate;
            if (wSum > 1e-9) {
              const lam = pen / wSum;
              const moved = applyPosImpulse(S, rx, ry, rz, nx, ny, nz, lam);
              if (canLift) {
                S.plateLift = clamp(S.plateLift + (-ny) * lam * INV_M_PLATE, 0, MAX_PLATE_LIFT);
                S.plateTiltX = clamp(S.plateTiltX + ptqx * lam * PLATE_INV_IX, -tiltMax, tiltMax);
                S.plateTiltZ = clamp(S.plateTiltZ + ptqz * lam * PLATE_INV_IZ, -tiltMax, tiltMax);
                clampPlateTiltToBars(S);
                updateHookWorld(S);
              }
              recordContact(
                S, 1000 + i * 16 + j,
                rx, ry, rz, nx, ny, nz, lam, S.hookFriction, hookRest,
                canLift ? 1 : 0, true
              );
              if (moved) {
                qRot(segCos[i], segSin[i], 0, S.qx, S.qy, S.qz, S.qw, S._tA);
                p1x = S.px + S._tA[0]; p1y = S.py + S._tA[1]; p1z = S.pz + S._tA[2];
                S._segWorldX[i] = p1x; S._segWorldY[i] = p1y; S._segWorldZ[i] = p1z;
                qRot(segCos[i2], segSin[i2], 0, S.qx, S.qy, S.qz, S.qw, S._tA);
                q1x = S.px + S._tA[0]; q1y = S.py + S._tA[1]; q1z = S.pz + S._tA[2];
                S._segWorldX[i2] = q1x; S._segWorldY[i2] = q1y; S._segWorldZ[i2] = q1z;
                segDirty = true;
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
        if (segDirty) updateRingSegWorld(S);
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
  const dqw = S.qw * pqw - S.qx * pqx - S.qy * pqy - S.qz * pqz;
  if (dqw < 0) {
    dqx = -dqx;
    dqy = -dqy;
    dqz = -dqz;
  }
  S.wx = (2 * dqx) / h;
  S.wy = (2 * dqy) / h;
  S.wz = (2 * dqz) / h;

  clampPlateTiltToBars(S);
  S.plateVel = (S.plateLift - S.platePrevLift) / h;
  S.plateWx = (S.plateTiltX - safePrevTx) / h;
  S.plateWz = (S.plateTiltZ - safePrevTz) / h;
  if (!Number.isFinite(S.plateLift) || !Number.isFinite(S.plateVel)) {
    S.plateLift = safePrevLift;
    S.plateVel = 0;
  }
  if (!Number.isFinite(S.plateTiltX) || !Number.isFinite(S.plateWx)) {
    S.plateTiltX = safePrevTx;
    S.plateWx = 0;
  }
  if (!Number.isFinite(S.plateTiltZ) || !Number.isFinite(S.plateWz)) {
    S.plateTiltZ = safePrevTz;
    S.plateWz = 0;
  }

  // XPBD 速度レベル：反発＋クーロン摩擦パス
  for (let k = 0; k < S._fcCount; k++) {
    const canPlate = S._fcCanPlate[k] === 1;
    applyVelRestitution(
      S,
      S._fcRx[k], S._fcRy[k], S._fcRz[k],
      S._fcNx[k], S._fcNy[k], S._fcNz[k],
      S._fcRest[k], canPlate,
      preVx, preVy, preVz, preWx, preWy, preWz, prePlateVel
    );
    applyVelFriction(
      S,
      S._fcRx[k], S._fcRy[k], S._fcRz[k],
      S._fcNx[k], S._fcNy[k], S._fcNz[k],
      S._fcMu[k], S._fcLam[k], h,
      canPlate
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

  if (frameContacts > 0) {
    const cd = Math.exp(-clamp(S.contactDampRate, 0, 12) * h);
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