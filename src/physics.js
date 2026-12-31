// 6-DOF XPBD剛体物理コア v5.4（DOM/Three.js非依存・厳密3-DOF結合・空中無損失高速パス）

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
  plateLocalToWorld,
  plateWorldToLocal,
  plateVecLocalToWorld,
  segSegClosest,
  floorCos,
  floorSin,
  segCos,
  segSin
} from './constants.js';

const SIGMA_VIB = 4.5;
const SIGMA_TWIST = 0.50;
const REST_CUTOFF = 10.0;
const YAW_MOVE_TORQUE = 0.032;
const YAW_SWING_COUPLE = 0.045;
const FLOOR_FRIC_CAP = 48;
const SUPPORT_BAR_Z_EFF = 9.8;
const SUPPORT_BAR_TOP_Y = -PLATE_H;
const MAX_PLATE_OMEGA = 15.0;
const ACCUM_EPS = 1e-12;
const MIN_SEP = rRing + rHook;
const MIN_SEP_SQ = MIN_SEP * MIN_SEP;
const INV_I_DIFF = INV_IZ - INV_IX;
const AIR_CLEAR_Y = HOOK_TOP_Y + MIN_SEP + 0.35; // プレート非浮上時に床・フック接触が絶対発生しない最下端高さ

export function createSimState(options = {}) {
  const rng = typeof options.rng === 'function' ? options.rng : Math.random;
  const mouthScale = options.mouthScale ?? 1.0;

  const _w = {
    ux: 1, uy: 0, uz: 0,
    vx: 0, vy: 1, vz: 0,
    nx: 0, ny: 0, nz: 1,
    cH: -1,
    cLinRate: -1, cLinDamp: 1,
    cAngRate: -1, cAngDamp: 1,
    cContRate: -1, cContDamp: 1,
    cAngleDeg: NaN, cLowY: 0,
    hookMinX: -2, hookMaxX: 2,
    hookMinY: -1, hookMaxY: 4,
    hookMinZ: -1, hookMaxZ: 1,
    hookSegMinX: new Float64Array(7),
    hookSegMaxX: new Float64Array(7),
    hookSegMinY: new Float64Array(7),
    hookSegMaxY: new Float64Array(7),
    hookSegMinZ: new Float64Array(7),
    hookSegMaxZ: new Float64Array(7),
    hookStaticValid: false,
    hookStaticScale: -1,
    tmpL: [0, 0, 0],
    tmpN: [0, 0, 0],
    closest: [0, 0, 0, 0, 0, 0],
    segWorldX: new Float64Array(N_RING_SEG),
    segWorldY: new Float64Array(N_RING_SEG),
    segWorldZ: new Float64Array(N_RING_SEG),
    hookWorldX: new Float64Array(8),
    hookWorldY: new Float64Array(8),
    hookWorldZ: new Float64Array(8),
    fcPrx: new Float64Array(MAX_FRIC_CONTACTS),
    fcPry: new Float64Array(MAX_FRIC_CONTACTS),
    fcPrz: new Float64Array(MAX_FRIC_CONTACTS)
  };

  return {
    rng,

    // 台・距離設定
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

    // 可変リアリティ物理パラメータ
    linDampRate: 0.34,
    angDampRate: 0.62,
    contactDampRate: 4.2,
    yawSpringK: 1.4,
    yawDampC: 0.55,
    hookRestitution: 0.26,
    plateRestitution: 0.18,
    plateTiltK: PLATE_TILT_K,
    plateTiltMax: PLATE_TILT_MAX,

    // 外乱ノイズ
    nResid: 0.20,
    nJitter: 0.03,
    nVib: 0.15,
    nTwist: 0.20,

    // クレーン状態
    phase: 'IDLE',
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
    qx: 0, qy: 0, qz: 0, qw: 1,
    vx: 0, vy: 0, vz: 0,
    wx: 0, wy: 0, wz: 0,
    ppx: -22.0,
    ppy: 48.0 - L_CHAIN - R,
    ppz: 20.0,
    pqx: 0, pqy: 0, pqz: 0, pqw: 1,
    chainTension: 1.0,

    // プレート3-DOF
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
    accum: 0,

    _w,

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

    // 接触点プール
    contactPoolX: new Float64Array(CONTACT_POOL_CAP),
    contactPoolY: new Float64Array(CONTACT_POOL_CAP),
    contactPoolZ: new Float64Array(CONTACT_POOL_CAP),
    contactPoolIsHook: new Uint8Array(CONTACT_POOL_CAP),
    contactPoolCount: 0,
    _floorPoolCount: 0,
    _hookPoolCount: 0
  };
}

export function setMouthScale(S, mouthScale) {
  S.mouthScale = clamp(mouthScale, 0.8, 1.5);
  computeHookPts(S.mouthScale, S.hookPts);
  S._w.hookStaticValid = false;
}

export function getHeadLowY(S) {
  const deg = S.targetAngleDeg;
  const w = S._w;
  if (w && w.cAngleDeg === deg) return w.cLowY;
  const rad = clamp(deg, 0, 80) * Math.PI / 180;
  const lowY = L_CHAIN + (2.0 * R * Math.sin(rad) + rRing);
  if (w) {
    w.cAngleDeg = deg;
    w.cLowY = lowY;
  }
  return lowY;
}

export function getEstimatedTopFloatCm(targetAngleDeg) {
  const rad = clamp(targetAngleDeg, 0, 80) * Math.PI / 180;
  return 2.0 * R * Math.sin(rad) + 0.45;
}

export function getRingHookClearance(S) {
  return (S.py - R - rRing) - (HOOK_TOP_Y + rHook + S.plateLift);
}

function syncRingBasis(S, w) {
  const qx = S.qx, qy = S.qy, qz = S.qz, qw = S.qw;
  const xx = qx * qx, yy = qy * qy, zz = qz * qz;
  const xy = qx * qy, xz = qx * qz, yz = qy * qz;
  const wx = qw * qx, wy = qw * qy, wz = qw * qz;
  w.ux = 1 - 2 * (yy + zz);
  w.uy = 2 * (xy + wz);
  w.uz = 2 * (xz - wy);
  w.vx = 2 * (xy - wz);
  w.vy = 1 - 2 * (xx + zz);
  w.vz = 2 * (yz + wx);
  w.nx = 2 * (xz + wy);
  w.ny = 2 * (yz - wx);
  w.nz = 1 - 2 * (xx + yy);
}

function normalizeQuat(S) {
  const l = safeSqrt(S.qx * S.qx + S.qy * S.qy + S.qz * S.qz + S.qw * S.qw);
  if (l > 1e-8) {
    const inv = 1 / l;
    S.qx *= inv; S.qy *= inv; S.qz *= inv; S.qw *= inv;
  } else {
    S.qx = 0; S.qy = 0; S.qz = 0; S.qw = 1;
  }
}

export function clearFrictionBuffer(S) {
  S._fcCount = 0;
  S._fcFloorCount = 0;
}

function updateRingSegWorld(S, w) {
  const px = S.px, py = S.py, pz = S.pz;
  const ux = w.ux, uy = w.uy, uz = w.uz;
  const vx = w.vx, vy = w.vy, vz = w.vz;
  const sx = w.segWorldX, sy = w.segWorldY, sz = w.segWorldZ;
  for (let i = 0; i < N_RING_SEG; i++) {
    const c = segCos[i], s = segSin[i];
    sx[i] = px + ux * c + vx * s;
    sy[i] = py + uy * c + vy * s;
    sz[i] = pz + uz * c + vz * s;
  }
}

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
    S.plateTiltX = 0; S.plateTiltZ = 0;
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

function updateHookWorld(S, w, isStatic) {
  if (isStatic && w.hookStaticValid && w.hookStaticScale === S.mouthScale) {
    return;
  }
  const pts = S.hookPts;
  const len = pts.length;
  const hwx = w.hookWorldX, hwy = w.hookWorldY, hwz = w.hookWorldZ;
  let minX = 1e9, maxX = -1e9;
  let minY = 1e9, maxY = -1e9;
  let minZ = 1e9, maxZ = -1e9;

  if (isStatic) {
    for (let i = 0; i < len; i++) {
      const p = pts[i];
      const x = p[0], y = p[1], z = p[2];
      hwx[i] = x; hwy[i] = y; hwz[i] = z;
      if (x < minX) minX = x; if (x > maxX) maxX = x;
      if (y < minY) minY = y; if (y > maxY) maxY = y;
      if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
    }
    w.hookStaticValid = true;
    w.hookStaticScale = S.mouthScale;
  } else {
    const tx = S.plateTiltX;
    const tz = S.plateTiltZ;
    const lift = S.plateLift;
    const tmp = w.tmpL;
    for (let i = 0; i < len; i++) {
      const p = pts[i];
      plateLocalToWorld(p[0], p[1], p[2], tx, tz, lift, tmp);
      const x = tmp[0], y = tmp[1], z = tmp[2];
      hwx[i] = x; hwy[i] = y; hwz[i] = z;
      if (x < minX) minX = x; if (x > maxX) maxX = x;
      if (y < minY) minY = y; if (y > maxY) maxY = y;
      if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
    }
    w.hookStaticValid = false;
  }

  w.hookMinX = minX - MIN_SEP; w.hookMaxX = maxX + MIN_SEP;
  w.hookMinY = minY - MIN_SEP; w.hookMaxY = maxY + MIN_SEP;
  w.hookMinZ = minZ - MIN_SEP; w.hookMaxZ = maxZ + MIN_SEP;

  for (let j = 0; j < len - 1; j++) {
    const x1 = hwx[j], x2 = hwx[j + 1];
    const y1 = hwy[j], y2 = hwy[j + 1];
    const z1 = hwz[j], z2 = hwz[j + 1];
    w.hookSegMinX[j] = (x1 < x2 ? x1 : x2) - MIN_SEP;
    w.hookSegMaxX[j] = (x1 > x2 ? x1 : x2) + MIN_SEP;
    w.hookSegMinY[j] = (y1 < y2 ? y1 : y2) - MIN_SEP;
    w.hookSegMaxY[j] = (y1 > y2 ? y1 : y2) + MIN_SEP;
    w.hookSegMinZ[j] = (z1 < z2 ? z1 : z2) - MIN_SEP;
    w.hookSegMaxZ[j] = (z1 > z2 ? z1 : z2) + MIN_SEP;
  }
}

function recordContact(S, w, key, rx, ry, rz, prx, pry, prz, nx, ny, nz, lam, mu, rest, canPlate, isHook) {
  if (lam <= 0 || !Number.isFinite(lam)) return;
  const count = S._fcCount;
  const keys = S._fcKey;
  for (let k = 0; k < count; k++) {
    if (keys[k] === key) {
      S._fcLam[k] += lam;
      S._fcRx[k] = rx; S._fcRy[k] = ry; S._fcRz[k] = rz;
      w.fcPrx[k] = prx; w.fcPry[k] = pry; w.fcPrz[k] = prz;
      S._fcNx[k] = nx; S._fcNy[k] = ny; S._fcNz[k] = nz;
      S._fcMu[k] = mu; S._fcRest[k] = rest;
      S._fcCanPlate[k] = canPlate;
      return;
    }
  }
  if (!isHook && S._fcFloorCount >= FLOOR_FRIC_CAP) return;
  if (count < MAX_FRIC_CONTACTS) {
    keys[count] = key;
    S._fcRx[count] = rx; S._fcRy[count] = ry; S._fcRz[count] = rz;
    w.fcPrx[count] = prx; w.fcPry[count] = pry; w.fcPrz[count] = prz;
    S._fcNx[count] = nx; S._fcNy[count] = ny; S._fcNz[count] = nz;
    S._fcLam[count] = lam;
    S._fcMu[count] = mu;
    S._fcRest[count] = rest;
    S._fcCanPlate[count] = canPlate;
    S._fcCount = count + 1;
    if (!isHook) S._fcFloorCount++;
  }
}

function computeGenInvMass(w, rx, ry, rz, nx, ny, nz) {
  const tqx = ry * nz - rz * ny;
  const tqy = rz * nx - rx * nz;
  const tqz = rx * ny - ry * nx;
  const dotN = tqx * w.nx + tqy * w.ny + tqz * w.nz;
  const rot = INV_IX * (tqx * tqx + tqy * tqy + tqz * tqz) + INV_I_DIFF * (dotN * dotN);
  return INV_M_RING + (rot > 0 && Number.isFinite(rot) ? rot : 0);
}

function applyPosImpulse(S, w, rx, ry, rz, nx, ny, nz, lambda) {
  if (!Number.isFinite(lambda) || Math.abs(lambda) < 1e-10) return false;
  S.px += nx * lambda * INV_M_RING;
  S.py += ny * lambda * INV_M_RING;
  S.pz += nz * lambda * INV_M_RING;

  const tqx = (ry * nz - rz * ny) * lambda;
  const tqy = (rz * nx - rx * nz) * lambda;
  const tqz = (rx * ny - ry * nx) * lambda;
  const dScale = INV_I_DIFF * (tqx * w.nx + tqy * w.ny + tqz * w.nz);
  let dkx = INV_IX * tqx + dScale * w.nx;
  let dky = INV_IX * tqy + dScale * w.ny;
  let dkz = INV_IX * tqz + dScale * w.nz;

  const magSq = dkx * dkx + dky * dky + dkz * dkz;
  if (magSq > MAX_POS_ROT_STEP * MAX_POS_ROT_STEP) {
    const s = MAX_POS_ROT_STEP / Math.sqrt(magSq);
    dkx *= s; dky *= s; dkz *= s;
  }
  const hx = dkx * 0.5, hy = dky * 0.5, hz = dkz * 0.5;
  const qx = S.qx, qy = S.qy, qz = S.qz, qw = S.qw;
  S.qx = qx + (hx * qw + hy * qz - hz * qy);
  S.qy = qy + (hy * qw + hz * qx - hx * qz);
  S.qz = qz + (hz * qw + hx * qy - hy * qx);
  S.qw = qw + (-hx * qx - hy * qy - hz * qz);
  normalizeQuat(S);
  syncRingBasis(S, w);
  return true;
}

function applyVelRestitution(
  S, w, rx, ry, rz, prx, pry, prz, nx, ny, nz, rest, canPlate, cx, sx,
  preVx, preVy, preVz, preWx, preWy, preWz, prePlateVel, prePlateWx, prePlateWz
) {
  if (rest <= 0) return;

  const canLift = canPlate && (S.plateLift > 0.001 || ny < 0);
  const canTilt = canPlate && S.plateLift > 0.001;

  const jxY = canTilt ? -prz : 0;
  const jxZ = canTilt ? pry : 0;
  const jzX = canTilt ? (-sx * prz - cx * pry) : 0;
  const jzY = canTilt ? (cx * prx) : 0;
  const jzZ = canTilt ? (sx * prx) : 0;

  const prePpx = canTilt ? prePlateWz * jzX : 0;
  const prePpy = (canLift ? prePlateVel : 0) + (canTilt ? prePlateWx * jxY + prePlateWz * jzY : 0);
  const prePpz = canTilt ? prePlateWx * jxZ + prePlateWz * jzZ : 0;

  const vnPre = (preVx + (preWy * rz - preWz * ry) - prePpx) * nx
    + (preVy + (preWz * rx - preWx * rz) - prePpy) * ny
    + (preVz + (preWx * ry - preWy * rx) - prePpz) * nz;
  if (vnPre >= -REST_CUTOFF) return;

  const ramp = clamp((-vnPre - REST_CUTOFF) / REST_CUTOFF, 0, 1);
  const eEff = rest * ramp;
  if (eEff <= 0) return;

  const postPpx = canTilt ? S.plateWz * jzX : 0;
  const postPpy = (canLift ? S.plateVel : 0) + (canTilt ? S.plateWx * jxY + S.plateWz * jzY : 0);
  const postPpz = canTilt ? S.plateWx * jxZ + S.plateWz * jzZ : 0;

  const vnPost = (S.vx + (S.wy * rz - S.wz * ry) - postPpx) * nx
    + (S.vy + (S.wz * rx - S.wx * rz) - postPpy) * ny
    + (S.vz + (S.wx * ry - S.wy * rx) - postPpz) * nz;
  const dvN = (-eEff * vnPre) - vnPost;
  if (dvN <= 0) return;

  const gtx = canTilt ? -(ny * jxY + nz * jxZ) : 0;
  const gtz = canTilt ? -(nx * jzX + ny * jzY + nz * jzZ) : 0;
  const wRing = computeGenInvMass(w, rx, ry, rz, nx, ny, nz);
  const wPlate = (canLift ? INV_M_PLATE * (ny * ny) : 0)
    + (canTilt ? (gtx * gtx * PLATE_INV_IX + gtz * gtz * PLATE_INV_IZ) : 0);
  const wSum = wRing + wPlate;
  if (wSum < 1e-9) return;

  const jN = dvN / wSum;
  S.vx += nx * jN * INV_M_RING;
  S.vy += ny * jN * INV_M_RING;
  S.vz += nz * jN * INV_M_RING;

  const tqx = (ry * nz - rz * ny) * jN;
  const tqy = (rz * nx - rx * nz) * jN;
  const tqz = (rx * ny - ry * nx) * jN;
  const dScale = INV_I_DIFF * (tqx * w.nx + tqy * w.ny + tqz * w.nz);
  S.wx += INV_IX * tqx + dScale * w.nx;
  S.wy += INV_IX * tqy + dScale * w.ny;
  S.wz += INV_IX * tqz + dScale * w.nz;

  if (canLift) S.plateVel -= ny * jN * INV_M_PLATE;
  if (canTilt) {
    S.plateWx += gtx * jN * PLATE_INV_IX;
    S.plateWz += gtz * jN * PLATE_INV_IZ;
  }
}

function applyVelFriction(S, w, rx, ry, rz, prx, pry, prz, nx, ny, nz, mu, lamN, h, canPlate, cx, sx) {
  if (lamN <= 0 || mu <= 0 || h <= 0) return;

  const canTilt = canPlate && S.plateLift > 0.001;
  const jxY = canTilt ? -prz : 0;
  const jxZ = canTilt ? pry : 0;
  const jzX = canTilt ? (-sx * prz - cx * pry) : 0;
  const jzY = canTilt ? (cx * prx) : 0;
  const jzZ = canTilt ? (sx * prx) : 0;

  const ppx = canTilt ? S.plateWz * jzX : 0;
  const ppy = (canPlate ? S.plateVel : 0) + (canTilt ? S.plateWx * jxY + S.plateWz * jzY : 0);
  const ppz = canTilt ? S.plateWx * jxZ + S.plateWz * jzZ : 0;

  const vpx = S.vx + (S.wy * rz - S.wz * ry) - ppx;
  const vpy = S.vy + (S.wz * rx - S.wx * rz) - ppy;
  const vpz = S.vz + (S.wx * ry - S.wy * rx) - ppz;

  const vn = vpx * nx + vpy * ny + vpz * nz;
  const vtx = vpx - vn * nx;
  const vty = vpy - vn * ny;
  const vtz = vpz - vn * nz;
  const vt = safeSqrt(vtx * vtx + vty * vty + vtz * vtz);
  if (vt < 1e-4) return;

  const invVt = 1 / vt;
  const tx = vtx * invVt, ty = vty * invVt, tz = vtz * invVt;

  const plateCanMoveTan = canPlate && (ty > 0 || S.plateLift > 0.001);
  const gtTx = canTilt ? (ty * jxY + tz * jxZ) : 0;
  const gtTz = canTilt ? (tx * jzX + ty * jzY + tz * jzZ) : 0;
  const wRingTan = computeGenInvMass(w, rx, ry, rz, tx, ty, tz);
  const wPlateTan = (plateCanMoveTan ? INV_M_PLATE * (ty * ty) : 0)
    + (canTilt ? (gtTx * gtTx * PLATE_INV_IX + gtTz * gtTz * PLATE_INV_IZ) : 0);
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
  const dScale = INV_I_DIFF * (tqx * w.nx + tqy * w.ny + tqz * w.nz);
  S.wx += INV_IX * tqx + dScale * w.nx;
  S.wy += INV_IX * tqy + dScale * w.ny;
  S.wz += INV_IX * tqz + dScale * w.nz;

  if (plateCanMoveTan && ty !== 0) S.plateVel += ty * jT * INV_M_PLATE;
  if (canTilt) {
    S.plateWx += gtTx * jT * PLATE_INV_IX;
    S.plateWz += gtTz * jT * PLATE_INV_IZ;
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
  const w = S._w;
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
  S.qx = 0; S.qy = 0; S.qz = 0; S.qw = 1;
  S.vx = 0; S.vy = 0; S.vz = 0;
  S.wx = 0; S.wy = 0; S.wz = 0;
  S.ppx = S.px; S.ppy = S.py; S.ppz = S.pz;
  S.pqx = 0; S.pqy = 0; S.pqz = 0; S.pqw = 1;
  S.chainTension = 1.0;
  syncRingBasis(S, w);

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
  clearFrictionBuffer(S);
  S.contactPoolCount = 0;
  S._floorPoolCount = 0;
  S._hookPoolCount = 0;
  w.hookStaticValid = false;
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
  const w = S._w;
  S.contactPoolCount = 0;
  S._floorPoolCount = 0;
  S._hookPoolCount = 0;
  S._fcCount = 0;
  S._fcFloorCount = 0;

  const prevHvx = S.hvx;
  const prevHvz = S.hvz;
  const targetHvx = (S.phase === 'MOVE_X' && S.holdX) ? VX_HEAD : 0;
  const targetHvz = (S.phase === 'MOVE_Z' && S.holdZ) ? -VZ_HEAD : 0;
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
    S.hvx = 0; accX = 0;
  }
  if ((rawNextHz <= BOUND_Z_MIN && S.hvz < 0) || (rawNextHz >= BOUND_Z_MAX && S.hvz > 0)) {
    S.hvz = 0; accZ = 0;
  }

  const lowY = getHeadLowY(S);
  const pauseDuration = clamp(S.pauseSec, 0.1, 5.0);
  if (S.phase === 'LAG') {
    S.timer += h;
    if (S.timer >= S.effectiveDelay) { S.phase = 'DOWN'; S.timer = 0; }
  } else if (S.phase === 'DOWN') {
    S.hy -= S.vDown * h;
    if (S.hy <= lowY) { S.hy = lowY; S.phase = 'PAUSE'; S.timer = 0; }
  } else if (S.phase === 'PAUSE') {
    S.timer += h;
    if (S.timer >= pauseDuration) { S.phase = 'UP'; S.timer = 0; }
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

  S.ppx = safePpx; S.ppy = safePpy; S.ppz = safePpz;
  S.pqx = safePqx; S.pqy = safePqy; S.pqz = safePqz; S.pqw = safePqw;
  S.platePrevLift = safePrevLift;
  S.plateTiltX = safePrevTx;
  S.plateTiltZ = safePrevTz;

  const linRate = clamp(S.linDampRate, 0.02, 2.0);
  const angRate = clamp(S.angDampRate, 0.05, 4.0);
  if (w.cH !== h || w.cLinRate !== linRate || w.cAngRate !== angRate) {
    w.cH = h;
    w.cLinRate = linRate;
    w.cAngRate = angRate;
    w.cLinDamp = Math.exp(-linRate * h);
    w.cAngDamp = Math.exp(-angRate * h);
    w.cContRate = -1;
  }
  const linDamp = w.cLinDamp;
  const angDamp = w.cAngDamp;

  const sqrtH = Math.sqrt(h);
  const dvVibX = S.nVib > 0 ? randn(S.rng) * SIGMA_VIB * S.nVib * sqrtH : 0;
  const dvVibZ = S.nVib > 0 ? randn(S.rng) * SIGMA_VIB * S.nVib * sqrtH : 0;
  S.vx = (S.vx + dvVibX) * linDamp;
  S.vy = (S.vy - G * h) * linDamp;
  S.vz = (S.vz + dvVibZ) * linDamp;
  S.wx *= angDamp;
  S.wy *= angDamp;
  S.wz *= angDamp;

  syncRingBasis(S, w);
  const pinDx = S.hx - (S.px + w.vx * R);
  const pinDy = S.hy - (S.py + w.vy * R);
  const pinDz = S.hz - (S.pz + w.vz * R);
  const pinDist = safeSqrt(pinDx * pinDx + pinDy * pinDy + pinDz * pinDz);
  const tensionFactor = clamp((pinDist - (L_CHAIN - 0.25)) / 0.25, 0, 1);
  S.chainTension = tensionFactor;

  const horizLen = Math.sqrt(w.ux * w.ux + w.uz * w.uz);
  const horizFactor = clamp((horizLen - 0.15) / 0.35, 0, 1);
  const yawWeight = tensionFactor * horizFactor;
  if (yawWeight > 0) {
    const yaw = Math.atan2(-w.uz, w.ux);
    const dwTwist = S.nTwist > 0 ? randn(S.rng) * SIGMA_TWIST * S.nTwist * sqrtH : 0;
    const moveTorque = -accX * YAW_MOVE_TORQUE + accZ * YAW_MOVE_TORQUE;
    const swingCouple = ((S.vx - S.hvx) * w.uz + (S.vz - S.hvz) * w.ux) * YAW_SWING_COUPLE;
    S.wy += (-S.yawSpringK * yaw - S.yawDampC * S.wy + moveTorque + swingCouple) * yawWeight * h
      + dwTwist * yawWeight;
  }

  const preVx = S.vx, preVy = S.vy, preVz = S.vz;
  const preWx = S.wx, preWy = S.wy, preWz = S.wz;

  S.px += S.vx * h;
  S.py += S.vy * h;
  S.pz += S.vz * h;
  const hwx = S.wx * h * 0.5, hwy = S.wy * h * 0.5, hwz = S.wz * h * 0.5;
  const qx = S.qx, qy = S.qy, qz = S.qz, qw = S.qw;
  S.qx = qx + (hwx * qw + hwy * qz - hwz * qy);
  S.qy = qy + (hwy * qw + hwz * qx - hwx * qz);
  S.qz = qz + (hwz * qw + hwx * qy - hwy * qx);
  S.qw = qw + (-hwx * qx - hwy * qy - hwz * qz);
  normalizeQuat(S);
  syncRingBasis(S, w);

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
  let prePlateWx = S.plateWx;
  let prePlateWz = S.plateWz;
  S.plateTiltX = clamp(S.plateTiltX + S.plateWx * h, -tiltMax, tiltMax);
  S.plateTiltZ = clamp(S.plateTiltZ + S.plateWz * h, -tiltMax, tiltMax);
  clampPlateTiltToBars(S);
  if (S.plateLift <= 0) {
    S.plateWx = 0; S.plateWz = 0;
    prePlateWx = 0; prePlateWz = 0;
  }

  let frameContacts = 0;

  // 厳密無損失の空中高速パス：プレート静止かつリング最下端がフック上端より確実に上ならチェーン拘束のみ解く
  if (S.plateLift <= 1e-6 && S.plateTiltX === 0 && S.plateTiltZ === 0 && (S.py - R) > AIR_CLEAR_Y) {
    for (let iter = 0; iter < SOLVER_ITERS; iter++) {
      const pinRx = w.vx * R, pinRy = w.vy * R, pinRz = w.vz * R;
      const dx = S.hx - (S.px + pinRx);
      const dy = S.hy - (S.py + pinRy);
      const dz = S.hz - (S.pz + pinRz);
      const distSq = dx * dx + dy * dy + dz * dz;
      if (distSq <= L_CHAIN * L_CHAIN) break;
      const dist = Math.sqrt(distSq);
      const err = dist - L_CHAIN;
      if (err <= 1e-7) break;
      const invD = 1 / dist;
      const nx = dx * invD, ny = dy * invD, nz = dz * invD;
      const wSum = computeGenInvMass(w, pinRx, pinRy, pinRz, nx, ny, nz);
      if (wSum > 1e-9) {
        applyPosImpulse(S, w, pinRx, pinRy, pinRz, nx, ny, nz, err / wSum);
      }
    }
  } else {
    const halfW = PLATE_W * 0.5;
    const halfD = PLATE_D * 0.5;
    const closest = w.closest;
    const tmpL = w.tmpL;
    const tmpN = w.tmpN;
    const hookSegCount = S.hookPts.length - 1;
    const plateRest = clamp(S.plateRestitution, 0, 0.7);
    const hookRest = clamp(S.hookRestitution, 0, 0.7);
    let ringSegValid = false;

    for (let iter = 0; iter < SOLVER_ITERS; iter++) {
      let iterCollision = false;

      // (a) 片側ボールチェーン拘束
      const pinRx = w.vx * R, pinRy = w.vy * R, pinRz = w.vz * R;
      const dx = S.hx - (S.px + pinRx);
      const dy = S.hy - (S.py + pinRy);
      const dz = S.hz - (S.pz + pinRz);
      const distSq = dx * dx + dy * dy + dz * dz;
      let chainErr = 0;
      if (distSq > L_CHAIN * L_CHAIN) {
        const dist = Math.sqrt(distSq);
        chainErr = dist - L_CHAIN;
        const invD = 1 / dist;
        const nx = dx * invD, ny = dy * invD, nz = dz * invD;
        const wSum = computeGenInvMass(w, pinRx, pinRy, pinRz, nx, ny, nz);
        if (wSum > 1e-9) {
          if (applyPosImpulse(S, w, pinRx, pinRy, pinRz, nx, ny, nz, chainErr / wSum)) {
            ringSegValid = false;
          }
        }
      }

      // (b) 32点リング vs プレートOBB ＋ 全域筐体底面 y=0
      const plateActive = S.plateLift > 0.001 || Math.abs(S.plateTiltX) > 1e-4 || Math.abs(S.plateTiltZ) > 1e-4;
      if (!plateActive) {
        const maxRy = R * Math.sqrt(w.uy * w.uy + w.vy * w.vy);
        if (S.py - maxRy < rRing) {
          for (let i = 0; i < N_RING_FLOOR; i++) {
            const c = floorCos[i], s = floorSin[i];
            const ry = w.uy * c + w.vy * s;
            const pen = -(S.py + ry - rRing);
            if (pen > 0) {
              const rx = w.ux * c + w.vx * s;
              const rz = w.uz * c + w.vz * s;
              const wRing = computeGenInvMass(w, rx, ry, rz, 0, 1, 0);
              if (wRing > 1e-9) {
                const lam = pen / wRing;
                if (applyPosImpulse(S, w, rx, ry, rz, 0, 1, 0, lam)) ringSegValid = false;
                recordContact(S, w, i, rx, ry, rz, 0, 0, 0, 0, 1, 0, lam, S.plateFriction, plateRest, 0, false);
                iterCollision = true;
                if (iter === SOLVER_ITERS - 1) {
                  frameContacts++;
                  if (S._floorPoolCount < FLOOR_CONTACT_CAP && S.contactPoolCount < CONTACT_POOL_CAP) {
                    S.contactPoolX[S.contactPoolCount] = S.px + rx;
                    S.contactPoolY[S.contactPoolCount] = 0;
                    S.contactPoolZ[S.contactPoolCount] = S.pz + rz;
                    S.contactPoolIsHook[S.contactPoolCount] = 0;
                    S.contactPoolCount++;
                    S._floorPoolCount++;
                  }
                }
              }
            }
          }
        }
      } else if (S.py - R - rRing < S.plateLift + 3.5) {
        const cTx = Math.cos(S.plateTiltX);
        const sTx = Math.sin(S.plateTiltX);
        for (let i = 0; i < N_RING_FLOOR; i++) {
          const c = floorCos[i], s = floorSin[i];
          let rx = w.ux * c + w.vx * s;
          let ry = w.uy * c + w.vy * s;
          let rz = w.uz * c + w.vz * s;
          let wx = S.px + rx, wy = S.py + ry, wz = S.pz + rz;
          let hitThisPoint = false;

          plateWorldToLocal(wx, wy, wz, S.plateTiltX, S.plateTiltZ, S.plateLift, tmpL);
          const lx = tmpL[0], ly = tmpL[1], lz = tmpL[2];
          const cxB = clamp(lx, -halfW, halfW);
          const cyB = clamp(ly, -PLATE_H, 0.0);
          const czB = clamp(lz, -halfD, halfD);
          const dlx = lx - cxB, dly = ly - cyB, dlz = lz - czB;
          const dSq = dlx * dlx + dly * dly + dlz * dlz;
          if (dSq < rRing * rRing) {
            let lnx, lny, lnz, pen;
            if (dSq > 1e-10) {
              const d = Math.sqrt(dSq);
              lnx = dlx / d; lny = dly / d; lnz = dlz / d;
              pen = rRing - d;
            } else {
              const dTop = -ly, dBot = ly + PLATE_H;
              const dR = halfW - lx, dL = lx + halfW;
              const dF = halfD - lz, dB = lz + halfD;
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
            const wRing = computeGenInvMass(w, rx, ry, rz, nx, ny, nz);
            const canMovePlate = S.plateLift > 0.001 || -ny > 0;
            const prx = wx - nx * rRing;
            const pry = (wy - ny * rRing) - S.plateLift;
            const prz = wz - nz * rRing;
            const jxY = -prz, jxZ = pry;
            const jzX = -sTx * prz - cTx * pry, jzY = cTx * prx, jzZ = sTx * prx;
            const ptqx = -(ny * jxY + nz * jxZ);
            const ptqz = -(nx * jzX + ny * jzY + nz * jzZ);
            const wPlate = canMovePlate
              ? (INV_M_PLATE * (ny * ny) + ptqx * ptqx * PLATE_INV_IX + ptqz * ptqz * PLATE_INV_IZ)
              : 0;
            const wSum = wRing + wPlate;
            if (wSum > 1e-9) {
              const lam = pen / wSum;
              if (applyPosImpulse(S, w, rx, ry, rz, nx, ny, nz, lam)) ringSegValid = false;
              if (canMovePlate) {
                S.plateLift = clamp(S.plateLift + (-ny) * lam * INV_M_PLATE, 0, MAX_PLATE_LIFT);
                S.plateTiltX = clamp(S.plateTiltX + ptqx * lam * PLATE_INV_IX, -tiltMax, tiltMax);
                S.plateTiltZ = clamp(S.plateTiltZ + ptqz * lam * PLATE_INV_IZ, -tiltMax, tiltMax);
                clampPlateTiltToBars(S);
              }
              recordContact(
                S, w, 100 + i, rx, ry, rz, prx, pry, prz,
                nx, ny, nz, lam, S.plateFriction, plateRest, canMovePlate ? 1 : 0, false
              );
              hitThisPoint = true;
              iterCollision = true;
            }
          }

          if (hitThisPoint) {
            rx = w.ux * c + w.vx * s;
            ry = w.uy * c + w.vy * s;
            rz = w.uz * c + w.vz * s;
            wx = S.px + rx; wy = S.py + ry; wz = S.pz + rz;
          }
          const penFloor = -(wy - rRing);
          if (penFloor > 0) {
            const wRing = computeGenInvMass(w, rx, ry, rz, 0, 1, 0);
            if (wRing > 1e-9) {
              const lam = penFloor / wRing;
              if (applyPosImpulse(S, w, rx, ry, rz, 0, 1, 0, lam)) ringSegValid = false;
              recordContact(S, w, 200 + i, rx, ry, rz, 0, 0, 0, 0, 1, 0, lam, S.plateFriction, plateRest, 0, false);
              hitThisPoint = true;
              iterCollision = true;
            }
          }

          if (hitThisPoint && iter === SOLVER_ITERS - 1) {
            frameContacts++;
            if (S._floorPoolCount < FLOOR_CONTACT_CAP && S.contactPoolCount < CONTACT_POOL_CAP) {
              S.contactPoolX[S.contactPoolCount] = wx;
              S.contactPoolY[S.contactPoolCount] = Math.max(0, wy - rRing);
              S.contactPoolZ[S.contactPoolCount] = wz;
              S.contactPoolIsHook[S.contactPoolCount] = 0;
              S.contactPoolCount++;
              S._floorPoolCount++;
            }
          }
        }
      }

      // (c) 24分割リングカプセル vs 7分割 HOOK_PTS（厳密AABBブロードフェーズ付き）
      const isHookStatic = S.plateLift <= 1e-6 && S.plateTiltX === 0 && S.plateTiltZ === 0;
      updateHookWorld(S, w, isHookStatic);

      if (
        S.px + R >= w.hookMinX && S.px - R <= w.hookMaxX &&
        S.py + R >= w.hookMinY && S.py - R <= w.hookMaxY &&
        S.pz + R >= w.hookMinZ && S.pz - R <= w.hookMaxZ
      ) {
        if (!ringSegValid) {
          updateRingSegWorld(S, w);
          ringSegValid = true;
        }
        const swx = w.segWorldX, swy = w.segWorldY, swz = w.segWorldZ;
        const hwxA = w.hookWorldX, hwyA = w.hookWorldY, hwzA = w.hookWorldZ;
        const hMinX = w.hookSegMinX, hMaxX = w.hookSegMaxX;
        const hMinY = w.hookSegMinY, hMaxY = w.hookSegMaxY;
        const hMinZ = w.hookSegMinZ, hMaxZ = w.hookSegMaxZ;

        for (let i = 0; i < N_RING_SEG; i++) {
          const i2 = (i + 1) % N_RING_SEG;
          let p1x = swx[i], p1y = swy[i], p1z = swz[i];
          let q1x = swx[i2], q1y = swy[i2], q1z = swz[i2];

          let sMinX = p1x < q1x ? p1x : q1x, sMaxX = p1x > q1x ? p1x : q1x;
          if (sMaxX < w.hookMinX || sMinX > w.hookMaxX) continue;
          let sMinY = p1y < q1y ? p1y : q1y, sMaxY = p1y > q1y ? p1y : q1y;
          if (sMaxY < w.hookMinY || sMinY > w.hookMaxY) continue;
          let sMinZ = p1z < q1z ? p1z : q1z, sMaxZ = p1z > q1z ? p1z : q1z;
          if (sMaxZ < w.hookMinZ || sMinZ > w.hookMaxZ) continue;

          let segDirty = false;
          for (let j = 0; j < hookSegCount; j++) {
            if (sMaxX < hMinX[j] || sMinX > hMaxX[j]) continue;
            if (sMaxY < hMinY[j] || sMinY > hMaxY[j]) continue;
            if (sMaxZ < hMinZ[j] || sMinZ > hMaxZ[j]) continue;

            const p2x = hwxA[j], p2y = hwyA[j], p2z = hwzA[j];
            const q2x = hwxA[j + 1], q2y = hwyA[j + 1], q2z = hwzA[j + 1];

            segSegClosest(p1x, p1y, p1z, q1x, q1y, q1z, p2x, p2y, p2z, q2x, q2y, q2z, closest);
            const cAx = closest[0], cAy = closest[1], cAz = closest[2];
            const cBx = closest[3], cBy = closest[4], cBz = closest[5];
            const dfx = cAx - cBx, dfy = cAy - cBy, dfz = cAz - cBz;
            const dSq = dfx * dfx + dfy * dfy + dfz * dfz;
            if (dSq < MIN_SEP_SQ) {
              const d = safeSqrt(dSq);
              const nx = d > 1e-6 ? dfx / d : 0;
              const ny = d > 1e-6 ? dfy / d : 1;
              const nz = d > 1e-6 ? dfz / d : 0;
              const pen = MIN_SEP - d;
              const rx = cAx - S.px, ry = cAy - S.py, rz = cAz - S.pz;
              const wRing = computeGenInvMass(w, rx, ry, rz, nx, ny, nz);
              const canLift = (-ny > 0 || S.plateLift > 0.001);
              const prx = cBx, pry = cBy - S.plateLift, prz = cBz;
              const cTx = Math.cos(S.plateTiltX);
              const sTx = Math.sin(S.plateTiltX);
              const jxY = -prz, jxZ = pry;
              const jzX = -sTx * prz - cTx * pry, jzY = cTx * prx, jzZ = sTx * prx;
              const ptqx = -(ny * jxY + nz * jxZ);
              const ptqz = -(nx * jzX + ny * jzY + nz * jzZ);
              const wPlate = canLift
                ? (INV_M_PLATE * (ny * ny) + ptqx * ptqx * PLATE_INV_IX + ptqz * ptqz * PLATE_INV_IZ)
                : 0;
              const wSum = wRing + wPlate;
              if (wSum > 1e-9) {
                const lam = pen / wSum;
                const moved = applyPosImpulse(S, w, rx, ry, rz, nx, ny, nz, lam);
                if (canLift) {
                  S.plateLift = clamp(S.plateLift + (-ny) * lam * INV_M_PLATE, 0, MAX_PLATE_LIFT);
                  S.plateTiltX = clamp(S.plateTiltX + ptqx * lam * PLATE_INV_IX, -tiltMax, tiltMax);
                  S.plateTiltZ = clamp(S.plateTiltZ + ptqz * lam * PLATE_INV_IZ, -tiltMax, tiltMax);
                  clampPlateTiltToBars(S);
                  updateHookWorld(S, w, false);
                }
                recordContact(
                  S, w, 1000 + i * 16 + j,
                  rx, ry, rz, prx, pry, prz,
                  nx, ny, nz, lam, S.hookFriction, hookRest,
                  canLift ? 1 : 0, true
                );
                iterCollision = true;
                if (moved) {
                  const c1 = segCos[i], s1 = segSin[i];
                  p1x = S.px + w.ux * c1 + w.vx * s1;
                  p1y = S.py + w.uy * c1 + w.vy * s1;
                  p1z = S.pz + w.uz * c1 + w.vz * s1;
                  swx[i] = p1x; swy[i] = p1y; swz[i] = p1z;
                  const c2 = segCos[i2], s2 = segSin[i2];
                  q1x = S.px + w.ux * c2 + w.vx * s2;
                  q1y = S.py + w.uy * c2 + w.vy * s2;
                  q1z = S.pz + w.uz * c2 + w.vz * s2;
                  swx[i2] = q1x; swy[i2] = q1y; swz[i2] = q1z;
                  sMinX = p1x < q1x ? p1x : q1x; sMaxX = p1x > q1x ? p1x : q1x;
                  sMinY = p1y < q1y ? p1y : q1y; sMaxY = p1y > q1y ? p1y : q1y;
                  sMinZ = p1z < q1z ? p1z : q1z; sMaxZ = p1z > q1z ? p1z : q1z;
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
          if (segDirty) updateRingSegWorld(S, w);
        }
      }

      if (!iterCollision && chainErr <= 1e-6) {
        break;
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
  if (dqw < 0) { dqx = -dqx; dqy = -dqy; dqz = -dqz; }
  S.wx = (2 * dqx) / h;
  S.wy = (2 * dqy) / h;
  S.wz = (2 * dqz) / h;

  clampPlateTiltToBars(S);
  S.plateVel = (S.plateLift - S.platePrevLift) / h;
  S.plateWx = (S.plateTiltX - safePrevTx) / h;
  S.plateWz = (S.plateTiltZ - safePrevTz) / h;
  if (!Number.isFinite(S.plateLift) || !Number.isFinite(S.plateVel)) {
    S.plateLift = safePrevLift; S.plateVel = 0;
  }
  if (!Number.isFinite(S.plateTiltX) || !Number.isFinite(S.plateWx)) {
    S.plateTiltX = safePrevTx; S.plateWx = 0;
  }
  if (!Number.isFinite(S.plateTiltZ) || !Number.isFinite(S.plateWz)) {
    S.plateTiltZ = safePrevTz; S.plateWz = 0;
  }

  if (S._fcCount > 0) {
    const cxP = Math.cos(S.plateTiltX);
    const sxP = Math.sin(S.plateTiltX);
    for (let k = 0; k < S._fcCount; k++) {
      const canPlate = S._fcCanPlate[k] === 1;
      applyVelRestitution(
        S, w,
        S._fcRx[k], S._fcRy[k], S._fcRz[k],
        w.fcPrx[k], w.fcPry[k], w.fcPrz[k],
        S._fcNx[k], S._fcNy[k], S._fcNz[k],
        S._fcRest[k], canPlate, cxP, sxP,
        preVx, preVy, preVz, preWx, preWy, preWz,
        prePlateVel, prePlateWx, prePlateWz
      );
      applyVelFriction(
        S, w,
        S._fcRx[k], S._fcRy[k], S._fcRz[k],
        w.fcPrx[k], w.fcPry[k], w.fcPrz[k],
        S._fcNx[k], S._fcNy[k], S._fcNz[k],
        S._fcMu[k], S._fcLam[k], h,
        canPlate, cxP, sxP
      );
    }
  }

  S.plateWx = clamp(S.plateWx, -MAX_PLATE_OMEGA, MAX_PLATE_OMEGA);
  S.plateWz = clamp(S.plateWz, -MAX_PLATE_OMEGA, MAX_PLATE_OMEGA);

  if (S.plateLift <= 0) {
    S.plateLift = 0;
    if (S.plateVel < 0) S.plateVel = 0;
    S.plateTiltX = 0; S.plateTiltZ = 0;
    S.plateWx = 0; S.plateWz = 0;
  } else if (S.plateLift >= MAX_PLATE_LIFT) {
    S.plateLift = MAX_PLATE_LIFT;
    if (S.plateVel > 0) S.plateVel = 0;
  }
  if (S.plateLift > S.maxLift) S.maxLift = S.plateLift;

  if (frameContacts > 0) {
    const cRate = clamp(S.contactDampRate, 0, 12);
    if (w.cContRate !== cRate) {
      w.cContRate = cRate;
      w.cContDamp = Math.exp(-cRate * h);
    }
    const cd = w.cContDamp;
    S.vx *= cd; S.vy *= cd; S.vz *= cd;
  }

  const vSq = S.vx * S.vx + S.vy * S.vy + S.vz * S.vz;
  if (vSq > MAX_RING_VEL * MAX_RING_VEL) {
    const s = MAX_RING_VEL / Math.sqrt(vSq);
    S.vx *= s; S.vy *= s; S.vz *= s;
  }
  const wSq = S.wx * S.wx + S.wy * S.wy + S.wz * S.wz;
  if (wSq > MAX_RING_OMEGA * MAX_RING_OMEGA) {
    const s = MAX_RING_OMEGA / Math.sqrt(wSq);
    S.wx *= s; S.wy *= s; S.wz *= s;
  }

  const ringOk = Number.isFinite(S.px) && Number.isFinite(S.py) && Number.isFinite(S.pz)
    && Number.isFinite(S.qx) && Number.isFinite(S.qy) && Number.isFinite(S.qz) && Number.isFinite(S.qw)
    && Number.isFinite(S.vx) && Number.isFinite(S.vy) && Number.isFinite(S.vz)
    && Number.isFinite(S.wx) && Number.isFinite(S.wy) && Number.isFinite(S.wz);

  if (!ringOk) {
    S.px = safePpx; S.py = safePpy; S.pz = safePpz;
    S.qx = safePqx; S.qy = safePqy; S.qz = safePqz; S.qw = safePqw;
    S.vx = 0; S.vy = 0; S.vz = 0;
    S.wx = 0; S.wy = 0; S.wz = 0;
    normalizeQuat(S);
    syncRingBasis(S, w);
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