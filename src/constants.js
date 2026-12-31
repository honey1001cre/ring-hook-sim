// 共有物理定数・HOOK_PTS（視覚と衝突の単一ソース）・数値/幾何ユーティリティ (v5.0)

export const APP_VERSION = 'v5.0';

export const G = 980.0;                 // cm/s^2
export const R = 5.0;                   // Oリング平均半径 (D = 10 cm)
export const rRing = 0.25;              // リング線半径 (線径 5.0 mm：実機標準金属リング)
export const rHook = 0.22;              // 真鍮フック線半径 (線径 4.4 mm)
export const L_CHAIN = 20.0;            // ボールチェーン長 (有効長~25cm -> T ≈ 1.03s)
export const CHAIN_BEAD_COUNT = 22;     // ボールチェーン可視化粒数

export const N_RING_FLOOR = 32;         // 床衝突サンプル数
export const N_RING_SEG = 24;           // フック衝突用リングカプセル分割数
export const FIXED_HZ = 480;            // 固定物理周波数 (Hz)
export const FIXED_DT = 1.0 / FIXED_HZ; // 厳密固定サブステップ幅 (s)
export const MAX_STEPS_PER_FRAME = 18;  // 30fps相当でも取りこぼさない上限サブステップ数
export const SOLVER_ITERS = 4;          // 4反復/サブステップ

export const M_RING = 1.0;
export const INV_M_RING = 1.0 / M_RING;
export const M_PLATE = 3.0;
export const INV_M_PLATE = 1.0 / M_PLATE;
export const INV_IX = 1.0 / (0.5 * M_RING * R * R);
export const INV_IY = 1.0 / (0.5 * M_RING * R * R);
export const INV_IZ = 1.0 / (M_RING * R * R);

export const PLATE_W = 36.0;
export const PLATE_H = 0.9;
export const PLATE_D = 28.0;

// プレート3-DOF傾き定数（吊り下げ景品＋プラチェーン含む等価慣性）
export const PLATE_INV_IX = 1.0 / (M_PLATE * 55.0);
export const PLATE_INV_IZ = 1.0 / (M_PLATE * 65.0);
export const PLATE_TILT_MAX = 0.40;     // 最大傾き角 (rad ≈ 23°)
export const PLATE_TILT_K = 28.0;       // 浮上中の復元剛性
export const PLATE_FLOOR_TILT_K = 160.0;// 着床時の水平復元剛性
export const PLATE_TILT_DAMP = 4.5;     // 傾き減衰
export const PLATE_PIVOT_Y = -2.5;      // 景品込み等価重心オフセット (cm)

export const VX_HEAD = 12.0;
export const VZ_HEAD = 11.0;
export const VY_UP = 9.5;
export const BOUND_X_MIN = -30.0;
export const BOUND_X_MAX = 26.0;
export const BOUND_Z_MIN = -22.0;
export const BOUND_Z_MAX = 26.0;
export const GANTRY_Y = 62.0;

export const WIN_LIFT_CM = 4.5;
export const WIN_HOLD_SEC = 0.25;       // 瞬間跳ね上げ抜けを排除する連続保持時間 (s)
export const MAX_PLATE_LIFT = 18.0;
export const CONTACT_POOL_CAP = 20;
export const HOOK_CONTACT_CAP = 10;
export const FLOOR_CONTACT_CAP = 10;

export const MAX_POS_ROT_STEP = 0.045;  // 1回あたりの最大回転補正 (rad)
export const MAX_RING_VEL = 135.0;      // 最大並進速度 (cm/s)
export const MAX_RING_OMEGA = 10.0;     // 最大角速度 (rad/s)
export const MAX_FRIC_CONTACTS = 96;    // 速度レベル摩擦・反発バッファ上限（床48＋フック48）

// ベース「？」フック座標（左 -X が開口部、右 +X が閉じた背中側、高さ ~2.8 cm）
export const HOOK_PTS_BASE = Object.freeze([
  Object.freeze([0.00, 0.00, 0.00]),
  Object.freeze([0.00, 0.80, 0.00]),
  Object.freeze([0.52, 1.22, 0.00]),
  Object.freeze([0.86, 1.82, 0.00]),
  Object.freeze([0.64, 2.48, 0.00]),
  Object.freeze([0.00, 2.80, 0.00]),
  Object.freeze([-0.72, 2.52, 0.00]),
  Object.freeze([-1.02, 1.98, 0.00])
]);

export const HOOK_TOP_Y = 2.80;

export const PHASE_JP = Object.freeze({
  IDLE: '待機中',
  MOVE_X: '① 横移動中',
  WAIT_Z: '② 待機中',
  MOVE_Z: '② 奥移動中',
  LAG: 'ラグ待機',
  DOWN: '下降中',
  PAUSE: '接地',
  UP: '上昇中',
  RESULT: '終了'
});

export function clamp(v, lo, hi) {
  return Number.isFinite(v) ? (v < lo ? lo : (v > hi ? hi : v)) : lo;
}

export function safeSqrt(x) {
  return x > 0 && Number.isFinite(x) ? Math.sqrt(x) : 0;
}

export function safeAcos(x) {
  return Math.acos(clamp(x, -1, 1));
}

// 決定論シード付きPRNG（Mulberry32）
export function createRng(seed = 123456789) {
  let a = (seed >>> 0) || 1;
  return function nextRandom() {
    a = (a + 0x6D2B79F5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export function randn(rng = Math.random) {
  const r1 = clamp(rng(), 0, 1);
  const r2 = clamp(rng(), 0, 1);
  const u = Math.max(1e-12, 1.0 - r1);
  return Math.sqrt(-2.0 * Math.log(u)) * Math.cos(2.0 * Math.PI * r2);
}

export function computeHookPts(mouthScale, out) {
  const s = clamp(mouthScale, 0.8, 1.5);
  const target = out || HOOK_PTS_BASE.map(p => [p[0], p[1], p[2]]);
  for (let i = 0; i < HOOK_PTS_BASE.length; i++) {
    target[i][0] = HOOK_PTS_BASE[i][0];
    target[i][1] = HOOK_PTS_BASE[i][1];
    target[i][2] = HOOK_PTS_BASE[i][2];
  }
  target[6][0] = -0.72 * (0.85 + 0.15 * s);
  target[7][0] = -1.02 * (0.82 + 0.18 * s);
  target[7][1] = 1.98 + (s - 1.0) * 0.42;
  return target;
}

// 純スカラー クォータニオン回転
export function qRot(vx, vy, vz, qx, qy, qz, qw, out) {
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  out[0] = vx + qw * tx + (qy * tz - qz * ty);
  out[1] = vy + qw * ty + (qz * tx - qx * tz);
  out[2] = vz + qw * tz + (qx * ty - qy * tx);
}

export function qRotConj(vx, vy, vz, qx, qy, qz, qw, out) {
  const tx = 2 * (-qy * vz + qz * vy);
  const ty = 2 * (-qz * vx + qx * vz);
  const tz = 2 * (-qx * vy + qy * vx);
  out[0] = vx + qw * tx + (-qy * tz + qz * ty);
  out[1] = vy + qw * ty + (-qz * tx + qx * tz);
  out[2] = vz + qw * tz + (-qx * ty + qy * tx);
}

// プレート座標変換（Euler XYZ: Rx(tx) * Rz(tz), 原点=(0, lift, 0)）
export function plateLocalToWorld(lx, ly, lz, tx, tz, lift, out) {
  const cz = Math.cos(tz);
  const sz = Math.sin(tz);
  const cx = Math.cos(tx);
  const sx = Math.sin(tx);
  const x1 = lx * cz - ly * sz;
  const y1 = lx * sz + ly * cz;
  out[0] = x1;
  out[1] = lift + y1 * cx - lz * sx;
  out[2] = y1 * sx + lz * cx;
}

export function plateWorldToLocal(wx, wy, wz, tx, tz, lift, out) {
  const cz = Math.cos(tz);
  const sz = Math.sin(tz);
  const cx = Math.cos(tx);
  const sx = Math.sin(tx);
  const dy = wy - lift;
  const y1 = dy * cx + wz * sx;
  const z1 = -dy * sx + wz * cx;
  out[0] = wx * cz + y1 * sz;
  out[1] = -wx * sz + y1 * cz;
  out[2] = z1;
}

export function plateVecLocalToWorld(lx, ly, lz, tx, tz, out) {
  const cz = Math.cos(tz);
  const sz = Math.sin(tz);
  const cx = Math.cos(tx);
  const sx = Math.sin(tx);
  const x1 = lx * cz - ly * sz;
  const y1 = lx * sz + ly * cz;
  out[0] = x1;
  out[1] = y1 * cx - lz * sx;
  out[2] = y1 * sx + lz * cx;
}

// 純スカラー 3D線分対線分 最短距離（out = [cAx, cAy, cAz, cBx, cBy, cBz]）
export function segSegClosest(
  p1x, p1y, p1z, q1x, q1y, q1z,
  p2x, p2y, p2z, q2x, q2y, q2z,
  out
) {
  const d1x = q1x - p1x, d1y = q1y - p1y, d1z = q1z - p1z;
  const d2x = q2x - p2x, d2y = q2y - p2y, d2z = q2z - p2z;
  const rx = p1x - p2x, ry = p1y - p2y, rz = p1z - p2z;
  const a = d1x * d1x + d1y * d1y + d1z * d1z;
  const e = d2x * d2x + d2y * d2y + d2z * d2z;
  const f = d2x * rx + d2y * ry + d2z * rz;
  let s = 0;
  let t = 0;

  if (a <= 1e-8 && e <= 1e-8) {
    s = 0;
    t = 0;
  } else if (a <= 1e-8) {
    s = 0;
    t = clamp(f / e, 0, 1);
  } else {
    const c = d1x * rx + d1y * ry + d1z * rz;
    if (e <= 1e-8) {
      t = 0;
      s = clamp(-c / a, 0, 1);
    } else {
      const b = d1x * d2x + d1y * d2y + d1z * d2z;
      const denom = a * e - b * b;
      if (denom > 1e-8) s = clamp((b * f - c * e) / denom, 0, 1);
      else s = 0;
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = clamp(-c / a, 0, 1);
      } else if (t > 1) {
        t = 1;
        s = clamp((b - c) / a, 0, 1);
      }
    }
  }

  out[0] = p1x + d1x * s;
  out[1] = p1y + d1y * s;
  out[2] = p1z + d1z * s;
  out[3] = p2x + d2x * t;
  out[4] = p2y + d2y * t;
  out[5] = p2z + d2z * t;
}

// 事前計算リング座標（読み取り専用）
export const floorCos = new Float64Array(N_RING_FLOOR);
export const floorSin = new Float64Array(N_RING_FLOOR);
for (let i = 0; i < N_RING_FLOOR; i++) {
  const a = (2 * Math.PI * i) / N_RING_FLOOR;
  floorCos[i] = Math.cos(a) * R;
  floorSin[i] = Math.sin(a) * R;
}

export const segCos = new Float64Array(N_RING_SEG);
export const segSin = new Float64Array(N_RING_SEG);
for (let i = 0; i < N_RING_SEG; i++) {
  const a = (2 * Math.PI * i) / N_RING_SEG;
  segCos[i] = Math.cos(a) * R;
  segSin[i] = Math.sin(a) * R;
}