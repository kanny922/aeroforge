/**
 * 四元数工具（自写，零依赖）。
 * 物理含义：姿态 q = (w,x,y,z)，Hamilton 约定，表示 body→NED 旋转。
 * 关键公式：q̇ = ½ q ⊗ (0,ω)；v' = q ⊗ (0,v) ⊗ q*。
 * 参考：Mahony et al. 2012（IEEE RAM）；宪法第 6 条：每步归一化，禁止欧拉角积分。
 */

import type { Vec3 } from './vec3.js';
import { add, cross, scale } from './vec3.js';
import type { Mat3 } from './mat3.js';

export interface Quaternion {
  readonly w: number;
  readonly x: number;
  readonly y: number;
  readonly z: number;
}

export const IDENTITY_QUATERNION: Quaternion = { w: 1, x: 0, y: 0, z: 0 };

export function norm(q: Quaternion): number {
  return Math.sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}

export function normalize(q: Quaternion): Quaternion {
  const n = norm(q);
  if (n === 0) return IDENTITY_QUATERNION;
  return { w: q.w / n, x: q.x / n, y: q.y / n, z: q.z / n };
}

export function conjugate(q: Quaternion): Quaternion {
  return { w: q.w, x: -q.x, y: -q.y, z: -q.z };
}

/** Hamilton 乘法 a ⊗ b */
export function multiply(a: Quaternion, b: Quaternion): Quaternion {
  return {
    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
  };
}

/** 绕单位轴 axis 旋转 angle 弧度 */
export function fromAxisAngle(axis: Vec3, angle: number): Quaternion {
  const half = angle / 2;
  const s = Math.sin(half);
  return { w: Math.cos(half), x: axis.x * s, y: axis.y * s, z: axis.z * s };
}

/** 用 q 旋转三维向量：v' = v + 2w(qv×v) + 2 qv×(qv×v) */
export function rotateVector(q: Quaternion, v: Vec3): Vec3 {
  const qv: Vec3 = { x: q.x, y: q.y, z: q.z };
  const t = scale(cross(qv, v), 2);
  return add(add(v, scale(t, q.w)), cross(qv, t));
}

/** body→NED 旋转矩阵，与 spec.md §5.2 的 R(q) 一致 */
export function toRotationMatrix(q: Quaternion): Mat3 {
  const { w, x, y, z } = q;
  return [
    1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
    2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
    2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
  ];
}

/**
 * 从旋转矩阵构造四元数（Shepperd 方法：取最大分量分支，数值稳定）。
 * 输入须为合法旋转矩阵；四元数符号约定（w≥0 分支）不保证连续，
 * 逐点构造轨迹时由调用方按最近邻符号对齐。
 */
export function fromRotationMatrix(m: Mat3): Quaternion {
  const trace = m[0] + m[4] + m[8];
  let q: Quaternion;
  if (trace > 0) {
    const s = Math.sqrt(trace + 1) * 2;
    q = { w: 0.25 * s, x: (m[7] - m[5]) / s, y: (m[2] - m[6]) / s, z: (m[3] - m[1]) / s };
  } else if (m[0] > m[4] && m[0] > m[8]) {
    const s = Math.sqrt(1 + m[0] - m[4] - m[8]) * 2;
    q = { w: (m[7] - m[5]) / s, x: 0.25 * s, y: (m[1] + m[3]) / s, z: (m[2] + m[6]) / s };
  } else if (m[4] > m[8]) {
    const s = Math.sqrt(1 + m[4] - m[0] - m[8]) * 2;
    q = { w: (m[2] - m[6]) / s, x: (m[1] + m[3]) / s, y: 0.25 * s, z: (m[5] + m[7]) / s };
  } else {
    const s = Math.sqrt(1 + m[8] - m[0] - m[4]) * 2;
    q = { w: (m[3] - m[1]) / s, x: (m[2] + m[6]) / s, y: (m[5] + m[7]) / s, z: 0.25 * s };
  }
  return normalize(q);
}

/**
 * 从欧拉角构造（仅用于初始化/显示，绝不用于积分）。
 * NED 航空序 ZYX：R = Rz(yaw)·Ry(pitch)·Rx(roll)，角度弧度。
 */
export function fromEuler(roll: number, pitch: number, yaw: number): Quaternion {
  const cr = Math.cos(roll / 2), sr = Math.sin(roll / 2);
  const cp = Math.cos(pitch / 2), sp = Math.sin(pitch / 2);
  const cy = Math.cos(yaw / 2), sy = Math.sin(yaw / 2);
  return {
    w: cr * cp * cy + sr * sp * sy,
    x: sr * cp * cy - cr * sp * sy,
    y: cr * sp * cy + sr * cp * sy,
    z: cr * cp * sy - sr * sp * cy,
  };
}

/** 姿态积分：q' = normalize(q + dt·½ q⊗(0,omega))，omega 为机体系角速率 */
export function integrate(q: Quaternion, omega: Vec3, dt: number): Quaternion {
  const derivative = multiply(q, { w: 0, x: omega.x, y: omega.y, z: omega.z });
  return normalize({
    w: q.w + 0.5 * dt * derivative.w,
    x: q.x + 0.5 * dt * derivative.x,
    y: q.y + 0.5 * dt * derivative.y,
    z: q.z + 0.5 * dt * derivative.z,
  });
}

/** 球面线性插值（渲染插值用，只读）；处理反极性对径点 */
export function slerp(a: Quaternion, b: Quaternion, t: number): Quaternion {
  let cosHalf = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
  let target = b;
  if (cosHalf < 0) {
    target = { w: -b.w, x: -b.x, y: -b.y, z: -b.z };
    cosHalf = -cosHalf;
  }
  if (cosHalf > 0.9995) {
    return normalize({
      w: a.w + (target.w - a.w) * t,
      x: a.x + (target.x - a.x) * t,
      y: a.y + (target.y - a.y) * t,
      z: a.z + (target.z - a.z) * t,
    });
  }
  const halfAngle = Math.acos(cosHalf);
  const sinHalf = Math.sin(halfAngle);
  const wa = Math.sin((1 - t) * halfAngle) / sinHalf;
  const wb = Math.sin(t * halfAngle) / sinHalf;
  return {
    w: wa * a.w + wb * target.w,
    x: wa * a.x + wb * target.x,
    y: wa * a.y + wb * target.y,
    z: wa * a.z + wb * target.z,
  };
}

/** 供积分器内部使用：q + s·dq（未归一化） */
export function addScaledQuat(q: Quaternion, dq: Quaternion, s: number): Quaternion {
  return { w: q.w + s * dq.w, x: q.x + s * dq.x, y: q.y + s * dq.y, z: q.z + s * dq.z };
}