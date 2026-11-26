/**
 * 姿态工具（cascade/SE3 共用）。
 * 物理含义：由期望净加速度 a_cmd 反解期望姿态（yaw 解耦，先定 yaw 再解 tilt）。
 * 关键公式：m·p̈ = −T·b3 + m·g_NED ⇒ b3_d = normalize(g_NED − a_cmd)，
 * 悬停时 b3_d = (0,0,1)（body z 向下，推力沿 −b3 向上）；
 * b1_d = normalize(f − (f·b3_d)b3_d)，f = (cosψ, sinψ, 0)（机头贴航向且 ⊥ b3），
 * b2_d = b3_d × b1_d；R = [b1 b2 b3]（列向量），行按列拼装后经 Shepperd 法转四元数。
 * 参考：Mellinger & Kumar 2011（最小倾角期望姿态）；quat.ts fromRotationMatrix。
 */

import { mat3, quat, vec3, type Quaternion, type Vec3 } from '@aeroforge/sim-core';

/** NED 重力向量（z 向下为正） */
export const GRAVITY_NED: Vec3 = { x: 0, y: 0, z: 9.80665 };

/** |g − a_cmd| 低于该阈值视为悬停（避免 normalize 零向量） */
const HOVER_ACCELERATION_THRESHOLD = 0.5;

/** 由期望净加速度与偏航构造期望姿态（body→NED） */
export function desiredAttitude(accelerationCommand: Vec3, yaw: number): Quaternion {
  const b3 = vec3.subtract(GRAVITY_NED, accelerationCommand);
  if (vec3.length(b3) < HOVER_ACCELERATION_THRESHOLD) return quat.fromEuler(0, 0, yaw);
  const b3Unit = vec3.normalize(b3);
  const forward = vec3.vec3(Math.cos(yaw), Math.sin(yaw), 0);
  const b1 = vec3.normalize(vec3.subtract(forward, vec3.scale(b3Unit, vec3.dot(forward, b3Unit))));
  const b2 = vec3.cross(b3Unit, b1);
  const rotation = mat3.fromRows(
    vec3.vec3(b1.x, b2.x, b3Unit.x),
    vec3.vec3(b1.y, b2.y, b3Unit.y),
    vec3.vec3(b1.z, b2.z, b3Unit.z),
  );
  return quat.fromRotationMatrix(rotation);
}

/**
 * 姿态误差旋转向量（机体系，方向 = actual → desired）：
 * q_err = conj(q_act) ⊗ q_des，δθ = 2·qv·sign(w)。
 * 控制器以 +δθ 为消除误差所需旋转（ω_cmd = ωn·δθ 或 LQR −K·δθ 反馈），
 * 符号约定：机头下压（+x 加速）对应绕 −y 正转（Hamilton/NED 右手系）。
 */
export function attitudeErrorVector(desired: Quaternion, actual: Quaternion): Vec3 {
  const error = quat.multiply(quat.conjugate(actual), desired);
  const sign = error.w >= 0 ? 1 : -1;
  return vec3.vec3(sign * 2 * error.x, sign * 2 * error.y, sign * 2 * error.z);
}

/** 逐轴限幅（力矩/角速率等） */
export function clampComponents(value: Vec3, limit: number): Vec3 {
  const clamp = (component: number): number => Math.max(-limit, Math.min(limit, component));
  return vec3.vec3(clamp(value.x), clamp(value.y), clamp(value.z));
}

/** 期望净加速度对应的推力大小（姿态到位假设）：T = m·|g − a_cmd| */
export function thrustForAcceleration(accelerationCommand: Vec3, mass: number): number {
  const required = vec3.subtract(GRAVITY_NED, accelerationCommand);
  const magnitude = vec3.length(required);
  return magnitude < HOVER_ACCELERATION_THRESHOLD ? mass * GRAVITY_NED.z : mass * magnitude;
}
