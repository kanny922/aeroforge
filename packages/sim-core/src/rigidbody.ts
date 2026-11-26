/**
 * 6DOF 刚体动力学（纯函数装配，不含具体机型）。
 * 物理含义：
 *   平动 m·dv/dt = R(q)·F_body + m·g·e3 + F_drag + F_wind（NED，g 沿 +z）
 *   转动 J·dω/dt = τ_body − ω × (J·ω)（机体系）
 * 状态量：v（NED）、ω（body）；控制量：F_body、τ_body。
 * 关键公式与符号表见 docs/spec.md §5.2。
 * 参考：Mahony, Kumar & Corke, IEEE RAM 2012。
 * 说明：MVP 中 F_wind 通过相对空速进入气动阻力（见 quadrotor.ts），
 * 直接风力项保留接口、默认零，避免与阻力项重复计风。
 */

import type { Vec3 } from './math/vec3.js';
import { cross, ZERO_VEC3 } from './math/vec3.js';
import type { Mat3 } from './math/mat3.js';
import { inverseDiagonal, multiplyVector } from './math/mat3.js';
import type { Quaternion } from './math/quat.js';
import { rotateVector } from './math/quat.js';
import { GRAVITY } from './constants.js';
import type { SimState } from './types.js';

/** 平动加速度，NED，m/s²。bodyForce 含推力与气动阻力（机体系）。 */
export function translationalAcceleration(
  mass: number,
  attitude: Quaternion,
  bodyForce: Vec3,
  windForce: Vec3 = ZERO_VEC3,
): Vec3 {
  const rotated = rotateVector(attitude, bodyForce);
  return {
    x: rotated.x / mass + windForce.x / mass,
    y: rotated.y / mass + windForce.y / mass,
    z: rotated.z / mass + GRAVITY + windForce.z / mass,
  };
}

/** 转动角加速度，机体系，rad/s²。inertia 为正定对角阵。 */
export function rotationalAcceleration(
  inertia: Mat3,
  angularVelocity: Vec3,
  bodyTorque: Vec3,
): Vec3 {
  const gyroscopic = cross(angularVelocity, multiplyVector(inertia, angularVelocity));
  const rhs = {
    x: bodyTorque.x - gyroscopic.x,
    y: bodyTorque.y - gyroscopic.y,
    z: bodyTorque.z - gyroscopic.z,
  };
  return multiplyVector(inverseDiagonal(inertia), rhs);
}

/**
 * 机械能（benchmark 能量守恒用）：平动动能 + 重力势能 + 转动动能，J。
 * 势能零点取地面 z=0（NED），h = −p.z。
 */
export function mechanicalEnergy(state: SimState, mass: number, inertia: Mat3): number {
  const v = state.velocity;
  const w = state.angularVelocity;
  const translationalKinetic = 0.5 * mass * (v.x * v.x + v.y * v.y + v.z * v.z);
  const potential = mass * GRAVITY * -state.position.z;
  const jw = multiplyVector(inertia, w);
  const rotationalKinetic = 0.5 * (w.x * jw.x + w.y * jw.y + w.z * jw.z);
  return translationalKinetic + potential + rotationalKinetic;
}