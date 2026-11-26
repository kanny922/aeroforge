/**
 * 数值积分器。
 * 物理含义：平动用经典 RK4（对常值加速度精确到机器精度），姿态用子步中点法
 * （二阶：角加速度在子步内随 ω 与时刻重算，∫ω 与 ∫q 都在子步内重复，benchmark §6.2）。
 * 固定步长由编排器保证（宪法第 4 条）。
 * 状态量：p, v（NED）；q（body→NED），ω（body）。
 * 关键公式：RK4 四斜率加权；姿态子步 h_s = dt/n（n = ATTITUDE_SUBSTEPS）：
 *   ω_mid = ω + ½h_s·α(ω, t+½h_s)；q' = normalize(q + ½h_s·q⊗(0,ω_mid))；
 *   ω' = ω + h_s·α(ω_mid, t+½h_s)。
 * 参考：Hairer/Lubich/Wanner《Geometric Numerical Integration》；docs/spec.md §5.3。
 * 纯函数：不读时钟、不做 I/O；随机性仅可能来自注入模型的 Prng。
 */

import type { Vec3 } from './math/vec3.js';
import { addScaled } from './math/vec3.js';
import type { Quaternion } from './math/quat.js';
import { integrate as integrateQuaternion } from './math/quat.js';
import { ATTITUDE_SUBSTEPS } from './constants.js';
import type { ControlInput, DynamicsModel, SimState } from './types.js';

export interface TranslationResult {
  readonly position: Vec3;
  readonly velocity: Vec3;
}

/** RK4 积分 (p,v)，加速度可依赖位置与速度（如二次阻力） */
export function integrateTranslation(
  position: Vec3,
  velocity: Vec3,
  dt: number,
  accelerationAt: (p: Vec3, v: Vec3) => Vec3,
): TranslationResult {
  const k1v = accelerationAt(position, velocity);
  const k1p = velocity;
  const k2v = accelerationAt(addScaled(position, k1p, dt / 2), addScaled(velocity, k1v, dt / 2));
  const k2p = addScaled(velocity, k1v, dt / 2);
  const k3v = accelerationAt(addScaled(position, k2p, dt / 2), addScaled(velocity, k2v, dt / 2));
  const k3p = addScaled(velocity, k2v, dt / 2);
  const k4v = accelerationAt(addScaled(position, k3p, dt), addScaled(velocity, k3v, dt));
  const k4p = addScaled(velocity, k3v, dt);
  const sixth = dt / 6;
  return {
    position: {
      x: position.x + sixth * (k1p.x + 2 * k2p.x + 2 * k3p.x + k4p.x),
      y: position.y + sixth * (k1p.y + 2 * k2p.y + 2 * k3p.y + k4p.y),
      z: position.z + sixth * (k1p.z + 2 * k2p.z + 2 * k3p.z + k4p.z),
    },
    velocity: {
      x: velocity.x + sixth * (k1v.x + 2 * k2v.x + 2 * k3v.x + k4v.x),
      y: velocity.y + sixth * (k1v.y + 2 * k2v.y + 2 * k3v.y + k4v.y),
      z: velocity.z + sixth * (k1v.z + 2 * k2v.z + 2 * k3v.z + k4v.z),
    },
  };
}

export interface AttitudeResult {
  readonly attitude: Quaternion;
  readonly angularVelocity: Vec3;
}

/**
 * 姿态积分：子步中点法（二阶）。每个物理步取 ATTITUDE_SUBSTEPS 个子步，
 * 角加速度在子步内以当前 ω 与子步中点时刻重算，q 每子步归一化（宪法第 6 条）。
 * time 为步初仿真时刻，供时变角加速度求值（模型侧一般只依赖 ω）。
 */
export function integrateAttitude(
  attitude: Quaternion,
  angularVelocity: Vec3,
  angularAccelerationAt: (omega: Vec3, time: number) => Vec3,
  dt: number,
  time: number,
): AttitudeResult {
  const substepDuration = dt / ATTITUDE_SUBSTEPS;
  let q = attitude;
  let omega = angularVelocity;
  for (let i = 0; i < ATTITUDE_SUBSTEPS; i++) {
    const midTime = time + (i + 0.5) * substepDuration;
    const midOmega = addScaled(omega, angularAccelerationAt(omega, midTime), substepDuration / 2);
    q = integrateQuaternion(q, midOmega, substepDuration);
    omega = addScaled(omega, angularAccelerationAt(midOmega, midTime), substepDuration);
  }
  return { attitude: q, angularVelocity: omega };
}

/**
 * 完整单步（纯函数）：RK4 平动 → 子步中点姿态 → 模型内部状态（电机/电池/风场）。
 * 力矩按步初电机转速计算（电机在步末更新），角加速度随子步 ω 重算（陀螺项），
 * 运算次序固定以保证逐位确定性。
 */
export function step(
  state: SimState,
  control: ControlInput,
  dt: number,
  model: DynamicsModel,
): SimState {
  const translation = integrateTranslation(state.position, state.velocity, dt, (p, v) =>
    model.acceleration({ ...state, position: p, velocity: v }, control),
  );
  const attitude = integrateAttitude(
    state.attitude,
    state.angularVelocity,
    (omega) => model.angularAcceleration({ ...state, angularVelocity: omega }, control),
    dt,
    state.time,
  );
  const advanced: SimState = {
    ...state,
    time: state.time + dt,
    position: translation.position,
    velocity: translation.velocity,
    attitude: attitude.attitude,
    angularVelocity: attitude.angularVelocity,
  };
  return { ...advanced, ...model.updateInternal(advanced, control, dt) };
}