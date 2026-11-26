/**
 * 轨迹跟踪器：前馈加速度 + 位置误差 PID，输出控制器参考（ReferenceState）。
 * 物理含义：a_cmd = a_ff(t) + Kp·(p_ref − p) + Ki·∫(p_ref − p)dt + Kd·(v_ref − v)，
 * 航向 = 参考速度方向（低速保持上次航向），yawRate 由航向差分给出；
 * 与规划层解耦：只消费 TrajectoryEvaluation，不依赖 control 包（结构化类型）。
 * 参考：PX4 position 模式位置环 + 前馈加速度。
 */

import { vec3, type Vec3 } from '@aeroforge/sim-core';
import type { TrajectoryEvaluation } from './minsnap.js';

export interface TrackerOptions {
  /** 位置环带宽，rad/s；Kp = ωn²，默认 3 */
  readonly positionBandwidth?: number;
  /** 阻尼比；Kd = 2ζωn，默认 1.0 */
  readonly damping?: number;
  /** 积分增益，1/s，默认 0.2 */
  readonly integralGain?: number;
  /** 积分限幅（每轴），m·s，默认 1.0 */
  readonly integralLimit?: number;
  /** 指令加速度限幅，m/s²，默认 6 */
  readonly accelerationLimit?: number;
}

/** 控制器参考（与 @aeroforge/control 的 ReferenceState 结构化一致） */
export interface ReferenceState {
  readonly position: Vec3;
  readonly velocity: Vec3;
  readonly acceleration: Vec3;
  readonly yaw: number;
  readonly yawRate: number;
}

export interface Tracker {
  update(vehiclePosition: Vec3, vehicleVelocity: Vec3, trajectory: TrajectoryEvaluation, dt: number): ReferenceState;
  reset(): void;
}

function wrapAngle(angle: number): number {
  while (angle > Math.PI) angle -= 2 * Math.PI;
  while (angle < -Math.PI) angle += 2 * Math.PI;
  return angle;
}

export function createTracker(options: TrackerOptions = {}): Tracker {
  const positionBandwidth = options.positionBandwidth ?? 3;
  const damping = options.damping ?? 1.0;
  const integralGain = options.integralGain ?? 0.2;
  const integralLimit = options.integralLimit ?? 1.0;
  const accelerationLimit = options.accelerationLimit ?? 6;
  const kp = positionBandwidth * positionBandwidth;
  const kd = 2 * damping * positionBandwidth;
  let integral = vec3.ZERO_VEC3;
  let previousYaw = 0;
  const clampComponent = (value: number): number => Math.max(-integralLimit, Math.min(integralLimit, value));
  return {
    update(vehiclePosition, vehicleVelocity, trajectory, dt) {
      const positionError = vec3.subtract(trajectory.position, vehiclePosition);
      const velocityError = vec3.subtract(trajectory.velocity, vehicleVelocity);
      integral = vec3.vec3(
        clampComponent(integral.x + positionError.x * dt),
        clampComponent(integral.y + positionError.y * dt),
        clampComponent(integral.z + positionError.z * dt),
      );
      let acceleration = vec3.vec3(
        trajectory.acceleration.x + kp * positionError.x + integralGain * integral.x + kd * velocityError.x,
        trajectory.acceleration.y + kp * positionError.y + integralGain * integral.y + kd * velocityError.y,
        trajectory.acceleration.z + kp * positionError.z + integralGain * integral.z + kd * velocityError.z,
      );
      const magnitude = vec3.length(acceleration);
      if (magnitude > accelerationLimit) acceleration = vec3.scale(acceleration, accelerationLimit / magnitude);
      const speed = vec3.length(trajectory.velocity);
      let yaw = previousYaw;
      if (speed > 0.05) yaw = Math.atan2(trajectory.velocity.y, trajectory.velocity.x);
      const yawRate = dt > 0 ? wrapAngle(yaw - previousYaw) / dt : 0;
      previousYaw = yaw;
      return { position: trajectory.position, velocity: trajectory.velocity, acceleration, yaw, yawRate };
    },
    reset() {
      integral = vec3.ZERO_VEC3;
      previousYaw = 0;
    },
  };
}
