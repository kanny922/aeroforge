/**
 * SE(3) 几何跟踪控制器（Lee, Leok & McClamroch 2010）。
 * 物理含义：在配置流形 SE(3) 上直接做误差反馈，无欧拉角/小角度假设，
 * 适用于大角度机动（如快速翻转后的姿态恢复），作 cascade-pid 的对照。
 * 关键公式（NED）：e_p = p − p_ref，e_v = v − v_ref；
 *   a_cmd = a_ref − k_p·e_p − k_v·e_v（k_p = ωn²，k_v = 2ζωn，加速度量纲）；
 *   b3_d = normalize(g − a_cmd)，b1_d = 投影航向 ⊥ b3_d，b2_d = b3_d × b1_d，R_d = [b1 b2 b3]；
 *   R_err = R_dᵀR，e_R = ½(R_err − R_errᵀ)∨（vee），Ω_d = (R_dᵀṘ_d)∨（Ṙ_d 数值微分）；
 *   e_Ω = ω − R_errᵀΩ_d；τ = −k_R·e_R − k_Ω·e_Ω + ω×Jω（陀螺补偿），k_R = J∘ωn²，k_Ω = J∘2ζωn；
 *   T = m·(g − a_cmd)·b3_实际（沿当前 thrust 轴投影），限幅。
 * 电机滞后（τ_m=20ms）：姿态带宽 ωn=8 rad/s 与滞后裕度 ≈ 5 倍，见 cascade-pid.ts 同注。
 * 参考：T. Lee et al., "Geometric tracking control of a quadrotor UAV on SE(3)", CDC 2010。
 */

import type { ControlInput, Mat3, Vec3 } from '@aeroforge/sim-core';
import { mat3, quat, vec3 } from '@aeroforge/sim-core';
import { clampComponents, desiredAttitude, GRAVITY_NED } from './attitude-utils.js';
import { DEFAULT_SE3_GAINS, type Se3Gains } from './params.js';
import type { Controller, ReferenceState, VehicleState } from './types.js';

/** vee 运算：反对称矩阵 → 旋转向量（M 行主序 9 元组） */
function vee(skew: Mat3): Vec3 {
  return vec3.vec3(
    (skew[7]! - skew[5]!) / 2,
    (skew[2]! - skew[6]!) / 2,
    (skew[3]! - skew[1]!) / 2,
  );
}

/** 期望姿态角速率：Ω_d = (R_dᵀ·(R_d − R_d_prev)/dt)∨；首拍返回 0 */
function desiredAngularVelocity(
  rotationDesired: Mat3,
  previousRotationDesired: Mat3 | null,
  dt: number,
): Vec3 {
  if (previousRotationDesired === null) return vec3.ZERO_VEC3;
  const difference = mat3.multiply(
    mat3.transpose(rotationDesired),
    [
      rotationDesired[0]! - previousRotationDesired[0]!,
      rotationDesired[1]! - previousRotationDesired[1]!,
      rotationDesired[2]! - previousRotationDesired[2]!,
      rotationDesired[3]! - previousRotationDesired[3]!,
      rotationDesired[4]! - previousRotationDesired[4]!,
      rotationDesired[5]! - previousRotationDesired[5]!,
      rotationDesired[6]! - previousRotationDesired[6]!,
      rotationDesired[7]! - previousRotationDesired[7]!,
      rotationDesired[8]! - previousRotationDesired[8]!,
    ],
  );
  return vec3.scale(vee(difference), 1 / dt);
}

/** 姿态误差向量：e_R = vee(½(R_err − R_errᵀ)) */
function attitudeError(rotationError: Mat3): Vec3 {
  const transpose = mat3.transpose(rotationError);
  return vee([
    rotationError[0]! - transpose[0]!,
    rotationError[1]! - transpose[1]!,
    rotationError[2]! - transpose[2]!,
    rotationError[3]! - transpose[3]!,
    rotationError[4]! - transpose[4]!,
    rotationError[5]! - transpose[5]!,
    rotationError[6]! - transpose[6]!,
    rotationError[7]! - transpose[7]!,
    rotationError[8]! - transpose[8]!,
  ]);
}

export class Se3Controller implements Controller {
  private readonly gains: Se3Gains;
  private readonly mass: number;
  private readonly inertia: Vec3;
  private previousRotationDesired: Mat3 | null = null;
  private commandedAcceleration: Vec3 = vec3.ZERO_VEC3;

  constructor(
    gains: Se3Gains = DEFAULT_SE3_GAINS,
    mass = 1.5,
    inertia: Vec3 = { x: 0.029125, y: 0.029125, z: 0.055225 },
  ) {
    this.gains = gains;
    this.mass = mass;
    this.inertia = inertia;
  }

  update(vehicle: VehicleState, reference: ReferenceState, dt: number): ControlInput {
    const positionError = vec3.subtract(vehicle.position, reference.position);
    const velocityError = vec3.subtract(vehicle.velocity, reference.velocity);
    // 期望净加速度（含误差反馈，加速度量纲）
    const accelerationCommand = vec3.subtract(
      reference.acceleration,
      vec3.add(
        vec3.scale(positionError, this.gains.positionBandwidth * this.gains.positionBandwidth),
        vec3.scale(velocityError, 2 * this.gains.positionDamping * this.gains.positionBandwidth),
      ),
    );
    this.commandedAcceleration = accelerationCommand;
    const rotationDesired = quat.toRotationMatrix(desiredAttitude(accelerationCommand, reference.yaw));
    const omegaDesired = desiredAngularVelocity(rotationDesired, this.previousRotationDesired, dt);
    this.previousRotationDesired = rotationDesired;

    const rotation = quat.toRotationMatrix(vehicle.attitude);
    const rotationError = mat3.multiply(mat3.transpose(rotationDesired), rotation);
    const errorAttitude = attitudeError(rotationError);
    const errorRate = vec3.subtract(
      vehicle.angularVelocity,
      mat3.multiplyVector(mat3.transpose(rotationError), omegaDesired),
    );
    // τ = −k_R e_R − k_Ω e_Ω + ω×Jω（k 分量乘惯量）
    const proportional = vec3.vec3(
      -this.inertia.x * this.gains.attitudeBandwidth * this.gains.attitudeBandwidth * errorAttitude.x,
      -this.inertia.y * this.gains.attitudeBandwidth * this.gains.attitudeBandwidth * errorAttitude.y,
      -this.inertia.z * this.gains.attitudeBandwidth * this.gains.attitudeBandwidth * errorAttitude.z,
    );
    const derivative = vec3.vec3(
      -this.inertia.x * 2 * this.gains.attitudeDamping * this.gains.attitudeBandwidth * errorRate.x,
      -this.inertia.y * 2 * this.gains.attitudeDamping * this.gains.attitudeBandwidth * errorRate.y,
      -this.inertia.z * 2 * this.gains.attitudeDamping * this.gains.attitudeBandwidth * errorRate.z,
    );
    const gyroscopic = vec3.cross(
      vehicle.angularVelocity,
      vec3.vec3(
        this.inertia.x * vehicle.angularVelocity.x,
        this.inertia.y * vehicle.angularVelocity.y,
        this.inertia.z * vehicle.angularVelocity.z,
      ),
    );
    const torque = clampComponents(vec3.add(vec3.add(proportional, derivative), gyroscopic), this.gains.maxTorque);
    // 推力沿当前 body z 投影：T = m·(g − a_cmd)·b3
    const required = vec3.subtract(GRAVITY_NED, accelerationCommand);
    const bodyZ = quat.rotateVector(vehicle.attitude, vec3.vec3(0, 0, 1));
    const rawThrust = this.mass * vec3.dot(required, bodyZ);
    const hover = this.mass * GRAVITY_NED.z;
    const thrust = Math.max(this.gains.thrustMinRatio * hover, Math.min(this.gains.thrustMaxRatio * hover, rawThrust));
    return { thrust, torque };
  }

  get lastCommandedAcceleration(): Vec3 {
    return this.commandedAcceleration;
  }

  /** 无启动软爬升，中途交还自动与 reset 等价 */
  resumeTracking(): void {
    this.previousRotationDesired = null;
  }

  reset(): void {
    this.resumeTracking();
  }
}
