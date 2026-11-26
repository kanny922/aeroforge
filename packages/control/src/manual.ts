/**
 * 手动（遥控）控制器：摇杆指令 → ControlInput（总推力 + 机体三轴力矩）。
 * 物理含义：roll/pitch/yaw 为角速率指令（rate 模式，全杆 = maxCommandedRate），
 * vertical 为垂直速度指令（全杆 = maxVerticalSpeed，正 = 上升）。
 * 控制律：速率环 τ = J·ωn_rate·(ω_cmd − ω)（纯 P，机体角速率即反馈），
 * 垂直环 T = mg + m·ωn_vz·(v_z_cmd − v_z)（P，悬停基线精确故无需积分）。
 * 力矩限幅 ±maxTorque（与串级/SE3 一致，避免饱和 bang-bang）；
 * 推力限幅 [minRatio, maxRatio]×mg。
 * lastCommandedAcceleration = R(q)·(0,0,−T/m)：推力方向（机体 −z）在 NED 的
 * 净加速度（不含重力），供 EKF updateExpectedAcceleration 消除倾角-加速度歧义
 * （与 cascade/se3 同一契约，见 estimation/ekf.ts）。
 * 输入为估计状态（EkfEstimate 结构兼容），与自动控制器热切换。
 */

import { INERTIA_XX, INERTIA_YY, INERTIA_ZZ, MASS, quat, vec3, type ControlInput } from '@aeroforge/sim-core';
import type { Controller, ReferenceState, VehicleState } from './types.js';
import { DEFAULT_MANUAL_GAINS, hoverThrust, type ManualGains } from './params.js';

/** 摇杆指令（各轴 ∈ [−1, 1]，0 为中位） */
export interface ManualCommand {
  /** 滚转角速率指令（右滚为正，绕机体 +x） */
  readonly roll: number;
  /** 俯仰角速率指令（低头为正，绕机体 +y） */
  readonly pitch: number;
  /** 偏航角速率指令（右偏航为正，绕机体 +z） */
  readonly yaw: number;
  /** 垂直速度指令（上升为正，NED −z 方向） */
  readonly vertical: number;
}

export const MANUAL_COMMAND_CENTERED: ManualCommand = { roll: 0, pitch: 0, yaw: 0, vertical: 0 };

function clamp(value: number, limit: number): number {
  return Math.min(limit, Math.max(-limit, value));
}

export class ManualController implements Controller {
  private readonly gains: ManualGains;
  private readonly hoverThrust: number;
  private command: ManualCommand = MANUAL_COMMAND_CENTERED;
  private lastAcceleration = vec3.ZERO_VEC3;

  constructor(gains: ManualGains = DEFAULT_MANUAL_GAINS) {
    this.gains = gains;
    this.hoverThrust = hoverThrust(MASS);
  }

  /** 设置摇杆指令（UI 每拍写入；不触碰仿真状态） */
  setCommand(command: ManualCommand): void {
    this.command = command;
  }

  get lastCommandedAcceleration() {
    return this.lastAcceleration;
  }

  update(vehicle: VehicleState, _reference: ReferenceState, _dt: number): ControlInput {
    const rateCommand = vec3.vec3(
      this.command.roll * this.gains.maxCommandedRate,
      this.command.pitch * this.gains.maxCommandedRate,
      this.command.yaw * this.gains.maxCommandedRate,
    );
    const rateError = vec3.subtract(rateCommand, vehicle.angularVelocity);
    const torque = vec3.vec3(
      clamp(INERTIA_XX * this.gains.rateBandwidth * rateError.x, this.gains.maxTorque),
      clamp(INERTIA_YY * this.gains.rateBandwidth * rateError.y, this.gains.maxTorque),
      clamp(INERTIA_ZZ * this.gains.rateBandwidth * rateError.z, this.gains.maxTorque),
    );
    // 垂直速度环：v̇_z = g − T/m ⇒ T = mg + m·ωn·(v_z − v_z_des)（NED 向下为正，
    // 爬升 = v_z_des < 0 ⇒ 推力 > mg）
    const desiredVerticalVelocity = -this.command.vertical * this.gains.maxVerticalSpeed;
    const verticalError = vehicle.velocity.z - desiredVerticalVelocity;
    const thrust = clamp(
      this.hoverThrust + MASS * this.gains.verticalBandwidth * verticalError,
      this.gains.thrustMaxRatio * this.hoverThrust,
    );
    const thrustClamped = Math.max(thrust, this.gains.thrustMinRatio * this.hoverThrust);
    const thrustDirection = quat.rotateVector(vehicle.attitude, vec3.vec3(0, 0, -1));
    this.lastAcceleration = vec3.scale(thrustDirection, thrustClamped / MASS);
    return { thrust: thrustClamped, torque };
  }

  reset(): void {
    this.command = MANUAL_COMMAND_CENTERED;
    this.lastAcceleration = vec3.ZERO_VEC3;
  }
}
