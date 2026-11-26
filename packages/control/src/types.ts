/**
 * 控制对外契约。
 * 物理含义：控制器输入为估计状态（EKF 估计或真值旁路，同结构类型）与参考轨迹点，
 * 输出 ControlInput（期望总推力 N + 机体三轴力矩 N·m）。
 * 转速解算与电机一阶惯性在 sim-core 混控内部完成（architecture.md §10 R4：
 * 力矩经 τ_m=20ms 滞后生效，控制律不得假设力矩即时生效）。
 * 单位：NED / SI / 弧度；参考加速度为 NED 净加速度（不含重力）。
 */

import type { ControlInput, Quaternion, Vec3 } from '@aeroforge/sim-core';

/**
 * 车辆估计状态。EkfEstimate 结构上满足本接口（含 angularVelocity，
 * 见 estimation/ekf.ts），TruthEstimator 同样满足 —— 热切换无需适配。
 */
export interface VehicleState {
  readonly position: Vec3;
  readonly velocity: Vec3;
  readonly attitude: Quaternion;
  /** 机体角速率，rad/s */
  readonly angularVelocity: Vec3;
}

/** 参考轨迹点：位置/速度/加速度（NED 净加速度）+ 偏航及偏航角速率 */
export interface ReferenceState {
  readonly position: Vec3;
  readonly velocity: Vec3;
  /** NED 净加速度（不含重力），m/s²，前馈用 */
  readonly acceleration: Vec3;
  readonly yaw: number;
  /** 偏航角速率，rad/s，前馈用 */
  readonly yawRate: number;
}

/**
 * 控制器接口（热切换契约）。实现须保持内部状态（积分/微分/上一拍），
 * reset 清空内部状态；update 是纯计算，不触碰仿真状态。
 * lastCommandedAcceleration：本拍指令净加速度（NED，不含重力），供 EKF
 * 外部加速度补偿消除倾角-加速度歧义（estimation/ekf.ts）。
 */
export interface Controller {
  update(vehicle: VehicleState, reference: ReferenceState, dt: number): ControlInput;
  reset(): void;
  /** 手动交还自动时的轻量复位：清跟踪状态但保留启动渐变进度（无渐变者等价于 reset） */
  resumeTracking?(): void;
  readonly lastCommandedAcceleration: Vec3;
}

/** 便捷构造：恒定悬停参考点 */
export function hoverReference(position: Vec3, yaw = 0): ReferenceState {
  return {
    position,
    velocity: { x: 0, y: 0, z: 0 },
    acceleration: { x: 0, y: 0, z: 0 },
    yaw,
    yawRate: 0,
  };
}
