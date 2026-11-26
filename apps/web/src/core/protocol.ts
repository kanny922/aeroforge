/**
 * 物理 Worker ↔ 主线程 ↔ 相机 Worker 消息协议。
 * 全部为纯数据（结构化克隆安全，无函数/类实例）；
 * 渲染层只读快照做插值（宪法第 4 条），绝不回写仿真状态。
 */

import type { Quaternion, SimState, Vec3 } from '@aeroforge/sim-core';
import type { ManualCommand } from '@aeroforge/control';

export type ControllerKind = 'pid' | 'se3';
export type EstimatorKind = 'ekf' | 'truth';
export type CourseKind = 'square' | 'gate';

/** 物理 Worker 初始化参数（主线程 → Worker） */
export interface PhysicsInitPayload {
  readonly seed: number;
  readonly aircraftCount: number;
  readonly course: CourseKind;
  readonly controller: ControllerKind;
  readonly estimator: EstimatorKind;
  /** 初始稳态风，NED，m/s */
  readonly windMean: Vec3;
}

/** 单机快照（Worker → 主线程，每渲染帧一份；真值/EKF 双通道） */
export interface AircraftSnapshot {
  readonly id: number;
  readonly time: number;
  readonly mode: 'auto' | 'manual';
  readonly truth: {
    readonly position: Vec3;
    readonly attitude: Quaternion;
    readonly velocity: Vec3;
  };
  readonly estimate: {
    readonly position: Vec3;
    readonly attitude: Quaternion;
    readonly velocity: Vec3;
  };
  readonly referencePosition: Vec3;
  readonly rotorSpeeds: readonly [number, number, number, number];
  readonly batteryVoltage: number;
  readonly batteryCharge: number;
  /** EKF 全协方差迹（真值旁路时恒 0，前端不确定度球直径） */
  readonly covarianceTrace: number;
  /** 触地/撞障炸机（机体已钳停冻结） */
  readonly crashed: boolean;
  /** 撞击速度，m/s；未炸机恒 0 */
  readonly impactSpeed: number;
}

/** 主线程 → 物理 Worker 请求 */
export type PhysicsWorkerRequest =
  | { readonly type: 'init'; readonly epoch: number; readonly payload: PhysicsInitPayload }
  | { readonly type: 'advance'; readonly epoch: number; readonly targetTime: number }
  | { readonly type: 'reset'; readonly epoch: number }
  | { readonly type: 'setController'; readonly kind: ControllerKind }
  | { readonly type: 'setEstimator'; readonly kind: EstimatorKind }
  | { readonly type: 'setWind'; readonly meanWind: Vec3 }
  | { readonly type: 'setManual'; readonly aircraftId: number; readonly command: ManualCommand | null }
  | { readonly type: 'setSensor'; readonly sensor: 'gps' | 'barometer' | 'magnetometer'; readonly enabled: boolean };

/** 物理 Worker → 主线程 快照消息 */
export interface PhysicsSnapshotMessage {
  readonly type: 'snapshot';
  readonly epoch: number;
  readonly aircraft: readonly AircraftSnapshot[];
  readonly stats: {
    /** 当前仿真时间，s */
    readonly simTime: number;
    /** 累计丢步（物理步口径，欠账超帧预算时记） */
    readonly droppedSteps: number;
    /** 本 advance 实际推进的物理步数 */
    readonly physicsStepCount: number;
    /** 领机完整规划航线，HUD 小地图使用 */
    readonly referencePath: readonly Vec3[];
  };
}

/** 物理 Worker → 相机 Worker（经 init 传输的 MessagePort 直连）：领机真值 */
export interface CameraTruthMessage {
  readonly type: 'truth';
  /** 领机（id 0）完整真值状态（Camera.sample 输入） */
  readonly state: SimState;
}

/** 主线程 → 相机 Worker 请求 */
export type CameraWorkerRequest =
  | { readonly type: 'init' }
  | { readonly type: 'setResolution'; readonly width: number; readonly height: number }
  | { readonly type: 'setEnabled'; readonly enabled: boolean };

/** 相机 Worker → 主线程：一帧相机图像（rgb/depth/semantic 以 transfer 传输） */
export interface CameraFrameMessage {
  readonly type: 'cameraFrame';
  readonly time: number;
  readonly width: number;
  readonly height: number;
  readonly rgb: Uint8ClampedArray;
  readonly depth: Float64Array;
  readonly semantic: Uint8Array;
}
