/**
 * 内核公共类型（骨架接口的具体化）。
 * 约定：NED / SI / 弧度；四元数 (w,x,y,z)；全部不可变。
 */

import type { Vec3 } from './math/vec3.js';
import type { Quaternion } from './math/quat.js';

/** 电池状态 */
export interface BatteryState {
  /** 荷电状态 SoC ∈ [0,1] */
  readonly stateOfCharge: number;
  /** 端电压，V */
  readonly terminalVoltage: number;
  /** 放电电流，A */
  readonly current: number;
  /** 低压保护：'land' 表示已触发降落指令（单体 < 3.5 V） */
  readonly protection: 'none' | 'land';
}

/** 风场内部状态（滤波器状态纳入仿真状态，保证确定性） */
export interface WindState {
  /** Dryden 三轴成形滤波器状态 = 湍流速度，NED，m/s */
  readonly turbulence: Vec3;
  /** 阵风速度，NED，m/s */
  readonly gust: Vec3;
}

/** 风场参数（任务可注入覆盖；运行时经 DynamicsModel.setWindConfig 热更新）。
 *  定义在 types.ts 而非 wind.ts：types 是 wind 的依赖方向，反向引用会成循环导入。 */
export interface WindConfig {
  /** 稳态风，NED，m/s */
  readonly meanWind: Vec3;
  /** 湍流强度 σ，m/s */
  readonly turbulenceIntensity: number;
  /** 湍流尺度长度 L，m */
  readonly turbulenceScaleLength: number;
  /** 阵风幅值，m/s（0 = 无阵风） */
  readonly gustAmplitude: number;
  /** 阵风持续时间，s */
  readonly gustDuration: number;
  /** 阵风起始时刻，s */
  readonly gustStartTime: number;
  /** 阵风方向（单位向量） */
  readonly gustDirection: Vec3;
}

/** 仿真完整状态 */
export interface SimState {
  /** 仿真时间，s */
  readonly time: number;
  /** NED 位置，m */
  readonly position: Vec3;
  /** NED 速度，m/s */
  readonly velocity: Vec3;
  /** 姿态 body→NED */
  readonly attitude: Quaternion;
  /** 机体角速率，rad/s */
  readonly angularVelocity: Vec3;
  /** 四个电机实际转速（PX4 Quad-X 编号 M1..M4），rad/s */
  readonly rotorSpeeds: readonly [number, number, number, number];
  readonly battery: BatteryState;
  readonly wind: WindState;
}

/** 控制输入：总推力 N + 机体三轴力矩 N·m（混控在动力学内部） */
export interface ControlInput {
  readonly thrust: number;
  readonly torque: Vec3;
}

/** 每步更新的内部状态（电机/电池/风场） */
export type InternalState = Pick<SimState, 'rotorSpeeds' | 'battery' | 'wind'>;

/**
 * 动力学模型接口（依赖注入，积分器不感知具体机型）。
 * acceleration 含重力，NED，m/s²；angularAcceleration 为机体系 rad/s²。
 * 模型可携带注入的 Prng；同 seed + 同步序列 ⇒ 逐位确定性。
 */
export interface DynamicsModel {
  acceleration(state: SimState, control: ControlInput): Vec3;
  angularAcceleration(state: SimState, control: ControlInput): Vec3;
  updateInternal(state: SimState, control: ControlInput, dt: number): InternalState;
  /** 运行时热更新风场配置（patch 合并，未提供字段保持现值）；缺省即模型不支持 */
  setWindConfig?(patch: Partial<WindConfig>): void;
}