/**
 * 控制器增益集中定义（宪法第 7 条：禁止散落魔法数字）。
 * 全部增益可 JSON 序列化/反序列化（serializeGains/parseGains），
 * 供前端在线整定与热切换；带宽单位 rad/s，阻尼比无量纲。
 * 整定关系（标准二阶）：K_p = ωn²，K_d = 2ζ·ωn；串级带宽分离 ≥ 3 倍。
 */

import { INERTIA_XX, INERTIA_YY, INERTIA_ZZ, MASS } from '@aeroforge/sim-core';
import type { Vec3 } from '@aeroforge/sim-core';

/** 串级 PID 增益 */
export interface CascadeGains {
  /**
   * 位置 P 环：v_cmd = clamp(ωn_pos·e_p + v_ref, ±maxCommandedVelocity)（纯 P）。
   * 整定依据（实测）：EKF 位置估计噪声 RMS 0.47 m（GPS σ=0.5 m @5Hz 任务规格），
   * 位置估计低通会在反馈路径引入 72° 相位滞后（τ=1s @0.5Hz），与外环带宽冲突；
   * 改用参考轨迹整形（reference）+ 慢位置环（ωn=0.5）：噪声→倾角指令 ~2.5°，
   * 低于力矩链饱和阈值 8.5°，阶跃响应由整形器保证（无超调、~2.3s 到位）。
   */
  readonly position: {
    /**
     * 闭环实测整定：ωn_pos=0.7 配 ωn_v=4。悬停偏差 = 估计误差（0.221≈0.219，
     * 无放大），位置环增益在噪声地板与航线跟踪间平衡：0.5 时航线 0.427m（>0.4），
     * 0.7 时 0.372m；再高（1.2）会经串级放大 EKF 位置噪声为 ±20° 倾角指令致坠机。
     */
    readonly bandwidth: number;
    readonly damping: number;
    /** 速度指令幅值限幅，m/s（防 GPS 跳变/中断时大指令） */
    readonly maxCommandedVelocity: number;
  };
  /** 速度 PI 环：a_cmd = a_ref + 2ζωn·e_v + ωi·∫e_v（积分项限幅 m/s²）；estv 先过 filterCutoff 低通。
   *  闭环实测：ωn_v=1.2 时方形航线偏差 0.94m（跟踪滞后 + 转弯切割），ωn_v=4 降到 0.34m；
   *  estv 低通 20 rad/s 放宽后机动段滞后由 a_ref 前馈承担，悬停不受损（0.307 ≈ 基线 0.330）。 */
  readonly velocity: {
    readonly bandwidth: number;
    readonly damping: number;
    /**
     * 积分带宽 ωi，rad/s（远小于主带宽，PX4 vel_I≈0.02~0.1 量级）。
     * 实测：ωn² 缩放的积分在参考暂态（阶跃 e_v≈−1）被灌满，留下 0.15 m/s² 静差
     * → ±0.15m 慢振荡；ωi=0.2 时暂态 wind-up 仅 ~0.06 m/s²，风扰静差由位置 P 链承担。
     */
    readonly integralBandwidth: number;
    /** 积分项输出限幅，m/s²（抗饱和；状态按限幅/ωi 回算） */
    readonly integralLimit: number;
    /**
     * 速度估计低通截止频率，rad/s。EKF 速度在机动时由 GPS 5Hz σ=0.5m 弱可观测
     * （实测滞后 0.5~2 m/s），直接反馈会经串级放大为倾角摆动；强低通后机动段
     * 主要由 a_ref 前馈承担，反馈仅做慢速校正（信息论极限）。
     * 闭环实测：filterCutoff=5 时航线偏差 0.94m（速度环相位滞后），20 时 0.34m。
     */
    readonly filterCutoff: number;
  };
  /**
   * 参考轨迹整形器（PX4 位置平滑等价）：参考跳变时生成 v_max/a_max 受限的
   * 平滑轨迹（阶跃 1m 约 2.3s 到位、无超调），已平滑的航线参考近似直通
   * （带宽增益 K 补偿直通滞后）。输出 p_s/v_s/a_s 作为内外环参考。
   */
  readonly reference: {
    readonly maxVelocity: number;
    readonly maxAcceleration: number;
    readonly bandwidth: number;
  };
  /** 姿态四元数 P 环：ω_cmd = ωn_att·qv(q_err)（×2），限幅 maxCommandedRate。
   *  带宽受整条力矩链约束：姿态环力矩需求 = J·ωn_r²·ωn_att·δθ，maxTorque=1.5 N·m。
   *  闭环实测：ωn_att=3.5 时倾角翻转（阶跃减速段 δθ≈23°）以 ω_cmd≈1.4 rad/s 慢速
   *  回摆、滞后 0.75s → 阶跃超调 24%；ωn_att=5 配 ωn_v=4 后暂态超调 ≈0。
   *  上限：ωn_att=8 航线偏差升到 0.49m、ωn_att=10 直接发散（力矩饱和 bang-bang）。 */
  readonly attitude: { readonly bandwidth: number; readonly maxCommandedRate: number };
  /**
   * 角速率 PID 环：τ = J·(ωn²·e_ω + ωi·∫e_ω − 2ζωn·ω_meas)，测量不加低通
   * （estw 原始噪声经 P 增益仅 0.06 N·m，低通的延迟反与饱和组成继电器极限环，实测）。
   * 带宽整定（实测）：ωn=25 时力矩增益 J·ωn²=18.1 N·m/(rad/s)，EKF 角速率峰值噪声
   * 0.077 rad/s 直接触发 bang-bang 极限环坠机；ωn=10 时增益 2.9，噪声注入
   * ≈0.06 N·m（1.5 N·m 预算的 4%），饱和阈值 e_ω=0.5 rad/s 仅在大机动时触达。
   * 电机滞后 τ_m=20ms：ωn_r=10 对应相位滞后 11°，裕度充足。
   */
  readonly rate: {
    readonly bandwidth: number;
    readonly damping: number;
    /** 积分带宽 ωi（rad/s，远小于主带宽） */
    readonly integralBandwidth: number;
    /** 积分项输出限幅，rad/s（抗饱和） */
    readonly integralLimit: number;
  };
  /** 推力限幅（悬停推力 mg 的倍数） */
  readonly thrust: { readonly minRatio: number; readonly maxRatio: number };
  /**
   * 单轴力矩限幅，N·m（输出限幅 + 条件积分触发）。
   * 混控可行域：单轴滚转/俯仰 ≤ T·MOTOR_OFFSET ≈ 2.34 N·m @悬停；双轴同饱和时
   * desaturate 抬油门到 T ≥ (τx+τy)/d ≈ 18.9 N 保证力矩（仍高于悬停 14.7 N，安全）；
   * 偏航 ≤ (k_Q/k_T)·T ≈ 0.88 N·m，超出的偏航需求由 mixer 自动缩放吸收（不坠机）。
   * 取 1.5：留单轴裕度且双轴饱和不触及 desaturate 保力矩弃推力分支。
   */
  readonly maxTorque: number;
}

/** 默认串级增益（闭环实测整定：v4-p0.7-f20-a5 组，见各字段注释与 cascade-pid.ts 头部） */
export const DEFAULT_CASCADE_GAINS: CascadeGains = {
  position: { bandwidth: 0.7, damping: 0.9, maxCommandedVelocity: 3 },
  velocity: { bandwidth: 4.0, damping: 0.9, integralBandwidth: 0.2, integralLimit: 0.3, filterCutoff: 20.0 },
  reference: { maxVelocity: 3, maxAcceleration: 3, bandwidth: 2 },
  attitude: { bandwidth: 5.0, maxCommandedRate: 6 },
  rate: { bandwidth: 10, damping: 0.9, integralBandwidth: 1.0, integralLimit: 0.4 },
  thrust: { minRatio: 0.2, maxRatio: 2.8 },
  maxTorque: 1.5,
};

/** 悬停推力，N */
export function hoverThrust(mass: number): number {
  return mass * 9.80665;
}

/** 对角惯量（AF-450），kg·m² */
export function inertiaDiagonal(): Vec3 {
  return { x: INERTIA_XX, y: INERTIA_YY, z: INERTIA_ZZ };
}

/** 手动（遥控）控制器增益（manual.ts；rate 模式 + 垂直速度环） */
export interface ManualGains {
  /** 角速率指令满杆值，rad/s */
  readonly maxCommandedRate: number;
  /** 速率环带宽，rad/s（τ = J·ωn·e_ω，纯 P） */
  readonly rateBandwidth: number;
  /** 垂直速度指令满杆值，m/s（正 = 上升） */
  readonly maxVerticalSpeed: number;
  /** 垂直速度环带宽，rad/s（T = mg + m·ωn·e_vz） */
  readonly verticalBandwidth: number;
  /** 推力限幅（悬停推力倍数） */
  readonly thrustMinRatio: number;
  readonly thrustMaxRatio: number;
  /** 单轴力矩限幅，N·m */
  readonly maxTorque: number;
}

export const DEFAULT_MANUAL_GAINS: ManualGains = {
  maxCommandedRate: 3,
  rateBandwidth: 8,
  maxVerticalSpeed: 2,
  verticalBandwidth: 3,
  thrustMinRatio: 0.2,
  thrustMaxRatio: 2.8,
  maxTorque: 1.5,
};

/** SE(3) 几何控制器增益（Lee et al. 2010） */
export interface Se3Gains {
  /** 位置误差反馈增益（加速度量纲）：k_p = ωn²，k_v = 2ζωn */
  readonly positionBandwidth: number;
  readonly positionDamping: number;
  /** 姿态误差反馈增益：k_R = J·ωn²，k_Ω = J·2ζωn */
  readonly attitudeBandwidth: number;
  readonly attitudeDamping: number;
  /** 推力限幅（悬停推力倍数）与力矩限幅 */
  readonly thrustMinRatio: number;
  readonly thrustMaxRatio: number;
  readonly maxTorque: number;
}

export const DEFAULT_SE3_GAINS: Se3Gains = {
  positionBandwidth: 1.5,
  positionDamping: 0.9,
  attitudeBandwidth: 8,
  attitudeDamping: 0.9,
  thrustMinRatio: 0.2,
  thrustMaxRatio: 2.8,
  maxTorque: 1.5,
};

/** LQR 权重（15 维状态：[δp, δv, δθ, δω, ∫δp]，4 维输入：[δT, τ]） */
export interface LqrWeights {
  readonly position: number;
  readonly velocity: number;
  readonly attitude: number;
  readonly rate: number;
  readonly positionIntegral: number;
  readonly thrust: number;
  readonly torque: number;
}

export const DEFAULT_LQR_WEIGHTS: LqrWeights = {
  position: 4,
  velocity: 1,
  attitude: 10,
  rate: 0.5,
  positionIntegral: 0.05,
  thrust: 0.01,
  torque: 0.5,
};

function finite(value: unknown): boolean {
  return typeof value === 'number' && Number.isFinite(value);
}

/** 校验并解析增益 JSON（在线整定入口；结构或数值非法即抛错） */
export function parseCascadeGains(json: string): CascadeGains {
  const raw = JSON.parse(json) as Record<string, unknown>;
  const section = (name: string): Record<string, unknown> => {
    const value = raw[name];
    if (typeof value !== 'object' || value === null) throw new Error(`CascadeGains 缺少字段 ${name}`);
    return value as Record<string, unknown>;
  };
  const position = section('position');
  const velocity = section('velocity');
  const attitude = section('attitude');
  const rate = section('rate');
  const thrust = section('thrust');
  const reference = section('reference');
  const numbers = [position.bandwidth, position.damping, position.maxCommandedVelocity,
    velocity.bandwidth, velocity.damping, velocity.integralBandwidth, velocity.integralLimit,
    velocity.filterCutoff,
    reference.maxVelocity, reference.maxAcceleration, reference.bandwidth,
    attitude.bandwidth, attitude.maxCommandedRate,
    rate.bandwidth, rate.damping, rate.integralBandwidth, rate.integralLimit,
    thrust.minRatio, thrust.maxRatio, raw.maxTorque];
  if (!numbers.every(finite)) throw new Error('CascadeGains 含非法数值');
  return {
    position: {
      bandwidth: position.bandwidth as number,
      damping: position.damping as number,
      maxCommandedVelocity: position.maxCommandedVelocity as number,
    },
    velocity: {
      bandwidth: velocity.bandwidth as number,
      damping: velocity.damping as number,
      integralBandwidth: velocity.integralBandwidth as number,
      integralLimit: velocity.integralLimit as number,
      filterCutoff: velocity.filterCutoff as number,
    },
    reference: {
      maxVelocity: reference.maxVelocity as number,
      maxAcceleration: reference.maxAcceleration as number,
      bandwidth: reference.bandwidth as number,
    },
    attitude: { bandwidth: attitude.bandwidth as number, maxCommandedRate: attitude.maxCommandedRate as number },
    rate: {
      bandwidth: rate.bandwidth as number,
      damping: rate.damping as number,
      integralBandwidth: rate.integralBandwidth as number,
      integralLimit: rate.integralLimit as number,
    },
    thrust: { minRatio: thrust.minRatio as number, maxRatio: thrust.maxRatio as number },
    maxTorque: raw.maxTorque as number,
  };
}

export function serializeCascadeGains(gains: CascadeGains): string {
  return JSON.stringify(gains, null, 2);
}

/** 电机一阶滞后时间常数（architecture.md §10 R4：控制律设计约束） */
export const MOTOR_LAG_SECONDS = 0.02;

/** 控制器基准质量/惯量（与 sim-core 常量一致，独立传入便于测试） */
export const CONTROLLER_MASS = MASS;
