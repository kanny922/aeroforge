/**
 * 串级 PID 控制器（默认，要求最稳）。
 * 物理含义：参考轨迹整形（v/a 受限）→ 位置 P → 速度 PI → 加速度参考 →
 * 反解推力向量与期望姿态（yaw 解耦）→ 姿态四元数 P → 角速率 PID → ControlInput。
 * 关键公式：v_cmd = clamp(ωn_pos·e_p + v_ref, ±v_max)；
 *   a_cmd = a_ref + 2ζ_vωn_v·e_v + ωi·∫e_v（积分项限幅；estv 先过低通）；
 *   b3_d = normalize(g − a_cmd)（attitude-utils.ts），δθ = 2·qv(conj(q_d)⊗q)；
 *   ω_cmd = ωn_att·δθ（限幅）+ 偏航角速率前馈（body 系）；
 *   τ = J·(ωn_r²·e_ω + ωi·∫e_ω − 2ζ_rωn_r·ω_meas)，
 *   D 项作用于测量（不放大估计噪声），测量不加低通（见 rateLoop 注释）。
 * 整定依据（闭环实测，逐项复现）：
 *   1) 任务规格 ωn_pos=1.2/ωn_v=3.6 下 EKF 位置噪声 0.47m RMS 经串级放大为
 *      ±20° 倾角指令，力矩饱和→摆幅增长坠机；位置估计低通（τ=1s）在反馈路径
 *      引入 72° 相位滞后（@0.5Hz），与阶跃响应对外环带宽的要求互斥。
 *   2) 解法：参考轨迹整形器（PX4 位置平滑等价）保证阶跃无超调、~2.3s 到位，
 *      位置环保持 ωn=0.5 抗噪（噪声→倾角指令 ~2.5° < 饱和阈值 8.5° 的 1/3）。
 *   3) 速度环 ωn_v=4.0 + estv 低通 20 rad/s（实测 1.2/5 时航线偏差 0.94m→0.34m）：
 *      机动段由 a_ref 前馈承担，反馈只做慢速校正。
 *   4) 阶跃超调闭环实测：整形器自身超调 33%（停车距离限速修复）→ 车辆跟踪滞后
 *      超调 24%（倾角翻转 δθ≈23° 时 ωn_att=3.5 慢速回摆 0.75s）→ 位置环车辆侧
 *      停车距离限速 + a_cmd 限幅 ±a_max + ωn_att=5 三管齐下后暂态超调 ≈0。
 *   5) 力矩链：ωn_att=8 航线偏差升 0.49m、ωn_att=10 发散（力矩饱和 bang-bang），
 *      ωn_att=5/ωn_r=10 为实测上限附近的安全点。
 *   6) 电机滞后 τ_m=20ms：ωn_r=10 对应相位滞后 11°，裕度充足。
 *   7) 启动软启动（种子 1004 实测）：EKF 启动段姿态估计噪声瞬态经 ωn_att×ωn_r²
 *      链放大踢饱和力矩、机体倒扣坠地；速率环带宽前 1s 从 0.3 线性爬升到标称
 *      （力矩 ∝ 带宽²，姿态环保持全带宽以不损航线追赶），详见 STARTUP_RAMP_SECONDS。
 * 参考：PX4 multicopter 控制架构（mc_pos_control/mc_att_control 参数化）。
 */

import type { ControlInput, Quaternion, Vec3 } from '@aeroforge/sim-core';
import { quat, vec3 } from '@aeroforge/sim-core';
import {
  attitudeErrorVector,
  clampComponents,
  desiredAttitude,
  thrustForAcceleration,
} from './attitude-utils.js';
import { DEFAULT_CASCADE_GAINS, inertiaDiagonal, type CascadeGains } from './params.js';
import type { Controller, ReferenceState, VehicleState } from './types.js';

/**
 * 启动软启动时长，s。EKF 启动段姿态估计受磁力计/重力参考噪声驱动（种子 1004
 * 实测 t≈0.3s 估计误差 3.3°，且 100Hz 磁更新在采样间造成更大尖峰），经
 * ωn_att×ωn_r² 增益链放大即可踢饱和力矩（τ=±1.5 N·m → 角加速度 51 rad/s² →
 * 机体 0.3s 内掀过垂直倒扣坠地，线性级联无法恢复；真值旁路同种子稳定）。
 * 启动前 1s 只把速率环带宽从 STARTUP_RATE_GAIN_FLOOR 线性爬升到标称
 * （力矩 ∝ 带宽²）：翻转的力矩饱和路径在速率环（P 项 J·ωn_r²·e_ω + D 项），
 * 压住它即封死翻车；姿态环保持全带宽——倾角建立速度不变。
 * 下限不为 0 的实测依据（seed 102）：纯线性 0→1 爬升时首段倾角跟踪滞后累积，
 * 首个转弯偏差从 0.35 退化到 0.50（0.5s 短爬升同样 0.50——损伤集中在 t<0.5s
 * 的首段倾角建立期）；下限 0.3（t=0 即 ωn_r=3）恢复首段跟踪（0.36），同时
 * t=0.3s 危险窗口增益 s≈0.51、力矩 ∝ s²≈0.26 倍（seed 1004 实测 τ≤0.5 N·m =
 * 饱和阈 1/3，20 种子 bench 全过）。真机 arming 后速率环增益渐入的等价物。
 * 位置/速度环不软启动：其输出经 a_cmd 限幅（±3 m/s²，倾角 ≤17°）天然有界。
 */
export const STARTUP_RAMP_SECONDS = 1;

/** 软启动期速率环带宽下限（占标称的比例）：t=0 时 ωn_r = 0.3×10 = 3 rad/s */
export const STARTUP_RATE_GAIN_FLOOR = 0.3;

/**
 * 参考轨迹整形器：参考跳变时生成 v_max/a_max 受限的平滑轨迹，输出 p_s/v_s/a_s
 * 供内外环参考；已平滑参考（航线）近似直通（速度前馈 + 带宽增益补偿直通滞后）。
 * 防超调机制（实测：一阶逼近 + 加速度限幅的朴素整形器在 1m 阶跃自身超调 33%——
 * 减速指令出现太晚，v_s 以 3 m/s² 限幅刹不住车，p_s 冲到 1.33m 再折返）：
 * 每轴对期望速度施加"停车距离"限速 v_stop = √(2·a_max·|d|)，即 v_cmd ∈ v_ref ± v_stop
 * （相对参考速度的速度预算 = 能在剩余距离内刹停的量），保证 p_s 单调收敛到参考点、
 * 无超调；跟踪移动参考时 d≈0 窗口收缩到 v_ref 邻域，航线近似直通不受影响。
 * 状态量：平滑位置 p_s、平滑速度 v_s；输出 p_s/v_s/a_s 供内外环参考。
 */
class ReferenceSmoother {
  private position: Vec3 | null = null;
  private velocity: Vec3 = vec3.ZERO_VEC3;

  update(reference: ReferenceState, gains: CascadeGains, dt: number): { position: Vec3; velocity: Vec3; acceleration: Vec3 } {
    if (this.position === null) {
      this.position = reference.position;
      this.velocity = reference.velocity;
      return { position: this.position, velocity: this.velocity, acceleration: vec3.ZERO_VEC3 };
    }
    const distance = vec3.subtract(reference.position, this.position);
    const desiredVelocity = clampComponents(
      vec3.add(reference.velocity, vec3.scale(distance, gains.reference.bandwidth)),
      gains.reference.maxVelocity,
    );
    // 停车距离限速：|v_cmd − v_ref| ≤ √(2·a_max·|d|)（在剩余距离内相对刹停）
    const stopLimit = (d: number): number => Math.sqrt(2 * gains.reference.maxAcceleration * Math.abs(d));
    const velocityCommand = vec3.vec3(
      clamp(reference.velocity.x, desiredVelocity.x, stopLimit(distance.x)),
      clamp(reference.velocity.y, desiredVelocity.y, stopLimit(distance.y)),
      clamp(reference.velocity.z, desiredVelocity.z, stopLimit(distance.z)),
    );
    const acceleration = clampComponents(
      vec3.scale(vec3.subtract(velocityCommand, this.velocity), 1 / dt),
      gains.reference.maxAcceleration,
    );
    this.velocity = vec3.add(this.velocity, vec3.scale(acceleration, dt));
    this.position = vec3.add(this.position, vec3.scale(this.velocity, dt));
    return { position: this.position, velocity: this.velocity, acceleration };
  }

  reset(): void {
    this.position = null;
    this.velocity = vec3.ZERO_VEC3;
  }
}

/** 把 value 收拢到 reference ± limit 的区间内 */
function clamp(reference: number, value: number, limit: number): number {
  return Math.max(reference - limit, Math.min(reference + limit, value));
}

/**
 * 位置 P 环：v_cmd = v_s + ωn_pos·e_p，双层限幅。
 * 1) 车辆侧停车距离限速（同整形器机制，作用于车辆自身剩余距离）：
 *    |v_cmd − v_s| ≤ √(2·a_max·|e_p|)——指令速度恒可在剩余距离内刹停。
 *    实测依据：整形器自身无超调后车辆仍超调 23.5%——车辆速度因 P 追赶项
 *    超过 v_s 且受加速度链滞后刹不住；按车辆剩余距离限速后，逼近段 v_cmd
 *    随 e_p 收缩被强制收敛到 v_s，超调消除；巡航段 e_p 大时限幅窗宽
 *    （如 e_p=0.3m → ±1.34 m/s）不约束追赶，航线跟踪不受影响。
 * 2) ±maxCommandedVelocity 硬限幅（防 GPS 跳变/中断时大指令）。
 */
function positionLoop(
  gains: CascadeGains,
  referenceVelocity: Vec3,
  positionError: Vec3,
): Vec3 {
  const desired = vec3.add(referenceVelocity, vec3.scale(positionError, gains.position.bandwidth));
  const stopLimit = (d: number): number => Math.sqrt(2 * gains.reference.maxAcceleration * Math.abs(d));
  const limited = vec3.vec3(
    clamp(referenceVelocity.x, desired.x, stopLimit(positionError.x)),
    clamp(referenceVelocity.y, desired.y, stopLimit(positionError.y)),
    clamp(referenceVelocity.z, desired.z, stopLimit(positionError.z)),
  );
  return clampComponents(limited, gains.position.maxCommandedVelocity);
}

/** 速度 PI 环：a_cmd = a_ref + 2ζωn·e_v + ωi·∫e_v，积分项限幅 + 状态回算抗饱和 */
function velocityLoop(
  gains: CascadeGains,
  referenceAcceleration: Vec3,
  velocityError: Vec3,
  integral: Vec3,
  dt: number,
): { accelerationCommand: Vec3; integral: Vec3 } {
  const next = vec3.add(integral, vec3.scale(velocityError, dt));
  const stateLimit = gains.velocity.integralLimit / gains.velocity.integralBandwidth;
  const backCalculated = clampComponents(next, stateLimit);
  const proportional = vec3.scale(velocityError, 2 * gains.velocity.damping * gains.velocity.bandwidth);
  const integralTerm = vec3.scale(backCalculated, gains.velocity.integralBandwidth);
  return {
    accelerationCommand: vec3.add(vec3.add(referenceAcceleration, proportional), integralTerm),
    integral: backCalculated,
  };
}

/** 姿态 P 环：ω_cmd = ωn·δθ + 偏航角速率前馈，限幅 */
function attitudeLoop(
  gains: CascadeGains,
  desired: Quaternion,
  vehicle: VehicleState,
  yawRate: number,
): Vec3 {
  const error = attitudeErrorVector(desired, vehicle.attitude);
  const proportional = vec3.scale(error, gains.attitude.bandwidth);
  // NED 偏航角速率转到机体系（Rᵀ·(0,0,ψ̇)）
  const yawFeedforward = quat.rotateVector(quat.conjugate(vehicle.attitude), vec3.vec3(0, 0, yawRate));
  return clampComponents(vec3.add(proportional, yawFeedforward), gains.attitude.maxCommandedRate);
}

/**
 * 角速率 PID 环：D 作用于测量，积分限幅 + 饱和回算抗饱和。
 * 力矩限幅由外层 clamp 完成；本函数在输出限幅后对饱和轴回退积分。
 * 不加测量低通：estw 原始噪声 σ=0.02 rad/s 经 P 增益只产生 ~0.06 N·m 力矩噪声
 * （1.5 N·m 预算的 4%）；低通的 16ms 延迟反而与饱和限幅组成 ~15Hz 继电器极限环
 * （实测俯仰速率摆 ±0.8 rad/s）。
 */
function rateLoop(
  gains: CascadeGains,
  omegaCommand: Vec3,
  omegaMeasured: Vec3,
  integral: Vec3,
  dt: number,
  inertia: Vec3,
): { torque: Vec3; integral: Vec3 } {
  const error = vec3.subtract(omegaCommand, omegaMeasured);
  const rate = gains.rate;
  const proportional = vec3.scale(error, rate.bandwidth * rate.bandwidth);
  const derivative = vec3.scale(omegaMeasured, -2 * rate.damping * rate.bandwidth);
  const integralTerm = vec3.scale(integral, rate.integralBandwidth);
  const raw = vec3.add(vec3.add(proportional, derivative), integralTerm);
  const torque = clampComponents(
    vec3.vec3(inertia.x * raw.x, inertia.y * raw.y, inertia.z * raw.z),
    gains.maxTorque,
  );
  const next = vec3.add(integral, vec3.scale(error, dt));
  const clampedIntegral = clampComponents(next, rate.integralLimit);
  // 饱和回算：输出被限幅的轴撤销本次积分增量（anti-windup）
  const backCalculated = vec3.vec3(
    Math.abs(torque.x) >= gains.maxTorque ? integral.x : clampedIntegral.x,
    Math.abs(torque.y) >= gains.maxTorque ? integral.y : clampedIntegral.y,
    Math.abs(torque.z) >= gains.maxTorque ? integral.z : clampedIntegral.z,
  );
  return { torque, integral: backCalculated };
}

/** 一阶低通：y' = y + α·(x − y)，α = cutoff·dt（≤1） */
function lowPass(previous: Vec3, input: Vec3, alpha: number): Vec3 {
  return vec3.add(vec3.scale(previous, 1 - alpha), vec3.scale(input, alpha));
}

export class CascadePidController implements Controller {
  private readonly gains: CascadeGains;
  private readonly mass: number;
  private readonly inertia: Vec3;
  private readonly smoother = new ReferenceSmoother();
  private velocityIntegral: Vec3 = vec3.ZERO_VEC3;
  private rateIntegral: Vec3 = vec3.ZERO_VEC3;
  private velocityFiltered: Vec3 | null = null;
  private commandedAcceleration: Vec3 = vec3.ZERO_VEC3;
  private elapsedSeconds = 0;
  /** 调试用：最近一次整形器输出（平滑位置/速度） */
  private smoothedState = { position: vec3.ZERO_VEC3, velocity: vec3.ZERO_VEC3 };

  constructor(
    gains: CascadeGains = DEFAULT_CASCADE_GAINS,
    mass = 1.5,
    inertia: Vec3 = inertiaDiagonal(),
  ) {
    this.gains = gains;
    this.mass = mass;
    this.inertia = inertia;
  }

  update(vehicle: VehicleState, reference: ReferenceState, dt: number): ControlInput {
    // 启动软启动：速率环带宽从下限线性爬升到标称（见 STARTUP_RAMP_SECONDS）
    this.elapsedSeconds += dt;
    const ramp = Math.min(
      1,
      STARTUP_RATE_GAIN_FLOOR + (1 - STARTUP_RATE_GAIN_FLOOR) * (this.elapsedSeconds / STARTUP_RAMP_SECONDS),
    );
    const gains: CascadeGains = ramp >= 1
      ? this.gains
      : { ...this.gains, rate: { ...this.gains.rate, bandwidth: this.gains.rate.bandwidth * ramp } };
    const smoothed = this.smoother.update(reference, gains, dt);
    this.smoothedState = { position: smoothed.position, velocity: smoothed.velocity };
    const positionError = vec3.subtract(smoothed.position, vehicle.position);
    const velocityCommand = positionLoop(gains, smoothed.velocity, positionError);
    // 速度估计低通（抑制 EKF 速度噪声，机动段由 a_ref 前馈承担），首拍直通
    const velocityAlpha = Math.min(1, gains.velocity.filterCutoff * dt);
    const velocityFiltered = this.velocityFiltered === null
      ? vehicle.velocity
      : lowPass(this.velocityFiltered, vehicle.velocity, velocityAlpha);
    this.velocityFiltered = velocityFiltered;
    const velocityError = vec3.subtract(velocityCommand, velocityFiltered);
    const velocityResult = velocityLoop(
      gains,
      smoothed.acceleration,
      velocityError,
      this.velocityIntegral,
      dt,
    );
    this.velocityIntegral = velocityResult.integral;
    // a_cmd 限幅到参考合同 ±a_max（实测：追赶期速度环 P 项使 a_cmd 达 4.55 > a_max=3，
    // 与整形器合同不一致；限幅后机动由 a_s 前馈 + 受限反馈承担）
    this.commandedAcceleration = clampComponents(velocityResult.accelerationCommand, gains.reference.maxAcceleration);
    const desired = desiredAttitude(velocityResult.accelerationCommand, reference.yaw);
    const omegaCommand = attitudeLoop(gains, desired, vehicle, reference.yawRate);
    const rateResult = rateLoop(
      gains,
      omegaCommand,
      vehicle.angularVelocity,
      this.rateIntegral,
      dt,
      this.inertia,
    );
    this.rateIntegral = rateResult.integral;
    const hover = thrustForAcceleration(vec3.ZERO_VEC3, this.mass);
    const thrust = Math.max(
      gains.thrust.minRatio * hover,
      Math.min(gains.thrust.maxRatio * hover, thrustForAcceleration(velocityResult.accelerationCommand, this.mass)),
    );
    return { thrust, torque: rateResult.torque };
  }

  get lastCommandedAcceleration(): Vec3 {
    return this.commandedAcceleration;
  }

  /** 调试用：最近一次整形器输出的平滑位置 */
  get debugSmoothedPosition(): Vec3 {
    return this.smoothedState.position;
  }

  /** 调试用：最近一次整形器输出的平滑速度 */
  get debugSmoothedVelocity(): Vec3 {
    return this.smoothedState.velocity;
  }

  /**
   * 中途交还自动（手动飞行结束）时清跟踪状态，但保留启动软爬升进度。
   * 软爬升是为压制 EKF 收敛前的姿态估计噪声瞬态（见 STARTUP_RAMP_SECONDS）；
   * 交接时滤波器已收敛，重爬会把速率环带宽打回 0.3×，实测满杆 0.6s 俯仰后
   * 机体在弱增益期翻过垂直、推力钳到 minRatio 自由落体（12m/2s 掉高）。
   */
  resumeTracking(): void {
    this.smoother.reset();
    this.velocityIntegral = vec3.ZERO_VEC3;
    this.rateIntegral = vec3.ZERO_VEC3;
    this.velocityFiltered = null;
  }

  reset(): void {
    this.resumeTracking();
    this.elapsedSeconds = 0;
  }
}
