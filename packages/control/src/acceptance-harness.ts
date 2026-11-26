/**
 * 闭环验收共用装备（验收测试与 CLI bench 复用，经 index.ts 对外导出）。
 * 时钟域与 architecture.md §3.2 一致：传感器/IMU 400 Hz，物理 200 Hz
 * （每 2 次传感器节拍推 1 个 5ms 物理步）；顺序固定：先采样传感器 →
 * 更新估计器 → 控制器读估计 → 推物理步。控制输入经 sim-core 混控
 * 反解转速并受电机一阶惯性 τ_m=20ms 滞后（R4），控制律不假设力矩即时生效。
 * 估计器：Ekf（默认路径）与 TruthEstimator（旁路开关）同接口热切换。
 */

import {
  BATTERY_CELL_COUNT,
  createPrng,
  createQuadrotorModel,
  createWorld,
  FIXED_TIMESTEP,
  GRAVITY,
  MASS,
  step,
  THRUST_COEFFICIENT,
  vec3,
  type ControlInput,
  type DynamicsModel,
  type SimState,
  type Vec3,
  type WindConfig,
} from '@aeroforge/sim-core';
import { Barometer, Gps, Imu, Magnetometer } from '@aeroforge/sensors';
import type { StateEstimator } from '@aeroforge/estimation';
import { planMinSnap, type MinSnapTrajectory } from '@aeroforge/planning';
import type { Controller, ReferenceState } from './types.js';

/** 传感器节拍（400 Hz） */
export const SENSOR_TICK = 1 / 400;

/** 悬停初始状态：四电机已处于悬停转速，位置 (0,0,−2) */
export function hoverInitialState(): SimState {
  const omega = Math.sqrt((MASS * GRAVITY) / (4 * THRUST_COEFFICIENT));
  return {
    time: 0,
    position: vec3.vec3(0, 0, -2),
    velocity: vec3.ZERO_VEC3,
    attitude: { w: 1, x: 0, y: 0, z: 0 },
    angularVelocity: vec3.ZERO_VEC3,
    rotorSpeeds: [omega, omega, omega, omega],
    battery: {
      stateOfCharge: 1,
      terminalVoltage: BATTERY_CELL_COUNT * 4.2,
      current: 0,
      protection: 'none',
    },
    wind: { turbulence: vec3.ZERO_VEC3, gust: vec3.ZERO_VEC3 },
  };
}

export interface SensorRig {
  readonly imu: Imu;
  readonly magnetometer: Magnetometer;
  readonly barometer: Barometer;
  readonly gps: Gps;
}

/** 装配传感器组（噪声源 seed 偏移避免各传感器随机序列相关）；imu 读模型真值加速度 */
export function buildSensorRig(seed: number, model: DynamicsModel): SensorRig {
  return {
    imu: new Imu({
      prng: createPrng(seed + 1),
      // 模型加速度由 state.rotorSpeeds 反推（quadrotor.ts），control 形参被忽略
      accelerationOf: (s) => model.acceleration(s, { thrust: 0, torque: vec3.ZERO_VEC3 }),
    }),
    magnetometer: new Magnetometer({ prng: createPrng(seed + 2) }),
    barometer: new Barometer({ prng: createPrng(seed + 3) }),
    gps: new Gps({ prng: createPrng(seed + 4), world: createWorld() }),
  };
}

/** 四旋翼全模型（含气动阻力/电池/风场），风场可注入 */
export function buildModel(seed: number, windConfig?: WindConfig): DynamicsModel {
  return createQuadrotorModel({
    enableAerodynamicDrag: true,
    enableBattery: true,
    ...(windConfig ? { windConfig, prng: createPrng(seed + 5) } : {}),
  });
}

export interface ClosedLoopSample {
  readonly time: number;
  /** 真值位置（NED） */
  readonly truth: Vec3;
  /** 参考位置（NED） */
  readonly reference: Vec3;
  /** 估计位置（NED，EKF 或真值旁路） */
  readonly estimate: Vec3;
  /** 真值偏差 |truth − reference|，m */
  readonly deviation: number;
}

export interface ClosedLoopOptions {
  readonly controller: Controller;
  readonly estimator: StateEstimator;
  /** 真值旁路开关：true 时每物理步向 TruthEstimator 喂真值 */
  readonly truthBypass: boolean;
  readonly referenceOf: (time: number) => ReferenceState;
  readonly model: DynamicsModel;
  readonly rig: SensorRig;
  readonly initialState: SimState;
  readonly duration: number;
  /** 记录节拍（传感器节拍数），默认 20 → 20 Hz */
  readonly recordEvery?: number;
}

export interface ClosedLoopResult {
  readonly samples: ClosedLoopSample[];
  readonly finalState: SimState;
  /** 全程推力积分 ÷ 时长（N），能耗/推力开销对比用 */
  readonly averageThrust: number;
}

/**
 * 闭环推进：400 Hz 传感器节拍 × 200 Hz 物理步。控制输入在物理步内由
 * 估计状态计算（EKF 默认；truthBypass 时 TruthEstimator.setTruth 喂真值）。
 */
export function runClosedLoop(options: ClosedLoopOptions): ClosedLoopResult {
  const { controller, estimator, referenceOf, model, rig, initialState, duration } = options;
  const recordEvery = options.recordEvery ?? 20;
  const setTruth = estimator as unknown as { setTruth?: (state: SimState) => void };
  let state = initialState;
  let control: ControlInput = { thrust: 0, torque: vec3.ZERO_VEC3 };
  const totalTicks = Math.round(duration / SENSOR_TICK);
  const samples: ClosedLoopSample[] = [];
  let reference: ReferenceState = referenceOf(0);
  let thrustIntegral = 0;
  for (let tick = 0; tick <= totalTicks; tick++) {
    const time = tick * SENSOR_TICK;
    if (setTruth.setTruth) setTruth.setTruth(state);
    const imu = rig.imu.sample(state, time);
    if (imu) estimator.predict(imu, SENSOR_TICK);
    const magnetometer = rig.magnetometer.sample(state, time);
    if (magnetometer) estimator.updateMagnetometer(magnetometer.field);
    const barometer = rig.barometer.sample(state, time);
    if (barometer) estimator.updateBarometer(barometer.altitude);
    const gps = rig.gps.sample(state, time);
    if (gps && gps.fix) {
      estimator.updateGps(gps.position);
      estimator.updateGpsVelocity(gps.velocity);
    }
    if (tick % 2 === 1) {
      reference = referenceOf(time);
      control = controller.update(estimator.estimate, reference, FIXED_TIMESTEP);
      thrustIntegral += control.thrust * FIXED_TIMESTEP;
      // 外部加速度补偿：指令净加速度消除 EKF 倾角-加速度歧义（下一拍 predict 生效）
      estimator.updateExpectedAcceleration(controller.lastCommandedAcceleration);
      state = step(state, control, FIXED_TIMESTEP, model);
    }
    if (tick % recordEvery === 0) {
      samples.push({
        time,
        truth: state.position,
        reference: reference.position,
        estimate: estimator.estimate.position,
        deviation: vec3.length(vec3.subtract(state.position, reference.position)),
      });
    }
  }
  return { samples, finalState: state, averageThrust: thrustIntegral / duration };
}

/** min-snap 参考生成：轨迹求值 + 航向对齐速度方向（低速保持上次） */
export function minSnapReference(trajectory: MinSnapTrajectory): (time: number) => ReferenceState {
  let previousYaw = 0;
  return (time: number): ReferenceState => {
    const evaluation = trajectory.evaluate(time);
    const speed = vec3.length(evaluation.velocity);
    const yaw = speed > 0.05 ? Math.atan2(evaluation.velocity.y, evaluation.velocity.x) : previousYaw;
    const yawRate = speed > 0.05 ? wrapAngle(yaw - previousYaw) / FIXED_TIMESTEP : 0;
    previousYaw = yaw;
    return {
      position: evaluation.position,
      velocity: evaluation.velocity,
      acceleration: evaluation.acceleration,
      yaw,
      yawRate,
    };
  };
}

function wrapAngle(angle: number): number {
  while (angle > Math.PI) angle -= 2 * Math.PI;
  while (angle < -Math.PI) angle += 2 * Math.PI;
  return angle;
}

/** 方形航线 4×4 m 闭环（5 航点），2 m/s 巡航 */
export function squareCourseTrajectory(): MinSnapTrajectory {
  const altitude = -2;
  return planMinSnap(
    [
      vec3.vec3(0, 0, altitude),
      vec3.vec3(4, 0, altitude),
      vec3.vec3(4, 4, altitude),
      vec3.vec3(0, 4, altitude),
      vec3.vec3(0, 0, altitude),
    ],
    { velocityMax: 2, accelerationMax: 3, minSegmentTime: 0.2 },
  );
}

/** 直线穿门轨迹：起点 (0,0,−2) → (18,0,−2)，2 m/s */
export function gateCourseTrajectory(): MinSnapTrajectory {
  return planMinSnap([vec3.vec3(0, 0, -2), vec3.vec3(18, 0, -2)], {
    velocityMax: 2,
    accelerationMax: 3,
    minSegmentTime: 0.2,
  });
}

export function deviationStats(samples: readonly ClosedLoopSample[], fromTime: number): { max: number; rms: number } {
  const values = samples.filter((s) => s.time >= fromTime).map((s) => s.deviation);
  const max = values.reduce((a, b) => Math.max(a, b), 0);
  const rms = Math.sqrt(values.reduce((a, b) => a + b * b, 0) / values.length);
  return { max, rms };
}

/**
 * 连续 10s 窗口振幅：对每个 10s 滑动窗口取 |误差模长 − 窗口均值| 的峰值，
 * 全部窗口取最大（"无持续振荡"的振幅口径，剥离常值偏差与慢漂移）。
 */
export function windowedOscillationAmplitude(samples: readonly ClosedLoopSample[], fromTime: number): number {
  const values = samples.filter((s) => s.time >= fromTime);
  let worst = 0;
  for (let start = 0; start < values.length; start++) {
    const window: number[] = [];
    for (let i = start; i < values.length && values[i]!.time - values[start]!.time <= 10; i++) {
      window.push(values[i]!.deviation);
    }
    if (window.length < 2) break;
    const mean = window.reduce((a, b) => a + b, 0) / window.length;
    for (const value of window) worst = Math.max(worst, Math.abs(value - mean));
  }
  return worst;
}

/**
 * 无极限环判据 a：末段偏差峰值-峰值是否随时间增长。
 * 返回 后半窗 p2p − 前半窗 p2p（m）；>0 表示包络增长（发散振荡签名）。
 * 噪声驱动的有界漫游该值在 0 附近波动（16 种子实测 ≤0.122m，验收容差 0.2m）。
 */
export function peakToPeakGrowth(samples: readonly ClosedLoopSample[], fromTime: number): number {
  const window = samples.filter((s) => s.time >= fromTime);
  const mid = window[Math.floor(window.length / 2)]!.time;
  const p2p = (list: readonly ClosedLoopSample[]): number => {
    const values = list.map((s) => s.deviation);
    return Math.max(...values) - Math.min(...values);
  };
  return p2p(window.filter((s) => s.time >= mid)) - p2p(window.filter((s) => s.time < mid));
}

/**
 * 无极限环判据 b：误差序列过零间隔是否呈现位置环带宽附近的等幅振荡（极限环签名）。
 * 过零率倒数 = 平均过零间隔 μ；ωn 处正弦振荡 μ = π/ωn（≈4.49s @0.7 rad/s）。
 * 等幅 ⇒ 间隔规整（cv 小）；噪声漫游过零稀疏/成簇（cv 大）。
 * 返回 true = 极限环签名；false = 有过零但非等幅振荡；null = 过零不足无法判定（视为无）。
 * 标定（16 种子实测）：稳定悬停落在 μ∈[0.6,1.4]×π/ωn 且 cv<0.2 的 0 例（最小 cv 0.34）；
 * 合成 0.7 rad/s 等幅振荡 cv≈0.000 被检出。
 */
export function zeroCrossingLimitCycle(
  samples: readonly ClosedLoopSample[],
  fromTime: number,
  axis: 'x' | 'y' | 'z',
  loopBandwidth: number,
): boolean | null {
  const window = samples.filter((s) => s.time >= fromTime);
  const values = window.map((s) => s.truth[axis] - s.reference[axis]);
  const times = window.map((s) => s.time);
  const crossings: number[] = [];
  for (let i = 1; i < values.length; i++) {
    if (values[i - 1]! * values[i]! < 0) crossings.push(times[i]!);
  }
  if (crossings.length < 4) return null;
  const intervals = crossings.slice(1).map((t, i) => t - crossings[i]!);
  const mean = intervals.reduce((a, b) => a + b, 0) / intervals.length;
  const variance = intervals.reduce((a, b) => a + (b - mean) * (b - mean), 0) / intervals.length;
  const halfPeriod = Math.PI / loopBandwidth;
  const nearLoopFrequency = mean > 0.6 * halfPeriod && mean < 1.4 * halfPeriod;
  const regularIntervals = Math.sqrt(variance) / mean < 0.2;
  return nearLoopFrequency && regularIntervals;
}

/** 参考位置跨过 gateX 平面时刻的真值位置（线性插值） */
export function crossingsOf(samples: readonly ClosedLoopSample[], gateX: number): Vec3[] {
  const crossings: Vec3[] = [];
  for (let i = 1; i < samples.length; i++) {
    const before = samples[i - 1]!;
    const after = samples[i]!;
    if ((before.reference.x - gateX) * (after.reference.x - gateX) <= 0 && before.reference.x !== after.reference.x) {
      const fraction = (gateX - before.reference.x) / (after.reference.x - before.reference.x);
      const truth = {
        x: before.truth.x + fraction * (after.truth.x - before.truth.x),
        y: before.truth.y + fraction * (after.truth.y - before.truth.y),
        z: before.truth.z + fraction * (after.truth.z - before.truth.z),
      };
      crossings.push(truth);
    }
  }
  return crossings;
}
