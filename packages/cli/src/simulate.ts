/**
 * 任务闭环仿真（bench 执行器）：关卡参考 + EKF 默认路径 + 控制器 → 逐步碰撞检测与评分记录。
 * 与 control/acceptance-harness.runClosedLoop 同时钟域（传感器 400 Hz、物理 200 Hz，
 * 每 2 次传感器节拍推 1 个 5 ms 物理步），差异在于：
 *   1) 每物理步后 detectContact(state, world)：命中即冻结（炸机/擦碰不可逆）；
 *   2) 累计推力→电池 SoC 差值得放电量 mAh；真值速度差分得平均 jerk；
 *   3) 到达终点容差内记录完成时刻；采样 20 Hz 供评分引擎计算 RMSE 与失败定位。
 * 确定性：模型/传感器/风场随机源均为注入 PRNG（同 seed 逐位复现）；编队按机号偏移种子。
 * 参考：architecture.md §3.2；docs/spec.md §11。
 */

import {
  BATTERY_CELL_COUNT,
  BATTERY_CELL_FULL,
  createPrng,
  createQuadrotorModel,
  DEFAULT_WIND_CONFIG,
  detectContact,
  FIXED_TIMESTEP,
  GRAVITY,
  MASS,
  step,
  THRUST_COEFFICIENT,
  vec3,
  type SimState,
  type Vec3,
  type WindConfig,
} from '@aeroforge/sim-core';
import { Ekf } from '@aeroforge/estimation';
import {
  buildSensorRig,
  CascadePidController,
  LqrController,
  Se3Controller,
  SENSOR_TICK,
  type Controller,
} from '@aeroforge/control';
import {
  aircraftCount,
  createLevelWorld,
  CRASH_IMPACT_SPEED,
  referenceForAircraft,
  type LevelSpec,
  type MissionReference,
  type MissionRunRecord,
  type MissionRunSample,
} from '@aeroforge/mission';

export const CONTROLLER_NAMES = ['cascade-pid', 'se3', 'lqr'] as const;

const CONTROLLER_FACTORIES: Readonly<Record<string, () => Controller>> = {
  'cascade-pid': () => new CascadePidController(),
  se3: () => new Se3Controller(),
  lqr: () => new LqrController(),
};

/** 发散阈值（m）：最大偏差超过此值记发散（与旧 bench 口径一致） */
export const DIVERGENCE_THRESHOLD = 10;
/** 完成判定：距终点 ≤ 1 m 且时间 ≥ 参考时长 − 0.75 s */
export const COMPLETION_RADIUS = 1.0;
export const COMPLETION_TIME_MARGIN = 0.75;
/** 采样节拍（物理步数，10 × 5 ms = 0.05 s → 20 Hz） */
const RECORD_EVERY_PHYSICS = 10;
/** 编队各机种子偏移（避免传感器噪声序列相关） */
const FORMATION_SEED_STRIDE = 7919;

export interface SimulateOptions {
  readonly level: LevelSpec;
  readonly controllerName: string;
  /** 基础种子（编队第 i 架实际用 seed + i×7919） */
  readonly seed: number;
  readonly aircraftIndex?: number;
}

export interface SimulatedRun {
  readonly record: MissionRunRecord;
  readonly finalState: SimState;
  readonly diverged: boolean;
}

function controllerFor(name: string): Controller {
  const factory = CONTROLLER_FACTORIES[name];
  if (!factory) throw new Error(`未知控制器 ${name}（支持：${CONTROLLER_NAMES.join(' / ')}）`);
  return factory();
}

function windConfigOf(level: LevelSpec): WindConfig {
  const gust = level.wind.gusts?.[0];
  return {
    ...DEFAULT_WIND_CONFIG,
    meanWind: vec3.vec3(level.wind.mean[0], level.wind.mean[1], level.wind.mean[2]),
    turbulenceIntensity: level.wind.turbulenceSigma,
    ...(gust
      ? {
          gustAmplitude: gust.amplitude,
          gustDuration: gust.duration,
          gustStartTime: gust.t0,
          gustDirection: vec3.normalize(vec3.vec3(gust.direction[0], gust.direction[1], gust.direction[2])),
        }
      : {}),
  };
}

/** 悬停配平初始状态（位置取参考起点，姿态水平，SoC 100%） */
function initialSimState(position: Vec3): SimState {
  const omega = Math.sqrt((MASS * GRAVITY) / (4 * THRUST_COEFFICIENT));
  return {
    time: 0,
    position,
    velocity: vec3.ZERO_VEC3,
    attitude: { w: 1, x: 0, y: 0, z: 0 },
    angularVelocity: vec3.ZERO_VEC3,
    rotorSpeeds: [omega, omega, omega, omega],
    battery: {
      stateOfCharge: 1,
      terminalVoltage: BATTERY_CELL_COUNT * BATTERY_CELL_FULL,
      current: 0,
      protection: 'none',
    },
    wind: { turbulence: vec3.ZERO_VEC3, gust: vec3.ZERO_VEC3 },
  };
}

/** 参考平均 jerk（200 Hz 采样，m/s³）：平滑分项的参考值 */
function referenceAverageJerk(reference: MissionReference, duration: number): number {
  const steps = Math.max(1, Math.round(duration / FIXED_TIMESTEP));
  let total = 0;
  for (let index = 0; index <= steps; index++) {
    total += vec3.length(reference.evaluate(index * FIXED_TIMESTEP).jerk);
  }
  return total / (steps + 1);
}

/**
 * 真值平均 jerk（20 Hz 采样二阶差分，m/s³）。
 * 5 ms 差分会被积分舍入噪声淹没（悬停基线约 5.6 m/s³），20 Hz 差分保留真实机动量级。
 */
function sampleAverageJerk(samples: readonly MissionRunSample[]): number {
  let total = 0;
  let count = 0;
  for (let index = 2; index < samples.length; index++) {
    const current = samples[index]!;
    const previous = samples[index - 1]!;
    const beforePrevious = samples[index - 2]!;
    const dt = current.time - previous.time;
    const previousDt = previous.time - beforePrevious.time;
    if (dt <= 0 || previousDt <= 0) continue;
    const ax = (current.velocity.x - previous.velocity.x) / dt;
    const ay = (current.velocity.y - previous.velocity.y) / dt;
    const az = (current.velocity.z - previous.velocity.z) / dt;
    const previousAx = (previous.velocity.x - beforePrevious.velocity.x) / previousDt;
    const previousAy = (previous.velocity.y - beforePrevious.velocity.y) / previousDt;
    const previousAz = (previous.velocity.z - beforePrevious.velocity.z) / previousDt;
    total += Math.hypot(ax - previousAx, ay - previousAy, az - previousAz) / dt;
    count++;
  }
  return count > 0 ? total / count : 0;
}

/** 跑一架次任务；返回评分输入记录与发散判定 */
export function simulateMission(options: SimulateOptions): SimulatedRun {
  const { level, controllerName, seed } = options;
  const aircraftIndex = options.aircraftIndex ?? 0;
  if (aircraftIndex < 0 || aircraftIndex >= aircraftCount(level)) {
    throw new Error(`飞行器编号 ${aircraftIndex} 超出编队规模 ${aircraftCount(level)}`);
  }
  const actualSeed = seed + aircraftIndex * FORMATION_SEED_STRIDE;
  const reference = referenceForAircraft(level, aircraftIndex);
  const world = createLevelWorld(level);
  const model = createQuadrotorModel({
    enableAerodynamicDrag: true,
    enableBattery: true,
    windConfig: windConfigOf(level),
    prng: createPrng(actualSeed + 5),
  });
  const estimator = new Ekf({ initialPosition: reference.start });
  const controller = controllerFor(controllerName);
  const rig = buildSensorRig(actualSeed, model);
  const simDuration = Math.max(level.durationSeconds, reference.duration);
  const totalTicks = Math.round(simDuration / SENSOR_TICK);
  const capacityMah = level.drone.batteryMah ?? 5000;

  let state = initialSimState(reference.start);
  let control = { thrust: 0, torque: vec3.ZERO_VEC3 };
  let referenceSample = reference.evaluate(0);
  let completionTime: number | null = null;
  let crashed = false;
  let impactSpeed = 0;
  let crashTime: number | null = null;
  let contactCause: 'ground' | 'obstacle' | null = null;
  let scrapeCount = 0;
  let frozen = false;
  let physicsSteps = 0;
  const samples: MissionRunSample[] = [];

  const recordSample = (): void => {
    samples.push({
      time: state.time,
      position: state.position,
      velocity: state.velocity,
      reference: referenceSample.position,
      deviation: vec3.length(vec3.subtract(state.position, referenceSample.position)),
    });
  };
  recordSample();

  for (let tick = 0; tick <= totalTicks && !frozen; tick++) {
    const time = tick * SENSOR_TICK;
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
      referenceSample = reference.evaluate(time);
      control = controller.update(
        estimator.estimate,
        {
          position: referenceSample.position,
          velocity: referenceSample.velocity,
          acceleration: referenceSample.acceleration,
          yaw: referenceSample.yaw,
          yawRate: referenceSample.yawRate,
        },
        FIXED_TIMESTEP,
      );
      estimator.updateExpectedAcceleration(controller.lastCommandedAcceleration);
      state = step(state, control, FIXED_TIMESTEP, model);
      const contact = detectContact(state, world);
      if (contact) {
        impactSpeed = contact.impactSpeed;
        crashTime = contact.time;
        contactCause = contact.cause;
        if (impactSpeed > CRASH_IMPACT_SPEED) crashed = true;
        else scrapeCount++;
        frozen = true;
      }
      if (
        completionTime === null &&
        time >= simDuration - COMPLETION_TIME_MARGIN &&
        vec3.length(vec3.subtract(state.position, reference.goal)) <= COMPLETION_RADIUS
      ) {
        completionTime = time;
      }
      physicsSteps++;
      if (physicsSteps % RECORD_EVERY_PHYSICS === 0 || frozen) recordSample();
    }
  }
  if (samples[samples.length - 1]!.time < state.time) recordSample();
  const maxDeviation = samples.reduce((maximum, sample) => Math.max(maximum, sample.deviation), 0);
  const energyMahUsed = Math.max(0, 1 - state.battery.stateOfCharge) * capacityMah;
  const record: MissionRunRecord = {
    level,
    reference,
    simDuration: state.time,
    samples,
    completionTime,
    crashed,
    impactSpeed,
    crashTime,
    contactCause,
    scrapeCount,
    energyMahUsed,
    averageJerk: sampleAverageJerk(samples),
    referenceAverageJerk: referenceAverageJerk(reference, simDuration),
    maxDeviation,
  };
  return { record, finalState: state, diverged: crashed || maxDeviation > DIVERGENCE_THRESHOLD };
}