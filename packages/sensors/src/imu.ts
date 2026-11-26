/**
 * IMU（400 Hz）：加速度计比力 + 陀螺角速率，机体系。
 * 物理含义：比力 f_b = R(q)ᵀ(a_ned − g_ned)，g_ned = (0,0,+g)；
 * 悬停时 f_b ≈ (0,0,−g)。真值加速度由注入回调提供（编排器知道控制输入）。
 * 噪声模型（任务规格）：
 *   白噪声 σ_sample = 密度×√fs：加速度 0.02×√400 = 0.4 m/s²，陀螺 0.001×√400 = 0.02 rad/s
 *   零偏一阶随机游走：b += 1e-4·√dt·ξ（连续密度 1e-4 /√s）
 *   开机零偏：每轴均匀分布 ±0.02（构造时抽取一次）
 * 参考：Sola 2017 §5.4（噪声密度→离散方差换算）；datasheet 量级见 constants.ts。
 */

import {
  GRAVITY,
  quat,
  vec3,
  type Prng,
  type SimState,
  type Vec3,
} from '@aeroforge/sim-core';
import { Sensor } from './sensor.js';
import {
  ACCELEROMETER_NOISE_DENSITY,
  BIAS_RANDOM_WALK_DENSITY,
  GYROSCOPE_NOISE_DENSITY,
  IMU_FREQUENCY_HZ,
  TURN_ON_BIAS_LIMIT,
} from './constants.js';

export interface ImuMeasurement {
  readonly time: number;
  /** 比力（机体系），m/s² */
  readonly accelerometer: Vec3;
  /** 角速率（机体系），rad/s */
  readonly gyroscope: Vec3;
}

export interface ImuOptions {
  readonly prng: Prng;
  /** 真值 NED 加速度（含重力以外的合加速度），由编排器注入 */
  readonly accelerationOf: (state: SimState) => Vec3;
  readonly startTime?: number;
}

export class Imu extends Sensor<ImuMeasurement> {
  private accelerometerBias: Vec3;
  private gyroscopeBias: Vec3;
  private readonly accelerationOf: (state: SimState) => Vec3;

  constructor(options: ImuOptions) {
    super(options.prng, IMU_FREQUENCY_HZ, options.startTime ?? 0);
    this.accelerationOf = options.accelerationOf;
    const draw = (): number => (this.prng.next() * 2 - 1) * TURN_ON_BIAS_LIMIT;
    this.accelerometerBias = vec3.vec3(draw(), draw(), draw());
    this.gyroscopeBias = vec3.vec3(draw(), draw(), draw());
  }

  get currentAccelerometerBias(): Vec3 {
    return this.accelerometerBias;
  }

  get currentGyroscopeBias(): Vec3 {
    return this.gyroscopeBias;
  }

  protected measure(trueState: SimState, t: number): ImuMeasurement {
    const dt = 1 / IMU_FREQUENCY_HZ;
    const walkStep = BIAS_RANDOM_WALK_DENSITY * Math.sqrt(dt);
    const walk = (): number => walkStep * this.prng.gaussian();
    this.accelerometerBias = vec3.add(this.accelerometerBias, vec3.vec3(walk(), walk(), walk()));
    this.gyroscopeBias = vec3.add(this.gyroscopeBias, vec3.vec3(walk(), walk(), walk()));
    const accelerationNed = this.accelerationOf(trueState);
    const specificForceNed = vec3.vec3(
      accelerationNed.x,
      accelerationNed.y,
      accelerationNed.z - GRAVITY,
    );
    const specificForceBody = quat.rotateVector(quat.conjugate(trueState.attitude), specificForceNed);
    const accelStd = ACCELEROMETER_NOISE_DENSITY * Math.sqrt(IMU_FREQUENCY_HZ);
    const gyroStd = GYROSCOPE_NOISE_DENSITY * Math.sqrt(IMU_FREQUENCY_HZ);
    const noise = (std: number): Vec3 =>
      vec3.vec3(std * this.prng.gaussian(), std * this.prng.gaussian(), std * this.prng.gaussian());
    return {
      time: t,
      accelerometer: vec3.add(vec3.add(specificForceBody, this.accelerometerBias), noise(accelStd)),
      gyroscope: vec3.add(vec3.add(trueState.angularVelocity, this.gyroscopeBias), noise(gyroStd)),
    };
  }

  /** 漂移突变：加速度计零偏三轴同时跳变 magnitude（m/s²） */
  protected override applyDriftJump(magnitude: number): void {
    this.accelerometerBias = vec3.add(
      this.accelerometerBias,
      vec3.vec3(magnitude, magnitude, magnitude),
    );
  }
}