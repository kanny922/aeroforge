/**
 * 气压计（50 Hz）：相对地面高度测量，m。
 * 物理含义：h_meas = −p.z + b_markov + b_temp + ξ。
 * 噪声模型（任务规格）：白噪声 σ = 0.3 m；
 * 温度漂移：b_temp 按速率线性累积（默认 0.0005 m/s，标定初值）；
 * 慢变：一阶马尔可夫（OU）b' = a·b + σ_m√(1−a²)·ξ，a = e^(−dt/τ)，
 * τ = 100 s、平稳 σ_m = 0.1 m（标定初值）。
 * 参考：PX4 EKF2 气压偏置建模思路；Beard & McLain 2012（气压高度噪声量级）。
 */

import type { Prng, SimState } from '@aeroforge/sim-core';
import { Sensor } from './sensor.js';
import {
  BAROMETER_FREQUENCY_HZ,
  BAROMETER_MARKOV_STD,
  BAROMETER_MARKOV_TIME_CONSTANT,
  BAROMETER_NOISE_STD,
  BAROMETER_TEMPERATURE_DRIFT_RATE,
} from './constants.js';

export interface BarometerMeasurement {
  readonly time: number;
  /** 相对地面高度，m */
  readonly altitude: number;
}

export interface BarometerOptions {
  readonly prng: Prng;
  /** 温度漂移速率，m/s；0 = 关闭 */
  readonly temperatureDriftRate?: number;
  readonly startTime?: number;
}

export class Barometer extends Sensor<BarometerMeasurement> {
  private markovBias = 0;
  private temperatureBias = 0;
  private readonly temperatureDriftRate: number;

  constructor(options: BarometerOptions) {
    super(options.prng, BAROMETER_FREQUENCY_HZ, options.startTime ?? 0);
    this.temperatureDriftRate = options.temperatureDriftRate ?? BAROMETER_TEMPERATURE_DRIFT_RATE;
  }

  protected measure(trueState: SimState, t: number): BarometerMeasurement {
    const dt = 1 / BAROMETER_FREQUENCY_HZ;
    const decay = Math.exp(-dt / BAROMETER_MARKOV_TIME_CONSTANT);
    const drive = BAROMETER_MARKOV_STD * Math.sqrt(1 - decay * decay);
    this.markovBias = decay * this.markovBias + drive * this.prng.gaussian();
    this.temperatureBias += this.temperatureDriftRate * dt;
    const altitude =
      -trueState.position.z +
      this.markovBias +
      this.temperatureBias +
      BAROMETER_NOISE_STD * this.prng.gaussian();
    return { time: t, altitude };
  }

  /** 漂移突变：慢变偏置跳变 magnitude（m） */
  protected override applyDriftJump(magnitude: number): void {
    this.markovBias += magnitude;
  }
}