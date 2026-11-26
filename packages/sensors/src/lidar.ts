/**
 * LiDAR（10 Hz）：720 条水平射线 360° 扫描，复用 sim-core world.raycast。
 * 射线在机体系 xy 平面均匀分布（0.5° 步进），经 R(q) 转到 NED 求交。
 * 噪声 σ = 0.02 m（任务规格，仅命中时叠加）；未命中记 Infinity；量程 50 m。
 * 参考：slab 求交见 sim-core/world.ts（Kay & Kajiya 1986）。
 */

import {
  quat,
  raycast,
  vec3,
  type Prng,
  type SimState,
  type World,
} from '@aeroforge/sim-core';
import { Sensor } from './sensor.js';
import {
  LIDAR_FREQUENCY_HZ,
  LIDAR_MAX_RANGE,
  LIDAR_NOISE_STD,
  LIDAR_RAY_COUNT,
} from './constants.js';

export interface LidarMeasurement {
  readonly time: number;
  /** 距离，m；Infinity = 未命中 */
  readonly ranges: Float64Array;
  /** 相邻射线夹角，rad */
  readonly angleIncrement: number;
  readonly maxRange: number;
}

export interface LidarOptions {
  readonly prng: Prng;
  readonly world: World;
  readonly startTime?: number;
}

export class Lidar extends Sensor<LidarMeasurement> {
  private readonly world: World;
  private rangeBias = 0;

  constructor(options: LidarOptions) {
    super(options.prng, LIDAR_FREQUENCY_HZ, options.startTime ?? 0);
    this.world = options.world;
  }

  protected measure(trueState: SimState, t: number): LidarMeasurement {
    const ranges = new Float64Array(LIDAR_RAY_COUNT);
    const angleIncrement = (2 * Math.PI) / LIDAR_RAY_COUNT;
    for (let i = 0; i < LIDAR_RAY_COUNT; i++) {
      const angle = i * angleIncrement;
      const directionBody = vec3.vec3(Math.cos(angle), Math.sin(angle), 0);
      const directionNed = quat.rotateVector(trueState.attitude, directionBody);
      const hit = raycast(this.world, trueState.position, directionNed, LIDAR_MAX_RANGE);
      ranges[i] =
        hit === null
          ? Infinity
          : Math.max(0, hit.distance + this.rangeBias + LIDAR_NOISE_STD * this.prng.gaussian());
    }
    return { time: t, ranges, angleIncrement, maxRange: LIDAR_MAX_RANGE };
  }

  /** 漂移突变：距离偏置跳变 magnitude（m） */
  protected override applyDriftJump(magnitude: number): void {
    this.rangeBias += magnitude;
  }
}