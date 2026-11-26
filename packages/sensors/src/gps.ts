/**
 * GPS（5 Hz）：NED 位置测量，m + 多普勒速度测量，m/s。
 * 噪声模型（任务规格）：位置白噪声 σ_xy = 0.5 m、σ_z = 1.0 m；
 * 速度白噪声 σ_xy = 0.1 m/s、σ_z = 0.2 m/s（多普勒测速，u-blox 级量级）。
 * 多路径：一阶马尔可夫（OU，τ = 30 s、平稳 σ = 0.1 m，标定初值）三轴独立。
 * 遮挡丢星：从接收机位置沿天顶方向（NED −z）对 world 做视线求交，
 * 命中障碍则无定位（fix = false）；无障碍世界恒可见。
 * 参考：Kaplan & Hegarty 2006（多路径相关时间量级）；PX4 EKF2 GPS 质量门控。
 */

import { vec3, type Prng, type SimState, type Vec3, type World } from '@aeroforge/sim-core';
import { raycast } from '@aeroforge/sim-core';
import { Sensor } from './sensor.js';
import {
  GPS_FREQUENCY_HZ,
  GPS_MULTIPATH_STD,
  GPS_MULTIPATH_TIME_CONSTANT,
  GPS_NOISE_STD_XY,
  GPS_NOISE_STD_Z,
  GPS_VELOCITY_NOISE_STD_XY,
  GPS_VELOCITY_NOISE_STD_Z,
} from './constants.js';

export interface GpsMeasurement {
  readonly time: number;
  readonly fix: boolean;
  /** NED 位置，m（fix = false 时无意义） */
  readonly position: Vec3;
  /** NED 速度（多普勒），m/s（fix = false 时无意义） */
  readonly velocity: Vec3;
}

export interface GpsOptions {
  readonly prng: Prng;
  /** 遮挡判断用世界；缺省无遮挡 */
  readonly world?: World;
  readonly startTime?: number;
}

/** 天顶视线是否被障碍遮挡 */
export function isSkyBlocked(world: World, position: Vec3): boolean {
  const hit = raycast(world, position, vec3.vec3(0, 0, -1), 1000);
  return hit !== null && hit.obstacleIndex >= 0;
}

export class Gps extends Sensor<GpsMeasurement> {
  private multipath: Vec3 = vec3.ZERO_VEC3;
  private readonly world: World | undefined;

  constructor(options: GpsOptions) {
    super(options.prng, GPS_FREQUENCY_HZ, options.startTime ?? 0);
    this.world = options.world;
  }

  protected measure(trueState: SimState, t: number): GpsMeasurement {
    if (this.world && isSkyBlocked(this.world, trueState.position)) {
      return { time: t, fix: false, position: vec3.ZERO_VEC3, velocity: vec3.ZERO_VEC3 };
    }
    const dt = 1 / GPS_FREQUENCY_HZ;
    const decay = Math.exp(-dt / GPS_MULTIPATH_TIME_CONSTANT);
    const drive = GPS_MULTIPATH_STD * Math.sqrt(1 - decay * decay);
    const step = (): number => drive * this.prng.gaussian();
    this.multipath = vec3.vec3(
      decay * this.multipath.x + step(),
      decay * this.multipath.y + step(),
      decay * this.multipath.z + step(),
    );
    const position = vec3.vec3(
      trueState.position.x + this.multipath.x + GPS_NOISE_STD_XY * this.prng.gaussian(),
      trueState.position.y + this.multipath.y + GPS_NOISE_STD_XY * this.prng.gaussian(),
      trueState.position.z + this.multipath.z + GPS_NOISE_STD_Z * this.prng.gaussian(),
    );
    const velocity = vec3.vec3(
      trueState.velocity.x + GPS_VELOCITY_NOISE_STD_XY * this.prng.gaussian(),
      trueState.velocity.y + GPS_VELOCITY_NOISE_STD_XY * this.prng.gaussian(),
      trueState.velocity.z + GPS_VELOCITY_NOISE_STD_Z * this.prng.gaussian(),
    );
    return { time: t, fix: true, position, velocity };
  }

  /** 漂移突变：多路径状态三轴同时跳变 magnitude（m） */
  protected override applyDriftJump(magnitude: number): void {
    this.multipath = vec3.add(this.multipath, vec3.vec3(magnitude, magnitude, magnitude));
  }
}