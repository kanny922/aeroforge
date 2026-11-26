/**
 * 光流（30 Hz）：下视相机地面纹理角速率测量，rad/s（机体系）。
 * 物理含义（小角度近似）：视线旋转率 ≈ v_body_xy / h，h 为离地高度。
 * 约定：输出 (v_bx/h, v_by/h, 0)，即地面特征相对机体的视线角速率分量；
 * 使用方需自行补偿机体旋转（本模型输出含平移分量，不含 ω 补偿项）。
 * 噪声 σ = 0.02 rad/s（任务规格）。失效条件（任务规格）：
 * 离地高度 < 0.5 m 或地面纹理缺失 → quality = 0（测量不可用）。
 * 参考：Honegger et al. 2013（PX4Flow）；Santamaria-Navarro 2017 光流量测模型。
 */

import {
  groundHeightAt,
  quat,
  vec3,
  type Prng,
  type SimState,
  type Vec3,
  type World,
} from '@aeroforge/sim-core';
import { Sensor } from './sensor.js';
import {
  OPTICAL_FLOW_FREQUENCY_HZ,
  OPTICAL_FLOW_MIN_ALTITUDE,
  OPTICAL_FLOW_NOISE_STD,
} from './constants.js';

export interface OpticalFlowMeasurement {
  readonly time: number;
  /** 视线角速率（机体系），rad/s */
  readonly angularRate: Vec3;
  /** 1 = 有效，0 = 失效（低高度 / 无纹理） */
  readonly quality: number;
  /** 离地高度，m */
  readonly altitude: number;
}

export interface OpticalFlowOptions {
  readonly prng: Prng;
  readonly world: World;
  /** 地面纹理可用性（按水平位置查询）；缺省处处有纹理 */
  readonly hasTexture?: (x: number, y: number) => boolean;
  readonly startTime?: number;
}

export class OpticalFlow extends Sensor<OpticalFlowMeasurement> {
  private readonly world: World;
  private readonly hasTexture: (x: number, y: number) => boolean;
  private bias: Vec3 = vec3.ZERO_VEC3;

  constructor(options: OpticalFlowOptions) {
    super(options.prng, OPTICAL_FLOW_FREQUENCY_HZ, options.startTime ?? 0);
    this.world = options.world;
    this.hasTexture = options.hasTexture ?? ((): boolean => true);
  }

  protected measure(trueState: SimState, t: number): OpticalFlowMeasurement {
    const altitude = groundHeightAt(this.world, trueState.position.x, trueState.position.y) - trueState.position.z;
    const textureAvailable = this.hasTexture(trueState.position.x, trueState.position.y);
    if (altitude < OPTICAL_FLOW_MIN_ALTITUDE || !textureAvailable) {
      return { time: t, angularRate: vec3.ZERO_VEC3, quality: 0, altitude };
    }
    const velocityBody = quat.rotateVector(quat.conjugate(trueState.attitude), trueState.velocity);
    const std = OPTICAL_FLOW_NOISE_STD;
    const angularRate = vec3.vec3(
      velocityBody.x / altitude + this.bias.x + std * this.prng.gaussian(),
      velocityBody.y / altitude + this.bias.y + std * this.prng.gaussian(),
      0,
    );
    return { time: t, angularRate, quality: 1, altitude };
  }

  /** 漂移突变：角速率偏置 x/y 跳变 magnitude（rad/s） */
  protected override applyDriftJump(magnitude: number): void {
    this.bias = vec3.add(this.bias, vec3.vec3(magnitude, magnitude, 0));
  }
}