/**
 * 磁力计（100 Hz）：机体系地磁场测量，µT。
 * 物理含义：m = S_soft · R_mountᵀ · R(q)ᵀ · B_ned + b_hard + ξ，
 * B_ned 为参考地磁向量（幅值 50 µT、倾角 60°、偏角 0，WMM 中纬度量级）。
 * 附加误差（任务规格）：硬磁偏移 b_hard（常值）、软磁 3×3 矩阵 S_soft、
 * 安装倾角误差 R_mount。默认出厂已标定（零偏移/单位阵/无倾角），
 * 关卡可通过配置注入未标定误差。白噪声 σ = 0.5 µT。
 * 参考：Renaudin et al. 2010（椭球拟合标定模型）；constants.ts 来源标注。
 */

import {
  mat3,
  quat,
  vec3,
  type Mat3,
  type Prng,
  type Quaternion,
  type SimState,
  type Vec3,
} from '@aeroforge/sim-core';
import { Sensor } from './sensor.js';
import {
  MAGNETIC_FIELD_MAGNITUDE,
  MAGNETIC_INCLINATION,
  MAGNETOMETER_FREQUENCY_HZ,
  MAGNETOMETER_NOISE_STD,
} from './constants.js';

export interface MagnetometerMeasurement {
  readonly time: number;
  /** 机体系磁场，µT */
  readonly field: Vec3;
}

export interface MagnetometerOptions {
  readonly prng: Prng;
  /** 参考地磁向量（NED，µT）；缺省由幅值/倾角生成（偏角 0） */
  readonly referenceField?: Vec3;
  /** 硬磁偏移（机体系，µT），默认零（已标定） */
  readonly hardIron?: Vec3;
  /** 软磁矩阵，默认单位阵（已标定） */
  readonly softIron?: Mat3;
  /** 安装倾角误差（body→sensor），默认无 */
  readonly mountingRotation?: Quaternion;
  readonly startTime?: number;
}

/** 由幅值与倾角生成 NED 参考磁场（偏角 0），µT */
export function defaultReferenceField(): Vec3 {
  const horizontal = MAGNETIC_FIELD_MAGNITUDE * Math.cos(MAGNETIC_INCLINATION);
  const vertical = MAGNETIC_FIELD_MAGNITUDE * Math.sin(MAGNETIC_INCLINATION);
  return vec3.vec3(horizontal, 0, vertical);
}

export class Magnetometer extends Sensor<MagnetometerMeasurement> {
  private hardIron: Vec3;
  private readonly softIron: Mat3;
  private readonly mountingInverse: Quaternion;
  readonly referenceField: Vec3;

  constructor(options: MagnetometerOptions) {
    super(options.prng, MAGNETOMETER_FREQUENCY_HZ, options.startTime ?? 0);
    this.referenceField = options.referenceField ?? defaultReferenceField();
    this.hardIron = options.hardIron ?? vec3.ZERO_VEC3;
    this.softIron = options.softIron ?? mat3.IDENTITY_MAT3;
    this.mountingInverse = quat.conjugate(options.mountingRotation ?? quat.IDENTITY_QUATERNION);
  }

  protected measure(trueState: SimState, t: number): MagnetometerMeasurement {
    const fieldBody = quat.rotateVector(quat.conjugate(trueState.attitude), this.referenceField);
    const fieldSensor = quat.rotateVector(this.mountingInverse, fieldBody);
    const distorted = mat3.multiplyVector(this.softIron, fieldSensor);
    const std = MAGNETOMETER_NOISE_STD;
    const noise = vec3.vec3(
      std * this.prng.gaussian(),
      std * this.prng.gaussian(),
      std * this.prng.gaussian(),
    );
    return { time: t, field: vec3.add(vec3.add(distorted, this.hardIron), noise) };
  }

  /** 漂移突变：硬磁偏移三轴同时跳变 magnitude（µT） */
  protected override applyDriftJump(magnitude: number): void {
    this.hardIron = vec3.add(this.hardIron, vec3.vec3(magnitude, magnitude, magnitude));
  }
}