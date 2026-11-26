/**
 * 真值旁路估计器（任务要求：「关掉 EKF 用真值」对照演示开关）。
 * 与 Ekf 实现同一 StateEstimator 接口；setTruth 喂入真值状态，
 * predict/update 为空操作，输出即真值，协方差迹恒 0。
 */

import { quat, vec3, type SimState } from '@aeroforge/sim-core';
import type { ImuMeasurement } from '@aeroforge/sensors';
import type { EkfEstimate, StateEstimator } from './ekf.js';

export class TruthEstimator implements StateEstimator {
  private truth: SimState | null = null;

  setTruth(state: SimState): void {
    this.truth = state;
  }

  predict(_imu: ImuMeasurement, _dt: number): void {}

  updateGps(_position: ReturnType<typeof vec3.vec3>): void {}

  updateGpsVelocity(_velocity: ReturnType<typeof vec3.vec3>): void {}

  updateBarometer(_altitude: number): void {}

  updateMagnetometer(_fieldBody: ReturnType<typeof vec3.vec3>): void {}

  updateExpectedAcceleration(_acceleration: ReturnType<typeof vec3.vec3>): void {}

  get estimate(): EkfEstimate {
    if (this.truth === null) throw new Error('TruthEstimator：必须先 setTruth 再读取估计');
    return {
      position: this.truth.position,
      velocity: this.truth.velocity,
      attitude: quat.normalize(this.truth.attitude),
      angularVelocity: this.truth.angularVelocity,
      accelerometerBias: vec3.ZERO_VEC3,
      gyroscopeBias: vec3.ZERO_VEC3,
      covarianceTrace: 0,
      positionCovarianceTrace: 0,
      attitudeCovarianceTrace: 0,
      velocityCovarianceTrace: 0,
    };
  }
}