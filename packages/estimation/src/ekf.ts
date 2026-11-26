/**
 * 误差状态 EKF（MEKF）。名义状态 16 分量 [p(3), v(3), q(4), ba(3), bg(3)]，
 * 误差状态 15 维 [δp, δv, δθ, δba, δbg]（四元数误差用 3 维旋转向量，避免奇异性）。
 * 预测：IMU 比力/角速率驱动（400 Hz），F 解析（ekf-jacobians.ts）。
 * 更新：GPS → p（5 Hz）、气压计 → z（50 Hz）、磁力计 → 三维磁场矢量（100 Hz，
 * 序贯标量更新，垂直分量同时约束倾斜与航向）；另在每步预测后融合加速度计重力参考
 * 以约束倾斜，弥补静态下倾斜/零偏弱可观性。
 * 重力参考融合支持外部加速度补偿（updateExpectedAcceleration）：把控制器指令净加速度
 * a_cmd（NED，不含重力）代入比力模型 a_m ≈ Rᵀ(a_cmd − g)，残差退化为
 * Rᵀ(a_true − a_cmd)，消除"倾角-加速度"歧义下的幻影拉拽。闭环实测：无补偿时
 * 机动段（a=1~2 m/s²）EKF 倾角以 a/g≈8.8° 为平衡点被持续拉偏（磁参考场零空间
 * (25,0,43) 无法约束 θx-偏航组合，实测偏航误差≈1.72×倾斜误差，与理论精确吻合），
 * estv 误差 1~2 m/s → 位置环失稳；补偿后残差仅剩跟踪误差（~0.1 m/s²）。
 * 协方差初始化 P0 来源：p 取 GPS 单点 σ（任务规格 0.5/0.5/1.0 m）；
 * v 取 0.1 m/s（PX4 EKF2 初始速度不确定度量级）；姿态倾斜 1°/偏航 5°
 * （PX4 EKF2 初始对准量级）；零偏取开机均匀分布 ±0.02 的方差 界限²/3（任务规格）。
 * 输出协方差迹供前端画不确定度球。参考：Sola 2017；PX4 EKF2 文档。
 */

import {
  GRAVITY,
  mat3,
  quat,
  vec3,
  type Quaternion,
  type Vec3,
} from '@aeroforge/sim-core';
import {
  BAROMETER_NOISE_STD,
  GPS_NOISE_STD_XY,
  GPS_NOISE_STD_Z,
  GPS_VELOCITY_NOISE_STD_XY,
  GPS_VELOCITY_NOISE_STD_Z,
  MAGNETOMETER_NOISE_STD,
  TURN_ON_BIAS_LIMIT,
  defaultReferenceField,
  type ImuMeasurement,
} from '@aeroforge/sensors';
import { add, get, identity, multiply, multiplyVector, trace, transpose, type Matrix } from './matrix.js';
import { buildProcessNoise, buildStateTransition, ERROR_STATE_SIZE, skew } from './ekf-jacobians.js';

/**
 * 重力参考更新噪声基础标准差，m/s²（≈0.14g，水平比力≈0 的悬停/匀速段有效噪声）。
 * 无补偿时的残差 x/y 分量 ≈ 水平比力 f_bh = Rᵀa：机动时非零，会被误读为倾角误差
 * （幻影信号），其稳态平衡点为 a/g 且与噪声强度无关（R 膨胀只改变时间常数，
 * 不改变平衡点）——因此机动段的倾角精度必须靠外部加速度补偿（updateExpectedAcceleration）
 * 消除歧义，而非调大噪声。σ0=1.4 覆盖补偿残差（执行器滞后+阻力 ≈0.1 m/s²）与
 * 悬停噪声（每样本 0.4 m/s²）之间，使 estimation 验收 18 项全部保持通过。
 */
const GRAVITY_REFERENCE_NOISE_STD = 1.4;

export interface EkfEstimate {
  readonly position: Vec3;
  readonly velocity: Vec3;
  readonly attitude: Quaternion;
  /** 角速率估计（陀螺 − 估计零偏），rad/s，机体系 */
  readonly angularVelocity: Vec3;
  readonly accelerometerBias: Vec3;
  readonly gyroscopeBias: Vec3;
  /** 全协方差迹（前端不确定度球） */
  readonly covarianceTrace: number;
  /** 位置子块迹，m² */
  readonly positionCovarianceTrace: number;
  /** 姿态误差子块迹，rad²（诊断：机动段幻影拉拽强度 ∝ P_θθ） */
  readonly attitudeCovarianceTrace: number;
  /** 速度子块迹，m²/s² */
  readonly velocityCovarianceTrace: number;
}

export interface StateEstimator {
  predict(imu: ImuMeasurement, dt: number): void;
  updateGps(position: Vec3): void;
  /**
   * GPS 多普勒速度更新（5 Hz，σ_xy=0.1/σ_z=0.2 m/s）。直接观测速度，
   * 阻断"倾角误差 → 重力误减 → 速度积分偏差 → 控制器错误指令"的闭环
   * 正反馈（位置-only 时该偏差只能被 5 Hz σ0.5m 位置更新间接约束，闭环实测
   * 速度估计误差可达 1.6 m/s，位置失稳至 7 m 极限环）。
   */
  updateGpsVelocity(velocity: Vec3): void;
  updateBarometer(altitude: number): void;
  updateMagnetometer(fieldBody: Vec3): void;
  /**
   * 外部加速度补偿：控制器指令净加速度（NED，不含重力）。供重力参考融合
   * 消除倾角-加速度歧义；缺省 0（无补偿，零加速度假设）。
   */
  updateExpectedAcceleration(acceleration: Vec3): void;
  readonly estimate: EkfEstimate;
}

export interface EkfOptions {
  readonly initialPosition: Vec3;
  readonly initialVelocity?: Vec3;
  readonly initialAttitude?: Quaternion;
  /** 参考地磁向量（NED，µT），缺省同磁力计 */
  readonly magneticField?: Vec3;
}

export class Ekf implements StateEstimator {
  private position: Vec3;
  private velocity: Vec3;
  private attitude: Quaternion;
  private angularVelocity: Vec3 = vec3.ZERO_VEC3;
  private accelerometerBias: Vec3 = vec3.ZERO_VEC3;
  private gyroscopeBias: Vec3 = vec3.ZERO_VEC3;
  private covariance: Matrix;
  private readonly magneticField: Vec3;
  /** 控制器指令净加速度（NED，不含重力），外部加速度补偿用 */
  private expectedAcceleration: Vec3 = vec3.ZERO_VEC3;

  constructor(options: EkfOptions) {
    this.position = options.initialPosition;
    this.velocity = options.initialVelocity ?? vec3.ZERO_VEC3;
    this.attitude = quat.normalize(options.initialAttitude ?? quat.IDENTITY_QUATERNION);
    this.magneticField = options.magneticField ?? defaultReferenceField();
    const p0 = identity(ERROR_STATE_SIZE);
    const degToRad = Math.PI / 180;
    // 开机零偏为均匀分布 ±0.02（imu.ts），方差 = 界限²/3，σ ≈ 0.0115。
    const biasVariance0 = TURN_ON_BIAS_LIMIT ** 2 / 3;
    const diagonal = [
      GPS_NOISE_STD_XY ** 2, GPS_NOISE_STD_XY ** 2, GPS_NOISE_STD_Z ** 2,
      0.1 ** 2, 0.1 ** 2, 0.1 ** 2,
      (1 * degToRad) ** 2, (1 * degToRad) ** 2, (5 * degToRad) ** 2,
      biasVariance0, biasVariance0, biasVariance0,
      biasVariance0, biasVariance0, biasVariance0,
    ];
    diagonal.forEach((value, i) => p0.data[i * ERROR_STATE_SIZE + i] = value);
    this.covariance = p0;
  }

  predict(imu: ImuMeasurement, dt: number): void {
    const omega = vec3.subtract(imu.gyroscope, this.gyroscopeBias);
    this.angularVelocity = omega;
    const accelerationBody = vec3.subtract(imu.accelerometer, this.accelerometerBias);
    const f = buildStateTransition(this.attitude, accelerationBody, omega, dt);
    this.covariance = add(
      multiply(multiply(f, this.covariance), transpose(f)),
      buildProcessNoise(dt),
    );
    const accelerationNed = vec3.add(
      mat3.multiplyVector(quat.toRotationMatrix(this.attitude), accelerationBody),
      vec3.vec3(0, 0, GRAVITY),
    );
    this.position = vec3.add(
      vec3.add(this.position, vec3.scale(this.velocity, dt)),
      vec3.scale(accelerationNed, 0.5 * dt * dt),
    );
    this.velocity = vec3.add(this.velocity, vec3.scale(accelerationNed, dt));
    const omegaNorm = vec3.length(omega);
    if (omegaNorm > 1e-12) {
      this.attitude = quat.normalize(
        quat.multiply(this.attitude, quat.fromAxisAngle(vec3.scale(omega, 1 / omegaNorm), omegaNorm * dt)),
      );
    }
    this.fuseAccelerometerGravity(accelerationBody);
  }

  updateGps(position: Vec3): void {
    const measured = [position.x, position.y, position.z];
    const truth = [this.position.x, this.position.y, this.position.z];
    const variances = [GPS_NOISE_STD_XY ** 2, GPS_NOISE_STD_XY ** 2, GPS_NOISE_STD_Z ** 2];
    for (let axis = 0; axis < 3; axis++) {
      const h = new Float64Array(ERROR_STATE_SIZE);
      h[axis] = 1;
      this.scalarUpdate(h, measured[axis]! - truth[axis]!, variances[axis]!);
    }
  }

  updateGpsVelocity(velocity: Vec3): void {
    const measured = [velocity.x, velocity.y, velocity.z];
    const truth = [this.velocity.x, this.velocity.y, this.velocity.z];
    const variances = [
      GPS_VELOCITY_NOISE_STD_XY ** 2,
      GPS_VELOCITY_NOISE_STD_XY ** 2,
      GPS_VELOCITY_NOISE_STD_Z ** 2,
    ];
    for (let axis = 0; axis < 3; axis++) {
      const h = new Float64Array(ERROR_STATE_SIZE);
      h[3 + axis] = 1;
      this.scalarUpdate(h, measured[axis]! - truth[axis]!, variances[axis]!);
    }
  }

  updateBarometer(altitude: number): void {
    const h = new Float64Array(ERROR_STATE_SIZE);
    h[2] = -1;
    this.scalarUpdate(h, altitude - -this.position.z, BAROMETER_NOISE_STD ** 2);
  }

  updateMagnetometer(fieldBody: Vec3): void {
    // 三维矢量更新：z = m_b，h(x) = R(q)ᵀB_ref。
    // 局部误差 q_true = q̂⊗δq ⇒ h(x) ≈ h(x̂) + [h(x̂)]×δθ，H_δθ = [m_pred]×（解析）。
    // 相比仅取 yaw 的标量伪测量，垂直分量同时约束倾斜，避免倾角 60° 参考场下
    // yaw/倾斜耦合造成的倾斜漂移（标量形式在倾斜场下欠约束）。
    const predicted = mat3.multiplyVector(
      quat.toRotationMatrix(quat.conjugate(this.attitude)),
      this.magneticField,
    );
    const jacobian = skew(predicted);
    const residuals = [
      fieldBody.x - predicted.x,
      fieldBody.y - predicted.y,
      fieldBody.z - predicted.z,
    ];
    for (let axis = 0; axis < 3; axis++) {
      const h = new Float64Array(ERROR_STATE_SIZE);
      for (let j = 0; j < 3; j++) h[6 + j] = jacobian[axis * 3 + j]!;
      this.scalarUpdate(h, residuals[axis]!, MAGNETOMETER_NOISE_STD ** 2);
    }
  }

  updateExpectedAcceleration(acceleration: Vec3): void {
    this.expectedAcceleration = acceleration;
  }

  get estimate(): EkfEstimate {
    return {
      position: this.position,
      velocity: this.velocity,
      attitude: this.attitude,
      angularVelocity: this.angularVelocity,
      accelerometerBias: this.accelerometerBias,
      gyroscopeBias: this.gyroscopeBias,
      covarianceTrace: trace(this.covariance),
      positionCovarianceTrace:
        get(this.covariance, 0, 0) + get(this.covariance, 1, 1) + get(this.covariance, 2, 2),
      attitudeCovarianceTrace:
        get(this.covariance, 6, 6) + get(this.covariance, 7, 7) + get(this.covariance, 8, 8),
      velocityCovarianceTrace:
        get(this.covariance, 3, 3) + get(this.covariance, 4, 4) + get(this.covariance, 5, 5),
    };
  }

  /**
   * 加速度计重力参考更新：零加速度假设下比力 f_b ≈ −Rᵀg，残差 = f_b + Rᵀg，
   * H_δθ = −[Rᵀg]×（局部误差，解析）。仅融合 x/y：z 沿重力方向对倾斜无信息。
   * 直接约束倾斜且与航向解耦，弥补 GPS 位置-only + 磁倾角下倾斜/零偏弱可观性
   * （磁参考场偏角 0 时磁场雅可比秩 2，倾斜_x 与航向仅联合可观）。
   * 外部加速度补偿：有 a_cmd 时比力模型改为 f_b ≈ Rᵀ(a_cmd − g)，残差 =
   * f_b + Rᵀ(g − a_cmd) = Rᵀ(a_true − a_cmd)，消除机动段"倾角-加速度"歧义的
   * 幻影拉拽（无补偿时平衡点 a/g 与噪声强度无关，见 GRAVITY_REFERENCE_NOISE_STD）。
   */
  private fuseAccelerometerGravity(accelerometerBody: Vec3): void {
    // 补偿后的参考向量：Rᵀ(g − a_cmd)，残差 = a_m + 该向量（零补偿时退化 Rᵀg）
    const gravityNed = vec3.vec3(
      -this.expectedAcceleration.x,
      -this.expectedAcceleration.y,
      GRAVITY - this.expectedAcceleration.z,
    );
    const gravityBody = mat3.multiplyVector(
      quat.toRotationMatrix(quat.conjugate(this.attitude)),
      gravityNed,
    );
    const residual = vec3.add(accelerometerBody, gravityBody);
    const rows = [
      [0, gravityBody.z, -gravityBody.y],
      [-gravityBody.z, 0, gravityBody.x],
    ];
    const variance = GRAVITY_REFERENCE_NOISE_STD ** 2;
    const residuals = [residual.x, residual.y];
    for (let axis = 0; axis < 2; axis++) {
      const h = new Float64Array(ERROR_STATE_SIZE);
      for (let j = 0; j < 3; j++) h[6 + j] = rows[axis]![j]!;
      this.scalarUpdate(h, residuals[axis]!, variance);
    }
  }

  /** 标量更新（GPS 三轴按对角 R 拆成三次序贯标量更新，等价且免矩阵求逆） */
  private scalarUpdate(h: Float64Array, residual: number, variance: number): void {
    const p = this.covariance;
    const ph = multiplyVector(p, h);
    let s = variance;
    for (let i = 0; i < ERROR_STATE_SIZE; i++) s += h[i]! * ph[i]!;
    const gain = ph.map((value) => value / s);
    const hp = new Float64Array(ERROR_STATE_SIZE);
    for (let j = 0; j < ERROR_STATE_SIZE; j++) {
      let sum = 0;
      for (let i = 0; i < ERROR_STATE_SIZE; i++) sum += h[i]! * p.data[i * ERROR_STATE_SIZE + j]!;
      hp[j] = sum;
    }
    for (let i = 0; i < ERROR_STATE_SIZE; i++) {
      for (let j = 0; j < ERROR_STATE_SIZE; j++) {
        p.data[i * ERROR_STATE_SIZE + j]! -= gain[i]! * hp[j]!;
      }
    }
    for (let i = 0; i < ERROR_STATE_SIZE; i++) {
      for (let j = i + 1; j < ERROR_STATE_SIZE; j++) {
        const mean = (p.data[i * ERROR_STATE_SIZE + j]! + p.data[j * ERROR_STATE_SIZE + i]!) / 2;
        p.data[i * ERROR_STATE_SIZE + j] = mean;
        p.data[j * ERROR_STATE_SIZE + i] = mean;
      }
    }
    this.inject(gain.map((value) => value * residual));
  }

  private inject(delta: Float64Array): void {
    this.position = vec3.add(this.position, vec3.vec3(delta[0]!, delta[1]!, delta[2]!));
    this.velocity = vec3.add(this.velocity, vec3.vec3(delta[3]!, delta[4]!, delta[5]!));
    const theta = vec3.vec3(delta[6]!, delta[7]!, delta[8]!);
    const thetaNorm = vec3.length(theta);
    if (thetaNorm > 1e-12) {
      this.attitude = quat.normalize(
        quat.multiply(this.attitude, quat.fromAxisAngle(vec3.scale(theta, 1 / thetaNorm), thetaNorm)),
      );
    }
    this.accelerometerBias = vec3.add(this.accelerometerBias, vec3.vec3(delta[9]!, delta[10]!, delta[11]!));
    this.gyroscopeBias = vec3.add(this.gyroscopeBias, vec3.vec3(delta[12]!, delta[13]!, delta[14]!));
  }
}