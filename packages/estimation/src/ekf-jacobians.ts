/**
 * EKF 解析雅可比与过程噪声（误差状态 15 维，局部/机体系误差约定）。
 * 误差状态 δx = [δp(3), δv(3), δθ(3), δba(3), δbg(3)]，q_true = q_nom ⊗ δq。
 * 连续时间误差动力学（Sola 2017, Quaternion kinematics for the ESKF, §5.3–5.4）：
 *   δp' = δv
 *   δv' = −R(q)[a_b]× δθ − R(q) δba + 加速度白噪声
 *   δθ' = −[ω_b]× δθ − δbg + 陀螺白噪声
 *   δba' = 零偏随机游走；δbg' = 同
 * 离散化：δp/δv/δba 块用一阶 dt；δθ 自转块用精确旋转 R(−ω_b·dt)。
 * Q 由连续噪声密度积分：Q_v = σ_a²·dt·I，Q_θ = σ_g²·dt·I，
 * Q_ba = Q_bg = σ_rw²·dt·I（Sola 2017 §5.4.1；密度取值见 sensors/constants.ts）。
 * 全部解析求导，无数值差分（任务要求）。
 */

import { mat3, quat, vec3, type Mat3, type Quaternion, type Vec3 } from '@aeroforge/sim-core';
import {
  ACCELEROMETER_NOISE_DENSITY,
  BIAS_RANDOM_WALK_DENSITY,
  GYROSCOPE_NOISE_DENSITY,
} from '@aeroforge/sensors';
import { identity, set, zeros, type Matrix } from './matrix.js';

export const ERROR_STATE_SIZE = 15;

/** 反对称矩阵 [v]× */
export function skew(v: Vec3): Mat3 {
  return mat3.fromRows(
    vec3.vec3(0, -v.z, v.y),
    vec3.vec3(v.z, 0, -v.x),
    vec3.vec3(-v.y, v.x, 0),
  );
}

function writeBlock(target: Matrix, rowOffset: number, colOffset: number, block: Mat3, scale: number): void {
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      set(target, rowOffset + i, colOffset + j, scale * block[i * 3 + j]!);
    }
  }
}

/** 状态转移雅可比 F（15×15，解析） */
export function buildStateTransition(
  attitude: Quaternion,
  accelerationBody: Vec3,
  angularVelocityBody: Vec3,
  dt: number,
): Matrix {
  const f = identity(ERROR_STATE_SIZE);
  const rotation = quat.toRotationMatrix(attitude);
  for (let i = 0; i < 3; i++) set(f, i, 3 + i, dt);
  writeBlock(f, 3, 6, mat3.multiply(rotation, skew(accelerationBody)), -dt);
  writeBlock(f, 3, 9, rotation, -dt);
  const omegaNorm = vec3.length(angularVelocityBody);
  const attitudeBlock =
    omegaNorm > 1e-12
      ? quat.toRotationMatrix(
          quat.fromAxisAngle(vec3.scale(angularVelocityBody, 1 / omegaNorm), -omegaNorm * dt),
        )
      : mat3.IDENTITY_MAT3;
  writeBlock(f, 6, 6, attitudeBlock, 1);
  for (let i = 0; i < 3; i++) set(f, 6 + i, 12 + i, -dt);
  return f;
}

/** 过程噪声 Q（15×15，对角；连续密度×dt） */
export function buildProcessNoise(dt: number): Matrix {
  const q = zeros(ERROR_STATE_SIZE, ERROR_STATE_SIZE);
  const velocityVariance = ACCELEROMETER_NOISE_DENSITY ** 2 * dt;
  const attitudeVariance = GYROSCOPE_NOISE_DENSITY ** 2 * dt;
  const biasVariance = BIAS_RANDOM_WALK_DENSITY ** 2 * dt;
  for (let i = 0; i < 3; i++) {
    set(q, 3 + i, 3 + i, velocityVariance);
    set(q, 6 + i, 6 + i, attitudeVariance);
    set(q, 9 + i, 9 + i, biasVariance);
    set(q, 12 + i, 12 + i, biasVariance);
  }
  return q;
}