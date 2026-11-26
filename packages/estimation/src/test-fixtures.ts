/**
 * 验收测试共用：运动学轨迹真值 + 传感器套件 + 场景运行器（仅测试使用）。
 * 真值自洽约定：姿态由推力方向构造——body −z 对齐 (a − g)，即给定水平加速度 a，
 * 四旋翼必须有相应倾角（atan(a/g) 量级），机头水平投影对齐速度方向（航向）。
 * 这样加速度计读数恰为 (0,0,−|a−g|)，与真实四旋翼比力一致（imu.ts §f_b 定义）。
 */

import {
  createPrng,
  createWorld,
  GRAVITY,
  mat3,
  quat,
  vec3,
  type Quaternion,
  type SimState,
  type Vec3,
  type World,
} from '@aeroforge/sim-core';
import { Barometer, Gps, Imu, Magnetometer } from '@aeroforge/sensors';
import { TruthEstimator, type StateEstimator } from './index.js';

export interface Trajectory {
  stateAt(t: number): SimState;
  /** NED 净加速度（含重力抵消后的合加速度），供 IMU 比力换算 */
  accelerationAt(t: number): Vec3;
}

/** NED 重力向量（z 向下为正） */
const GRAVITY_NED: Vec3 = { x: 0, y: 0, z: GRAVITY };

function baseState(t: number, position: Vec3, velocity: Vec3, attitude: Quaternion, angularVelocity: Vec3): SimState {
  return {
    time: t,
    position,
    velocity,
    attitude,
    angularVelocity,
    rotorSpeeds: [655.8869372416077, 655.8869372416077, 655.8869372416077, 655.8869372416077],
    battery: { stateOfCharge: 1, terminalVoltage: 16.8, current: 0, protection: 'none' },
    wind: { turbulence: vec3.ZERO_VEC3, gust: vec3.ZERO_VEC3 },
  };
}

/**
 * 由推力方向与航向构造姿态：b3 = −ŝ（body z 指向推力反方向），
 * b1 = normalize(f − (f·b3)b3)（机头尽量贴航向且 ⊥ b3），b2 = b3 × b1。
 * R 的列向量为 [b1 b2 b3]，行向量按列拼装。倾角 = atan(|ŝ 水平分量|/|ŝ_z|)，
 * |a| ≪ g 时近似 atan(|a|/g)。
 */
function attitudeFromThrustAndYaw(thrustDirection: Vec3, yaw: number): Quaternion {
  const b3 = vec3.negate(thrustDirection);
  const forward = vec3.vec3(Math.cos(yaw), Math.sin(yaw), 0);
  const b1 = vec3.normalize(vec3.subtract(forward, vec3.scale(b3, vec3.dot(forward, b3))));
  const b2 = vec3.cross(b3, b1);
  const rotation = mat3.fromRows(
    vec3.vec3(b1.x, b2.x, b3.x),
    vec3.vec3(b1.y, b2.y, b3.y),
    vec3.vec3(b1.z, b2.z, b3.z),
  );
  return quat.fromRotationMatrix(rotation);
}

/** 静态悬停：高度 2 m，姿态水平朝北，加速度零 */
export function staticTrajectory(): Trajectory {
  return {
    stateAt: (t) => baseState(t, vec3.vec3(0, 0, -2), vec3.ZERO_VEC3, quat.IDENTITY_QUATERNION, vec3.ZERO_VEC3),
    accelerationAt: () => vec3.ZERO_VEC3,
  };
}

/**
 * 8 字（lemniscate）：x = A·sinθ，y = (A/2)·sin2θ。
 * 位置/速度保持运动学解析式不变；姿态由推力方向 (a − g) 与速度航向构造，
 * 角速率由姿态中心差分（δ=1e-4 s，误差 O(δ²) ≈ 1e-8 rad/s，远小于陀螺噪声）。
 */
export function figureEightTrajectory(radius = 5, period = 20, altitude = 2): Trajectory {
  const omega = (2 * Math.PI) / period;
  const accelerationAt = (t: number): Vec3 => {
    const theta = omega * t;
    return vec3.vec3(-radius * omega * omega * Math.sin(theta), -2 * radius * omega * omega * Math.sin(2 * theta), 0);
  };
  const kinematicAt = (t: number): { position: Vec3; velocity: Vec3 } => {
    const theta = omega * t;
    return {
      position: vec3.vec3(radius * Math.sin(theta), (radius / 2) * Math.sin(2 * theta), -altitude),
      velocity: vec3.vec3(radius * omega * Math.cos(theta), radius * omega * Math.cos(2 * theta), 0),
    };
  };
  const attitudeAt = (t: number): Quaternion => {
    const { velocity } = kinematicAt(t);
    const thrustDirection = vec3.normalize(vec3.subtract(accelerationAt(t), GRAVITY_NED));
    return attitudeFromThrustAndYaw(thrustDirection, Math.atan2(velocity.y, velocity.x));
  };
  const alignSign = (candidate: Quaternion, reference: Quaternion): Quaternion => {
    const dot = candidate.w * reference.w + candidate.x * reference.x + candidate.y * reference.y + candidate.z * reference.z;
    return dot < 0
      ? { w: -candidate.w, x: -candidate.x, y: -candidate.y, z: -candidate.z }
      : candidate;
  };
  const angularVelocityAt = (t: number): Vec3 => {
    const delta = 1e-4;
    const q0 = attitudeAt(t);
    const qPlus = alignSign(attitudeAt(t + delta), q0);
    const qMinus = alignSign(attitudeAt(t - delta), q0);
    const derivative: Quaternion = {
      w: (qPlus.w - qMinus.w) / (2 * delta),
      x: (qPlus.x - qMinus.x) / (2 * delta),
      y: (qPlus.y - qMinus.y) / (2 * delta),
      z: (qPlus.z - qMinus.z) / (2 * delta),
    };
    // q̇ = ½ q ⊗ (0, ω) ⇒ (0, ω) = 2 q* ⊗ q̇
    const omegaQuat = quat.multiply(quat.conjugate(q0), derivative);
    return vec3.scale(vec3.vec3(omegaQuat.x, omegaQuat.y, omegaQuat.z), 2);
  };
  return {
    stateAt: (t) => {
      const { position, velocity } = kinematicAt(t);
      return baseState(t, position, velocity, attitudeAt(t), angularVelocityAt(t));
    },
    accelerationAt,
  };
}

export interface SensorRig {
  readonly trajectory: Trajectory;
  readonly imu: Imu;
  readonly magnetometer: Magnetometer;
  readonly barometer: Barometer;
  readonly gps: Gps;
}

export function createSensorRig(seed: number, trajectory: Trajectory, world: World = createWorld()): SensorRig {
  return {
    trajectory,
    imu: new Imu({ prng: createPrng(seed + 1), accelerationOf: (s) => trajectory.accelerationAt(s.time) }),
    magnetometer: new Magnetometer({ prng: createPrng(seed + 2) }),
    barometer: new Barometer({ prng: createPrng(seed + 3) }),
    gps: new Gps({ prng: createPrng(seed + 4), world }),
  };
}

export interface ScenarioSample {
  readonly time: number;
  readonly positionError: number;
  readonly attitudeErrorDeg: number;
}

export interface ScenarioOptions {
  readonly gpsOutage?: { readonly start: number; readonly end: number };
  readonly recordInterval?: number;
}

export function attitudeErrorDeg(estimated: { w: number; x: number; y: number; z: number }, truth: { w: number; x: number; y: number; z: number }): number {
  const dot = Math.abs(estimated.w * truth.w + estimated.x * truth.x + estimated.y * truth.y + estimated.z * truth.z);
  return (2 * Math.acos(Math.min(1, dot)) * 180) / Math.PI;
}

/** 400 Hz 主循环：IMU 预测 + 各传感器更新；返回按 recordInterval 采样的误差序列 */
export function runScenario(
  estimator: StateEstimator,
  rig: SensorRig,
  duration: number,
  options: ScenarioOptions = {},
): ScenarioSample[] {
  const tick = 1 / 400;
  const recordInterval = options.recordInterval ?? 0.1;
  const samples: ScenarioSample[] = [];
  let nextRecord = 0;
  const steps = Math.round(duration / tick);
  for (let i = 0; i < steps; i++) {
    const t = i * tick;
    const state = rig.trajectory.stateAt(t);
    if (estimator instanceof TruthEstimator) estimator.setTruth(state);
    const outage = options.gpsOutage;
    rig.gps.setEnabled(!(outage && t >= outage.start && t < outage.end));
    const imu = rig.imu.sample(state, t);
    if (imu) estimator.predict(imu, tick);
    const mag = rig.magnetometer.sample(state, t);
    if (mag) estimator.updateMagnetometer(mag.field);
    const baro = rig.barometer.sample(state, t);
    if (baro) estimator.updateBarometer(baro.altitude);
    const gps = rig.gps.sample(state, t);
    if (gps && gps.fix) estimator.updateGps(gps.position);
    if (t + 1e-9 >= nextRecord) {
      const estimate = estimator.estimate;
      samples.push({
        time: t,
        positionError: vec3.length(vec3.subtract(estimate.position, state.position)),
        attitudeErrorDeg: attitudeErrorDeg(estimate.attitude, state.attitude),
      });
      nextRecord += recordInterval;
    }
  }
  return samples;
}
