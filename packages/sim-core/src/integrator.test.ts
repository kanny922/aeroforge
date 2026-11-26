import { test } from 'node:test';
import assert from 'node:assert/strict';
import { integrateTranslation, integrateAttitude, step } from './integrator.js';
import { vec3, ZERO_VEC3, length, subtract, type Vec3 } from './math/vec3.js';
import { IDENTITY_QUATERNION, norm, toRotationMatrix } from './math/quat.js';
import { multiplyVector } from './math/mat3.js';
import { rotationalAcceleration } from './rigidbody.js';
import { INERTIA_MATRIX } from './quadrotor.js';
import { GRAVITY, FIXED_TIMESTEP } from './constants.js';
import type { DynamicsModel, SimState } from './types.js';

function makeState(): SimState {
  return {
    time: 0,
    position: ZERO_VEC3,
    velocity: ZERO_VEC3,
    attitude: IDENTITY_QUATERNION,
    angularVelocity: ZERO_VEC3,
    rotorSpeeds: [0, 0, 0, 0],
    battery: { stateOfCharge: 1, terminalVoltage: 16.8, current: 0, protection: 'none' },
    wind: { turbulence: ZERO_VEC3, gust: ZERO_VEC3 },
  };
}

/** 仅重力的质点模型（自由落体基准） */
const freeFallModel: DynamicsModel = {
  acceleration: () => vec3(0, 0, GRAVITY),
  angularAcceleration: () => ZERO_VEC3,
  updateInternal: (s) => ({ rotorSpeeds: s.rotorSpeeds, battery: s.battery, wind: s.wind }),
};

test('RK4 自由落体 1s：位移 = g/2 = 4.903325 m（常加速度精确）', () => {
  let state = makeState();
  const control = { thrust: 0, torque: ZERO_VEC3 };
  for (let i = 0; i < 200; i++) state = step(state, control, FIXED_TIMESTEP, freeFallModel);
  assert.ok(Math.abs(state.position.z - GRAVITY / 2) < 1e-9, `z=${state.position.z}`);
  assert.ok(Math.abs(state.velocity.z - GRAVITY) < 1e-9);
});

test('RK4 谐振子 60s 能量漂移 < 0.5%', () => {
  // ẍ = −x（m=1, k=1），E = ½v² + ½x²
  const energy = (x: number, v: number): number => 0.5 * v * v + 0.5 * x * x;
  let p = vec3(1, 0, 0);
  let v = ZERO_VEC3;
  const initial = energy(p.x, v.x);
  for (let i = 0; i < 12000; i++) {
    const r = integrateTranslation(p, v, FIXED_TIMESTEP, (pos) => vec3(-pos.x, 0, 0));
    p = r.position;
    v = r.velocity;
  }
  const drift = Math.abs(energy(p.x, v.x) - initial) / initial;
  assert.ok(drift < 0.005, `drift=${drift}`);
});

test('姿态子步：无力矩自旋 ω 恒定、q 模长恒 1', () => {
  let attitude = IDENTITY_QUATERNION;
  let omega = vec3(0.3, -0.5, 1.1);
  for (let i = 0; i < 2000; i++) {
    const r = integrateAttitude(attitude, omega, () => ZERO_VEC3, FIXED_TIMESTEP, 0);
    attitude = r.attitude;
    omega = r.angularVelocity;
    assert.ok(Math.abs(norm(attitude) - 1) < 1e-12);
  }
  assert.equal(length(omega), Math.sqrt(0.3 * 0.3 + 0.5 * 0.5 + 1.1 * 1.1));
});

test('step 纯函数：不修改入参，同输入逐位相同', () => {
  const state = makeState();
  const control = { thrust: 0, torque: ZERO_VEC3 };
  const a = step(state, control, FIXED_TIMESTEP, freeFallModel);
  const b = step(state, control, FIXED_TIMESTEP, freeFallModel);
  assert.deepEqual(a, b);
  assert.equal(state.position.z, 0);
  assert.equal(state.time, 0);
});

/** 无力矩刚体模型：α = J⁻¹(−ω×Jω)（欧拉方程陀螺项，真实动力学） */
const torqueFreeModel: DynamicsModel = {
  acceleration: () => ZERO_VEC3,
  angularAcceleration: (s) => rotationalAcceleration(INERTIA_MATRIX, s.angularVelocity, ZERO_VEC3),
  updateInternal: (s) => ({ rotorSpeeds: s.rotorSpeeds, battery: s.battery, wind: s.wind }),
};

test('无力矩自由旋转 10s：空间系角动量漂移 < 1e-3，转动动能漂移 < 2e-3（benchmark §6.2）', () => {
  let state: SimState = { ...makeState(), angularVelocity: vec3(3, 1, 0.5) };
  const angularMomentum = (s: SimState): Vec3 =>
    multiplyVector(toRotationMatrix(s.attitude), multiplyVector(INERTIA_MATRIX, s.angularVelocity));
  const kineticEnergy = (s: SimState): number => {
    const jw = multiplyVector(INERTIA_MATRIX, s.angularVelocity);
    return 0.5 * (s.angularVelocity.x * jw.x + s.angularVelocity.y * jw.y + s.angularVelocity.z * jw.z);
  };
  const initialMomentum = angularMomentum(state);
  const initialEnergy = kineticEnergy(state);
  const control = { thrust: 0, torque: ZERO_VEC3 };
  for (let i = 0; i < 2000; i++) state = step(state, control, FIXED_TIMESTEP, torqueFreeModel);
  const momentumDrift = length(subtract(angularMomentum(state), initialMomentum)) / length(initialMomentum);
  const energyDrift = Math.abs(kineticEnergy(state) - initialEnergy) / initialEnergy;
  assert.ok(momentumDrift < 1e-3, `角动量漂移=${momentumDrift}`);
  assert.ok(energyDrift < 2e-3, `转动动能漂移=${energyDrift}`);
});

/** 积分 2s 后姿态与细步长参考解的夹角误差（°）。参考步长 5e-5，同构方法。 */
function attitudeErrorAfter2sDeg(
  dt: number,
  omegaAt: (t: number) => Vec3,
  alphaAt: (t: number) => Vec3,
): number {
  const steps = Math.round(2 / dt);
  let q = IDENTITY_QUATERNION;
  let omega = omegaAt(0);
  for (let i = 0; i < steps; i++) {
    const r = integrateAttitude(q, omega, (_w, t) => alphaAt(t), dt, i * dt);
    q = r.attitude;
    omega = r.angularVelocity;
  }
  const referenceDt = 5e-5;
  const referenceSteps = Math.round(2 / referenceDt);
  let qRef = IDENTITY_QUATERNION;
  let omegaRef = omegaAt(0);
  for (let i = 0; i < referenceSteps; i++) {
    const r = integrateAttitude(qRef, omegaRef, (_w, t) => alphaAt(t), referenceDt, i * referenceDt);
    qRef = r.attitude;
    omegaRef = r.angularVelocity;
  }
  const dot = Math.abs(q.w * qRef.w + q.x * qRef.x + q.y * qRef.y + q.z * qRef.z);
  return (2 * Math.acos(Math.min(1, dot)) * 180) / Math.PI;
}

/** ω=(8cos3t, 5sin2t, 2cos t) 及其解析导数 */
const varyingOmega = (t: number): Vec3 => vec3(8 * Math.cos(3 * t), 5 * Math.sin(2 * t), 2 * Math.cos(t));
const varyingAlpha = (t: number): Vec3 => vec3(-24 * Math.sin(3 * t), 10 * Math.cos(2 * t), -2 * Math.sin(t));

test('变角速率收敛阶 ≥ 1.8（ω=(8cos3t, 5sin2t, 2cos t)，benchmark §6.2）', () => {
  const errors = [0.02, 0.01, 0.005, 0.0025].map((dt) => attitudeErrorAfter2sDeg(dt, varyingOmega, varyingAlpha));
  const order = Math.log2(errors[2]! / errors[3]!);
  assert.ok(order >= 1.8, `收敛阶=${order}（误差 ${errors.map((e) => e.toExponential(2)).join(' / ')}°）`);
});

test('ω 峰值 9 rad/s、Δt=5ms、2s 姿态累积误差 < 0.6°（benchmark §6.2）', () => {
  // 同一变角速率形态，缩放到峰值恰为 9 rad/s
  const peak = Math.sqrt(8 * 8 + 5 * 5 + 2 * 2);
  const scale = 9 / peak;
  const omegaAt = (t: number): Vec3 => {
    const w = varyingOmega(t);
    return vec3(w.x * scale, w.y * scale, w.z * scale);
  };
  const alphaAt = (t: number): Vec3 => {
    const a = varyingAlpha(t);
    return vec3(a.x * scale, a.y * scale, a.z * scale);
  };
  const errorDeg = attitudeErrorAfter2sDeg(FIXED_TIMESTEP, omegaAt, alphaAt);
  assert.ok(errorDeg < 0.6, `2s 姿态误差=${errorDeg}°`);
});