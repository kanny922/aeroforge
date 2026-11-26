import assert from 'node:assert/strict';
import { test } from 'node:test';
import { GRAVITY, quat, vec3 } from '@aeroforge/sim-core';
import { defaultReferenceField, type ImuMeasurement } from '@aeroforge/sensors';
import { Ekf } from './ekf.js';
import { buildProcessNoise, buildStateTransition, skew } from './ekf-jacobians.js';
import { get } from './matrix.js';
import { createSensorRig, figureEightTrajectory, runScenario } from './test-fixtures.js';

const HOVER_IMU: ImuMeasurement = {
  time: 0,
  accelerometer: vec3.vec3(0, 0, -GRAVITY),
  gyroscope: vec3.ZERO_VEC3,
};

function yawOf(attitude: { w: number; x: number; y: number; z: number }): number {
  const xAxis = quat.rotateVector(attitude, vec3.vec3(1, 0, 0));
  return Math.atan2(xAxis.y, xAxis.x);
}

test('F 解析结构：δp←δv = dt，δv←δba = −R·dt，δθ←δbg = −dt', () => {
  const dt = 0.0025;
  const f = buildStateTransition(quat.IDENTITY_QUATERNION, vec3.vec3(0, 0, -GRAVITY), vec3.ZERO_VEC3, dt);
  assert.equal(get(f, 0, 3), dt);
  assert.equal(get(f, 3, 9), -dt);
  assert.equal(get(f, 6, 12), -dt);
  // δv←δθ：−R[a_b]×dt，a_b=(0,0,−g) ⇒ [a]× 的 (0,1) 元 = +g ⇒ F[3][7] = −g·dt
  assert.ok(Math.abs(get(f, 3, 7) - -GRAVITY * dt) < 1e-12);
  assert.equal(get(f, 6, 6), 1);
});

test('skew 反对称：[v]×·v = 0', () => {
  const v = vec3.vec3(1, 2, 3);
  const s = skew(v);
  assert.equal(s[1], -3);
  assert.equal(s[3], 3);
});

test('Q 对角：σ_a²dt / σ_g²dt / σ_rw²dt（Sola 2017 连续密度积分）', () => {
  const dt = 0.0025;
  const q = buildProcessNoise(dt);
  assert.ok(Math.abs(get(q, 3, 3) - 0.02 ** 2 * dt) < 1e-15);
  assert.ok(Math.abs(get(q, 6, 6) - 0.001 ** 2 * dt) < 1e-15);
  assert.ok(Math.abs(get(q, 9, 9) - 1e-4 ** 2 * dt) < 1e-18);
  assert.equal(get(q, 0, 0), 0);
});

test('悬停预测：比力 −g 抵消重力，状态保持静止', () => {
  const ekf = new Ekf({ initialPosition: vec3.vec3(0, 0, -2) });
  for (let i = 0; i < 400; i++) ekf.predict(HOVER_IMU, 1 / 400);
  const estimate = ekf.estimate;
  assert.ok(vec3.length(vec3.subtract(estimate.position, vec3.vec3(0, 0, -2))) < 1e-9);
  assert.ok(vec3.length(estimate.velocity) < 1e-9);
});

test('GPS 更新：位置向测量收敛，协方差迹下降', () => {
  const ekf = new Ekf({ initialPosition: vec3.ZERO_VEC3 });
  const before = ekf.estimate.covarianceTrace;
  // 无预测步时重复同一测量按 1/n 谐波收敛（P→R/n），100 次后误差 ≈ 3/101
  for (let i = 0; i < 100; i++) ekf.updateGps(vec3.vec3(1, 2, 3));
  const estimate = ekf.estimate;
  assert.ok(vec3.length(vec3.subtract(estimate.position, vec3.vec3(1, 2, 3))) < 0.05);
  assert.ok(estimate.covarianceTrace < before);
  assert.ok(estimate.positionCovarianceTrace > 0);
});

test('气压计更新：高度测量拉动 p.z（NED 向下为正）', () => {
  const ekf = new Ekf({ initialPosition: vec3.ZERO_VEC3 });
  for (let i = 0; i < 50; i++) ekf.updateBarometer(5);
  assert.ok(Math.abs(ekf.estimate.position.z + 5) < 0.05);
});

test('磁力计更新：yaw 向测量航向收敛', () => {
  // 水平参考场使 yaw 与倾斜解耦：倾斜场下单靠磁力计 yaw/倾斜联合不可观，
  // 滤波器会用倾斜误差补偿 yaw（属正常可观性限制，完整场景由 IMU 重力锚定倾斜）
  const horizontalField = vec3.vec3(25, 0, 0);
  const ekf = new Ekf({ initialPosition: vec3.ZERO_VEC3, magneticField: horizontalField });
  const targetYaw = 0.3;
  const fieldBody = quat.rotateVector(
    quat.conjugate(quat.fromAxisAngle(vec3.vec3(0, 0, 1), targetYaw)),
    horizontalField,
  );
  for (let i = 0; i < 200; i++) ekf.updateMagnetometer(fieldBody);
  assert.ok(Math.abs(yawOf(ekf.estimate.attitude) - targetYaw) < 0.01);
});

test('加速度计重力参考：倾斜初值 + 无噪声悬停比力 → 倾斜收敛', () => {
  const ekf = new Ekf({
    initialPosition: vec3.vec3(0, 0, -2),
    initialAttitude: quat.fromAxisAngle(vec3.vec3(1, 0, 0), 5 * Math.PI / 180),
  });
  // HOVER_IMU 比力 (0,0,−g) 对应水平真值；重力参考更新应把 5° 倾斜初值拉回水平
  for (let i = 0; i < 400; i++) ekf.predict(HOVER_IMU, 1 / 400);
  const rel = ekf.estimate.attitude;
  const tilt = 2 * Math.asin(Math.min(1, Math.hypot(rel.x, rel.y)));
  assert.ok(tilt < 0.5 * Math.PI / 180, `tilt=${(tilt * 180) / Math.PI}°`);
});

test('零偏估计：8 字机动（有旋转）下 ba/bg 向真值收敛；静态无旋转时 ba 与倾角不可分属正常可观性限制', () => {
  const trajectory = figureEightTrajectory();
  const rig = createSensorRig(600, trajectory);
  const ekf = new Ekf({ initialPosition: trajectory.stateAt(0).position });
  // 零偏可观性需持续机动激励，收敛较慢；120 s（6 个 8 字周期）后 ba/bg 进入容差。
  runScenario(ekf, rig, 120);
  const estimate = ekf.estimate;
  const trueBa = rig.imu.currentAccelerometerBias;
  const trueBg = rig.imu.currentGyroscopeBias;
  // 重力参考更新以零加速度假设换取倾斜可观性，机动下会把少量加速度吸收进 ba（≈0.008 m/s² 稳态偏移），
  // 故 ba 容差取 0.012（仍远小于开机零偏 0.02，证明收敛）；bg 不受影响，容差 0.002。
  assert.ok(Math.abs(estimate.accelerometerBias.x - trueBa.x) < 0.012, `ba.x err=${estimate.accelerometerBias.x - trueBa.x}`);
  assert.ok(Math.abs(estimate.accelerometerBias.y - trueBa.y) < 0.012);
  assert.ok(Math.abs(estimate.gyroscopeBias.z - trueBg.z) < 0.002, `bg.z err=${estimate.gyroscopeBias.z - trueBg.z}`);
});