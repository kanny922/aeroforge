import assert from 'node:assert/strict';
import { test } from 'node:test';
import { createPrng, mat3, quat, vec3 } from '@aeroforge/sim-core';
import { Magnetometer, defaultReferenceField } from './magnetometer.js';
import { MAGNETOMETER_FREQUENCY_HZ } from './constants.js';
import { makeState } from './test-fixtures.js';

function meanField(magnetometer: Magnetometer, samples: number): ReturnType<typeof vec3.vec3> {
  const state = makeState();
  let sum = vec3.ZERO_VEC3;
  let n = 0;
  for (let i = 0; i < samples; i++) {
    const m = magnetometer.sample(state, i / MAGNETOMETER_FREQUENCY_HZ);
    if (m) {
      sum = vec3.add(sum, m.field);
      n++;
    }
  }
  return vec3.scale(sum, 1 / n);
}

test('水平姿态：均值 ≈ 参考磁场（NED 偏角 0），噪声 σ ≈ 0.5 µT', () => {
  const magnetometer = new Magnetometer({ prng: createPrng(2) });
  const mean = meanField(magnetometer, 10000);
  const reference = defaultReferenceField();
  assert.ok(Math.abs(mean.x - reference.x) < 0.1);
  assert.ok(Math.abs(mean.y) < 0.1);
  assert.ok(Math.abs(mean.z - reference.z) < 0.1);
  const values: number[] = [];
  for (let i = 0; i < 5000; i++) {
    const m = magnetometer.sample(makeState(), (10000 + i) / MAGNETOMETER_FREQUENCY_HZ);
    if (m) values.push(m.field.y);
  }
  const meanY = values.reduce((a, b) => a + b, 0) / values.length;
  const std = Math.sqrt(values.reduce((a, b) => a + (b - meanY) ** 2, 0) / values.length);
  assert.ok(Math.abs(std - 0.5) < 0.05, `std=${std}`);
});

test('硬磁偏移：均值平移配置值', () => {
  const hardIron = vec3.vec3(3, -2, 1);
  const magnetometer = new Magnetometer({ prng: createPrng(2), hardIron });
  const mean = meanField(magnetometer, 10000);
  const reference = defaultReferenceField();
  assert.ok(Math.abs(mean.x - reference.x - 3) < 0.1);
  assert.ok(Math.abs(mean.y + 2) < 0.1);
});

test('软磁矩阵：x 轴缩放 1.2 生效', () => {
  const softIron = mat3.fromDiagonal(vec3.vec3(1.2, 1, 1));
  const magnetometer = new Magnetometer({ prng: createPrng(2), softIron });
  const mean = meanField(magnetometer, 10000);
  assert.ok(Math.abs(mean.x - 1.2 * defaultReferenceField().x) < 0.1);
});

test('安装倾角误差：绕 z 转 10° 使水平分量旋转', () => {
  const mounting = quat.fromAxisAngle(vec3.vec3(0, 0, 1), 0.1745);
  const magnetometer = new Magnetometer({ prng: createPrng(2), mountingRotation: mounting });
  const mean = meanField(magnetometer, 10000);
  const reference = defaultReferenceField();
  // sensor 相对 body 转 +10° ⇒ 测量 = R_mountᵀ·B_body，水平分量反向旋转 10°
  const expected = quat.rotateVector(quat.conjugate(mounting), reference);
  assert.ok(Math.abs(mean.x - expected.x) < 0.1);
  assert.ok(Math.abs(mean.y - expected.y) < 0.1);
});

test('偏航 90°：机体系磁场水平分量旋转', () => {
  const magnetometer = new Magnetometer({ prng: createPrng(2) });
  const attitude = quat.fromAxisAngle(vec3.vec3(0, 0, 1), Math.PI / 2);
  const state = makeState({ attitude });
  let sum = vec3.ZERO_VEC3;
  let n = 0;
  for (let i = 0; i < 5000; i++) {
    const m = magnetometer.sample(state, i / MAGNETOMETER_FREQUENCY_HZ);
    if (m) {
      sum = vec3.add(sum, m.field);
      n++;
    }
  }
  const mean = vec3.scale(sum, 1 / n);
  const expected = quat.rotateVector(quat.conjugate(attitude), defaultReferenceField());
  assert.ok(vec3.length(vec3.subtract(mean, expected)) < 0.15);
});