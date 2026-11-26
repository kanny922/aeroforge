import assert from 'node:assert/strict';
import { test } from 'node:test';
import { createPrng, createWorld, vec3 } from '@aeroforge/sim-core';
import { Lidar } from './lidar.js';
import { LIDAR_MAX_RANGE, LIDAR_RAY_COUNT } from './constants.js';
import { makeState } from './test-fixtures.js';

test('720 条射线：+x 方向命中 2 m 处障碍，−x 方向无命中', () => {
  const box = { min: vec3.vec3(2, -1, -3), max: vec3.vec3(3, 1, -1) };
  const lidar = new Lidar({ prng: createPrng(7), world: createWorld([box]) });
  const m = lidar.sample(makeState(), 0);
  assert.ok(m);
  assert.equal(m.ranges.length, LIDAR_RAY_COUNT);
  assert.ok(Math.abs(m.ranges[0]! - 2) < 0.1, `range0=${m.ranges[0]}`);
  assert.equal(m.ranges[LIDAR_RAY_COUNT / 2], Infinity);
  assert.ok(Math.abs(m.angleIncrement - (2 * Math.PI) / 720) < 1e-12);
});

test('量程截断：50 m 外障碍记 Infinity', () => {
  const box = { min: vec3.vec3(60, -1, -3), max: vec3.vec3(61, 1, -1) };
  const lidar = new Lidar({ prng: createPrng(7), world: createWorld([box]) });
  const m = lidar.sample(makeState(), 0);
  assert.ok(m);
  assert.equal(m.ranges[0], Infinity);
  assert.equal(m.maxRange, LIDAR_MAX_RANGE);
});

test('命中距离噪声 σ ≈ 0.02 m', () => {
  const box = { min: vec3.vec3(2, -1, -3), max: vec3.vec3(3, 1, -1) };
  const lidar = new Lidar({ prng: createPrng(7), world: createWorld([box]) });
  const values: number[] = [];
  for (let i = 0; i < 300; i++) {
    const m = lidar.sample(makeState(), i * 0.1);
    if (m) values.push(m.ranges[0]!);
  }
  const mean = values.reduce((a, b) => a + b, 0) / values.length;
  const std = Math.sqrt(values.reduce((a, b) => a + (b - mean) ** 2, 0) / values.length);
  assert.ok(Math.abs(mean - 2) < 0.02, `mean=${mean}`);
  assert.ok(Math.abs(std - 0.02) < 0.005, `std=${std}`);
});

test('漂移突变：距离偏置整体平移', () => {
  const box = { min: vec3.vec3(2, -1, -3), max: vec3.vec3(3, 1, -1) };
  const lidar = new Lidar({ prng: createPrng(7), world: createWorld([box]) });
  lidar.injectDriftJump(0.5);
  const m = lidar.sample(makeState(), 0);
  assert.ok(m);
  assert.ok(Math.abs(m.ranges[0]! - 2.5) < 0.1);
});