import assert from 'node:assert/strict';
import { test } from 'node:test';
import { createPrng, createWorld, vec3 } from '@aeroforge/sim-core';
import { OpticalFlow } from './optical-flow.js';
import { OPTICAL_FLOW_FREQUENCY_HZ } from './constants.js';
import { makeState } from './test-fixtures.js';

test('前飞 1 m/s @ 2 m 高度：flow.x ≈ 0.5 rad/s，quality = 1', () => {
  const flow = new OpticalFlow({ prng: createPrng(6), world: createWorld() });
  const state = makeState({ velocity: vec3.vec3(1, 0, 0) });
  let sum = 0;
  let n = 0;
  for (let i = 0; i < 3000; i++) {
    const m = flow.sample(state, i / OPTICAL_FLOW_FREQUENCY_HZ);
    if (m) {
      assert.equal(m.quality, 1);
      sum += m.angularRate.x;
      n++;
    }
  }
  assert.ok(Math.abs(sum / n - 0.5) < 0.02, `mean=${sum / n}`);
});

test('低于 0.5 m：失效 quality = 0', () => {
  const flow = new OpticalFlow({ prng: createPrng(6), world: createWorld() });
  const state = makeState({ position: vec3.vec3(0, 0, -0.3), velocity: vec3.vec3(1, 0, 0) });
  const m = flow.sample(state, 0);
  assert.ok(m);
  assert.equal(m.quality, 0);
});

test('纹理缺失：失效 quality = 0', () => {
  const flow = new OpticalFlow({
    prng: createPrng(6),
    world: createWorld(),
    hasTexture: (): boolean => false,
  });
  const m = flow.sample(makeState({ velocity: vec3.vec3(1, 0, 0) }), 0);
  assert.ok(m);
  assert.equal(m.quality, 0);
});

test('噪声 σ ≈ 0.02 rad/s', () => {
  const flow = new OpticalFlow({ prng: createPrng(6), world: createWorld() });
  const state = makeState();
  const values: number[] = [];
  for (let i = 0; i < 5000; i++) {
    const m = flow.sample(state, i / OPTICAL_FLOW_FREQUENCY_HZ);
    if (m) values.push(m.angularRate.x);
  }
  const mean = values.reduce((a, b) => a + b, 0) / values.length;
  const std = Math.sqrt(values.reduce((a, b) => a + (b - mean) ** 2, 0) / values.length);
  assert.ok(Math.abs(std - 0.02) < 0.002, `std=${std}`);
});