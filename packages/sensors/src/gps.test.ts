import assert from 'node:assert/strict';
import { test } from 'node:test';
import { createPrng, createWorld, vec3 } from '@aeroforge/sim-core';
import { Gps, isSkyBlocked } from './gps.js';
import { GPS_FREQUENCY_HZ } from './constants.js';
import { makeState } from './test-fixtures.js';

test('开阔天空：fix = true，均值 ≈ 真值，σ_xy ≈ 0.5 m、σ_z ≈ 1.0 m', () => {
  const gps = new Gps({ prng: createPrng(5), world: createWorld() });
  const state = makeState();
  const xs: number[] = [];
  const zs: number[] = [];
  for (let i = 0; i < 5000; i++) {
    const m = gps.sample(state, i / GPS_FREQUENCY_HZ);
    if (m) {
      assert.equal(m.fix, true);
      xs.push(m.position.x);
      zs.push(m.position.z);
    }
  }
  const stats = (values: number[]): { mean: number; std: number } => {
    const mean = values.reduce((a, b) => a + b, 0) / values.length;
    return { mean, std: Math.sqrt(values.reduce((a, b) => a + (b - mean) ** 2, 0) / values.length) };
  };
  const sx = stats(xs);
  const sz = stats(zs);
  assert.ok(Math.abs(sx.mean) < 0.15, `meanX=${sx.mean}`);
  assert.ok(Math.abs(sx.std - 0.5) < 0.06, `stdX=${sx.std}`);
  assert.ok(Math.abs(sz.mean + 2) < 0.3, `meanZ=${sz.mean}`);
  assert.ok(Math.abs(sz.std - 1.0) < 0.12, `stdZ=${sz.std}`);
});

test('遮挡丢星：头顶障碍阻断天顶视线 → fix = false', () => {
  const roof = { min: vec3.vec3(-5, -5, -6), max: vec3.vec3(5, 5, -5) };
  const world = createWorld([roof]);
  const position = vec3.vec3(0, 0, -2);
  assert.equal(isSkyBlocked(world, position), true);
  const gps = new Gps({ prng: createPrng(5), world });
  const m = gps.sample(makeState({ position }), 0);
  assert.ok(m);
  assert.equal(m.fix, false);
});

test('侧向障碍不遮挡天顶视线', () => {
  const wall = { min: vec3.vec3(5, -5, -10), max: vec3.vec3(6, 5, 0) };
  const world = createWorld([wall]);
  assert.equal(isSkyBlocked(world, vec3.vec3(0, 0, -2)), false);
});

test('漂移突变：多路径状态跳变短期平移均值（τ=30s 随后回归）', () => {
  const gps = new Gps({ prng: createPrng(5) });
  gps.injectDriftJump(2);
  const state = makeState();
  let sum = 0;
  let n = 0;
  for (let i = 0; i < 10; i++) {
    const m = gps.sample(state, i / GPS_FREQUENCY_HZ);
    if (m && m.fix) {
      sum += m.position.x;
      n++;
    }
  }
  assert.ok(Math.abs(sum / n - 2) < 0.3, `mean=${sum / n}`);
});

test('确定性：同 seed 序列逐位相同', () => {
  const run = (): number[] => {
    const gps = new Gps({ prng: createPrng(13) });
    const out: number[] = [];
    for (let i = 0; i < 200; i++) {
      const m = gps.sample(makeState(), i / GPS_FREQUENCY_HZ);
      if (m) out.push(m.position.x, m.position.y, m.position.z);
    }
    return out;
  };
  assert.deepStrictEqual(run(), run());
});