import assert from 'node:assert/strict';
import { test } from 'node:test';
import { FIXED_TIMESTEP } from './constants.js';
import { createPrng } from './prng.js';
import { advanceWind, DEFAULT_WIND_CONFIG, gustAt, totalWind, type WindConfig } from './wind.js';
import type { WindState } from './types.js';

const ZERO_WIND: WindState = {
  turbulence: { x: 0, y: 0, z: 0 },
  gust: { x: 0, y: 0, z: 0 },
};

test('Dryden 平稳统计：均值≈0，标准差≈σ（100000 步，V=10，L=50）', () => {
  const config: WindConfig = { ...DEFAULT_WIND_CONFIG, turbulenceIntensity: 1.5 };
  const prng = createPrng(42);
  let wind = ZERO_WIND;
  let sum = 0;
  let sumSquared = 0;
  const samples = 100000;
  for (let i = 0; i < samples; i++) {
    wind = advanceWind(wind, config, prng, 10, i * FIXED_TIMESTEP, FIXED_TIMESTEP);
    sum += wind.turbulence.x;
    sumSquared += wind.turbulence.x * wind.turbulence.x;
  }
  const mean = sum / samples;
  const std = Math.sqrt(sumSquared / samples - mean * mean);
  // 相关时间 L/V=5s ⇒ 有效独立样本 ≈ 50，均值标准误 ≈ 0.21、标准差标准误 ≈ 0.15
  assert.ok(Math.abs(mean) < 0.5, `mean=${mean}`);
  assert.ok(Math.abs(std - 1.5) < 0.2, `std=${std}`);
});

test('零湍流强度：滤波器输出恒为零', () => {
  const config: WindConfig = { ...DEFAULT_WIND_CONFIG, turbulenceIntensity: 0 };
  const prng = createPrng(7);
  let wind = ZERO_WIND;
  for (let i = 0; i < 100; i++) wind = advanceWind(wind, config, prng, 5, 0, FIXED_TIMESTEP);
  assert.deepEqual(wind.turbulence, { x: 0, y: 0, z: 0 });
});

test('悬停空速钳制：airspeed=0 时湍流仍演化（不冻结）', () => {
  const prng = createPrng(1);
  const wind = advanceWind(ZERO_WIND, DEFAULT_WIND_CONFIG, prng, 0, 0, FIXED_TIMESTEP);
  assert.ok(wind.turbulence.x !== 0 || wind.turbulence.y !== 0 || wind.turbulence.z !== 0);
});

test('风场确定性：同 seed 两次序列逐位相同，异 seed 不同', () => {
  const run = (seed: number): WindState => {
    const prng = createPrng(seed);
    let wind = ZERO_WIND;
    for (let i = 0; i < 500; i++) wind = advanceWind(wind, DEFAULT_WIND_CONFIG, prng, 8, 0, FIXED_TIMESTEP);
    return wind;
  };
  assert.deepStrictEqual(run(42), run(42));
  assert.notDeepStrictEqual(run(42), run(43));
});

test('1−cos 阵风形状：起止为零、中点为幅值、窗口外为零', () => {
  const config: WindConfig = {
    ...DEFAULT_WIND_CONFIG,
    gustAmplitude: 4,
    gustDuration: 2,
    gustStartTime: 1,
    gustDirection: { x: 1, y: 0, z: 0 },
  };
  assert.equal(gustAt(config, 1).x, 0);
  assert.ok(Math.abs(gustAt(config, 2).x - 4) < 1e-12);
  assert.ok(Math.abs(gustAt(config, 3).x) < 1e-12);
  assert.equal(gustAt(config, 0.5).x, 0);
  assert.equal(gustAt(config, 5).x, 0);
});

test('总风叠加：稳态 + 湍流 + 阵风', () => {
  const config: WindConfig = { ...DEFAULT_WIND_CONFIG, meanWind: { x: 3, y: 0, z: 0 } };
  const wind: WindState = { turbulence: { x: 0.5, y: 0, z: 0 }, gust: { x: 1, y: 0, z: 0 } };
  assert.deepEqual(totalWind(wind, config), { x: 4.5, y: 0, z: 0 });
});