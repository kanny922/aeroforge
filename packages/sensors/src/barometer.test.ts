import assert from 'node:assert/strict';
import { test } from 'node:test';
import { createPrng } from '@aeroforge/sim-core';
import { Barometer } from './barometer.js';
import { BAROMETER_FREQUENCY_HZ } from './constants.js';
import { makeState } from './test-fixtures.js';

function collect(barometer: Barometer, samples: number): number[] {
  const state = makeState();
  const values: number[] = [];
  for (let i = 0; i < samples; i++) {
    const m = barometer.sample(state, i / BAROMETER_FREQUENCY_HZ);
    if (m) values.push(m.altitude);
  }
  return values;
}

test('静态高度：均值 ≈ 2 m，白噪声 σ ≥ 0.3 m', () => {
  const barometer = new Barometer({ prng: createPrng(4), temperatureDriftRate: 0 });
  const values = collect(barometer, 10000);
  const mean = values.reduce((a, b) => a + b, 0) / values.length;
  const std = Math.sqrt(values.reduce((a, b) => a + (b - mean) ** 2, 0) / values.length);
  assert.ok(Math.abs(mean - 2) < 0.1, `mean=${mean}`);
  assert.ok(std > 0.29 && std < 0.4, `std=${std}`);
});

test('温度漂移：60s 累积 ≈ 速率×时间', () => {
  const barometer = new Barometer({ prng: createPrng(4), temperatureDriftRate: 0.001 });
  const values = collect(barometer, 50 * 60);
  const tail = values.slice(-500);
  const meanTail = tail.reduce((a, b) => a + b, 0) / tail.length;
  assert.ok(Math.abs(meanTail - 2 - 0.06) < 0.12, `meanTail=${meanTail}`);
});

test('确定性：同 seed 序列逐位相同', () => {
  const run = (): number[] => collect(new Barometer({ prng: createPrng(12) }), 500);
  assert.deepStrictEqual(run(), run());
});