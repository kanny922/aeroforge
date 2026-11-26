import { test } from 'node:test';
import assert from 'node:assert/strict';
import { createPrng } from './prng.js';

test('同 seed 序列逐位相同，异 seed 不同', () => {
  const a = createPrng(42);
  const b = createPrng(42);
  const c = createPrng(43);
  let differs = false;
  for (let i = 0; i < 1000; i++) {
    const x = a.next();
    assert.equal(x, b.next());
    assert.ok(x >= 0 && x < 1);
    if (x !== c.next()) differs = true;
  }
  assert.ok(differs);
});

test('均匀分布均值 ≈ 0.5', () => {
  const prng = createPrng(7);
  let sum = 0;
  const n = 100000;
  for (let i = 0; i < n; i++) sum += prng.next();
  assert.ok(Math.abs(sum / n - 0.5) < 0.01);
});

test('gaussian 均值 ≈ 0、标准差 ≈ 1', () => {
  const prng = createPrng(123);
  const n = 100000;
  let sum = 0;
  let sumSquared = 0;
  for (let i = 0; i < n; i++) {
    const g = prng.gaussian();
    sum += g;
    sumSquared += g * g;
  }
  const mean = sum / n;
  const std = Math.sqrt(sumSquared / n - mean * mean);
  assert.ok(Math.abs(mean) < 0.02, `mean=${mean}`);
  assert.ok(Math.abs(std - 1) < 0.02, `std=${std}`);
});