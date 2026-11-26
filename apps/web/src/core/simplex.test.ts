import assert from 'node:assert/strict';
import { test } from 'node:test';
import { createSimplex2D } from './simplex.js';

test('simplex：输出有界且同 seed 逐位确定', () => {
  const noise = createSimplex2D(42);
  let min = Infinity;
  let max = -Infinity;
  for (let i = 0; i < 2000; i++) {
    const value = noise(i * 0.07, i * 0.11);
    min = Math.min(min, value);
    max = Math.max(max, value);
  }
  assert.ok(min < -0.5 && max > 0.5, `min=${min} max=${max}（应覆盖正负两侧）`);
  assert.ok(min >= -1.2 && max <= 1.2, `min=${min} max=${max}（2D simplex 理论范围 ±1 附近）`);

  const again = createSimplex2D(42);
  for (let i = 0; i < 100; i++) {
    assert.equal(noise(i * 0.07, i * 0.11), again(i * 0.07, i * 0.11));
  }
});

test('simplex：不同 seed 产生不同场', () => {
  const a = createSimplex2D(1);
  const b = createSimplex2D(2);
  let differed = false;
  for (let i = 0; i < 50; i++) {
    if (a(i * 0.3, i * 0.7) !== b(i * 0.3, i * 0.7)) differed = true;
  }
  assert.ok(differed);
});
