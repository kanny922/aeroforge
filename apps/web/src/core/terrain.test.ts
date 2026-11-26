import assert from 'node:assert/strict';
import { test } from 'node:test';
import { createTerrainField } from './terrain.js';

test('地形：高度全部 ∈ [−amplitude, 0]（NED，仅向下起伏不穿模）', () => {
  const terrain = createTerrainField(7, 6);
  let min = Infinity;
  let max = -Infinity;
  for (let x = -50; x <= 50; x += 0.5) {
    for (let y = -50; y <= 50; y += 0.5) {
      const height = terrain.heightAt(x, y);
      min = Math.min(min, height);
      max = Math.max(max, height);
    }
  }
  assert.ok(max <= 0, `max=${max}（不得高于地面平面）`);
  assert.ok(min >= -6.01, `min=${min}（不得低于幅度下限）`);
  assert.ok(min < -3, `min=${min}（应覆盖山谷深处）`);
});

test('地形：同 seed 确定、空间连续（相邻采样高度差远小于幅度）', () => {
  const terrain = createTerrainField(9, 8);
  const again = createTerrainField(9, 8);
  for (const [x, y] of [[3.1, -2.7], [0, 0], [17.5, 9.3]] as const) {
    assert.equal(terrain.heightAt(x, y), again.heightAt(x, y));
  }
  let maxStep = 0;
  for (let x = -20; x <= 20; x += 0.25) {
    const step = Math.abs(terrain.heightAt(x, 0) - terrain.heightAt(x + 0.25, 0));
    maxStep = Math.max(maxStep, step);
  }
  assert.ok(maxStep < 1, `maxStep=${maxStep}（相邻 0.25m 采样高度变化应远小于 8m 幅度）`);
});
