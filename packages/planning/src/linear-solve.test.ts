import { test } from 'node:test';
import assert from 'node:assert/strict';
import { luFactor, luSolve } from './linear-solve.js';

function solve(matrix: number[], b: number[]): number[] {
  const factors = luFactor(new Float64Array(matrix), b.length);
  return [...luSolve(factors, new Float64Array(b))];
}

test('2×2 已知解：[2,1;1,3]·x=[5,7] → x=[1.6,1.8]', () => {
  const x = solve([2, 1, 1, 3], [5, 7]);
  assert.ok(Math.abs(x[0]! - 1.6) < 1e-12);
  assert.ok(Math.abs(x[1]! - 1.8) < 1e-12);
});

test('需要主元交换：[0,1;1,0]·x=[1,2] → x=[2,1]', () => {
  const x = solve([0, 1, 1, 0], [1, 2]);
  assert.ok(Math.abs(x[0]! - 2) < 1e-12);
  assert.ok(Math.abs(x[1]! - 1) < 1e-12);
});

test('3×3 希尔伯特：与精确逆解析解一致', () => {
  // H3 = [1,1/2,1/3; 1/2,1/3,1/4; 1/3,1/4,1/5]，b = H3·[1,2,3]
  const h = [1, 1 / 2, 1 / 3, 1 / 2, 1 / 3, 1 / 4, 1 / 3, 1 / 4, 1 / 5];
  const b = [1 + 1 + 1, 1 / 2 + 2 / 3 + 3 / 4, 1 / 3 + 1 / 2 + 3 / 5];
  const x = solve(h, b);
  assert.ok(Math.abs(x[0]! - 1) < 1e-9);
  assert.ok(Math.abs(x[1]! - 2) < 1e-9);
  assert.ok(Math.abs(x[2]! - 3) < 1e-9);
});

test('奇异矩阵 → 抛错', () => {
  assert.throws(() => solve([1, 2, 2, 4], [1, 2]));
});
