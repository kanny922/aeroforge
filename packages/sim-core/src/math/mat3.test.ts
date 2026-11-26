import { test } from 'node:test';
import assert from 'node:assert/strict';
import * as m from './mat3.js';
import { vec3 } from './vec3.js';

test('单位阵与乘法', () => {
  const a = m.fromRows(vec3(1, 2, 3), vec3(4, 5, 6), vec3(7, 8, 10));
  assert.deepEqual(m.multiply(m.IDENTITY_MAT3, a), a);
  assert.deepEqual(m.multiply(a, m.IDENTITY_MAT3), a);
});

test('multiplyVector 与手算一致', () => {
  const a = m.fromRows(vec3(1, 2, 3), vec3(4, 5, 6), vec3(7, 8, 10));
  assert.deepEqual(m.multiplyVector(a, vec3(1, 1, 1)), vec3(6, 15, 25));
});

test('转置的对合性与对角逆', () => {
  const a = m.fromRows(vec3(1, 2, 3), vec3(4, 5, 6), vec3(7, 8, 10));
  assert.deepEqual(m.transpose(m.transpose(a)), a);
  const j = m.fromDiagonal(vec3(2, 4, 8));
  const product = m.multiply(j, m.inverseDiagonal(j));
  assert.deepEqual(product, m.IDENTITY_MAT3);
});