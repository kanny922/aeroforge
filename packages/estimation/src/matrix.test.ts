import assert from 'node:assert/strict';
import { test } from 'node:test';
import { add, get, identity, multiply, multiplyVector, set, trace, transpose, zeros } from './matrix.js';

test('单位阵乘法与迹', () => {
  const a = zeros(3, 3);
  set(a, 0, 0, 1);
  set(a, 0, 1, 2);
  set(a, 1, 0, 3);
  set(a, 1, 1, 4);
  set(a, 2, 2, 5);
  const product = multiply(a, identity(3));
  assert.equal(get(product, 0, 1), 2);
  assert.equal(get(product, 1, 0), 3);
  assert.equal(trace(a), 10);
});

test('转置的对合性与乘法手算一致', () => {
  const a = zeros(2, 3);
  set(a, 0, 0, 1);
  set(a, 0, 1, 2);
  set(a, 0, 2, 3);
  set(a, 1, 0, 4);
  set(a, 1, 1, 5);
  set(a, 1, 2, 6);
  const at = transpose(a);
  assert.equal(at.rows, 3);
  assert.equal(get(at, 2, 1), 6);
  const product = multiply(a, at);
  assert.equal(get(product, 0, 0), 14);
  assert.equal(get(product, 0, 1), 32);
  assert.equal(get(product, 1, 1), 77);
  assert.equal(get(transpose(at), 1, 2), 6);
});

test('矩阵×向量与加法', () => {
  const a = identity(2);
  set(a, 0, 1, 1);
  const v = multiplyVector(a, Float64Array.from([3, 4]));
  assert.deepEqual(Array.from(v), [7, 4]);
  const sum = add(a, a);
  assert.equal(get(sum, 0, 0), 2);
  assert.equal(get(sum, 0, 1), 2);
});