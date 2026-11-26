import { test } from 'node:test';
import assert from 'node:assert/strict';
import * as v from './vec3.js';

test('cross 满足右手系 x×y=z', () => {
  assert.deepEqual(v.cross(v.vec3(1, 0, 0), v.vec3(0, 1, 0)), v.vec3(0, 0, 1));
});

test('dot / length / normalize', () => {
  assert.equal(v.dot(v.vec3(1, 2, 3), v.vec3(4, 5, 6)), 32);
  assert.equal(v.length(v.vec3(3, 4, 0)), 5);
  assert.deepEqual(v.normalize(v.vec3(0, 0, 5)), v.vec3(0, 0, 1));
  assert.deepEqual(v.normalize(v.ZERO_VEC3), v.ZERO_VEC3);
});

test('addScaled 与 lerp 不修改入参', () => {
  const a = v.vec3(1, 1, 1);
  const b = v.vec3(2, 0, -1);
  assert.deepEqual(v.addScaled(a, b, 0.5), v.vec3(2, 1, 0.5));
  assert.deepEqual(v.lerp(a, b, 0.5), v.vec3(1.5, 0.5, 0));
  assert.deepEqual(a, v.vec3(1, 1, 1));
});