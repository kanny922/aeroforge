import { test } from 'node:test';
import assert from 'node:assert/strict';
import * as q from './quat.js';
import { vec3 } from './vec3.js';
import * as m from './mat3.js';

const EPS = 1e-12;

function assertVecClose(actual: ReturnType<typeof q.rotateVector>, expected: ReturnType<typeof vec3>, tol = EPS): void {
  assert.ok(Math.abs(actual.x - expected.x) < tol);
  assert.ok(Math.abs(actual.y - expected.y) < tol);
  assert.ok(Math.abs(actual.z - expected.z) < tol);
}

test('fromAxisAngle：绕 z 转 90° 把 x 送到 y（NED 偏航正向）', () => {
  const r = q.fromAxisAngle(vec3(0, 0, 1), Math.PI / 2);
  assertVecClose(q.rotateVector(r, vec3(1, 0, 0)), vec3(0, 1, 0));
});

test('toRotationMatrix 与 rotateVector 一致', () => {
  const r = q.fromEuler(0.3, -0.2, 0.7);
  const mat = q.toRotationMatrix(r);
  const v = vec3(1.2, -0.4, 2.0);
  assertVecClose(q.rotateVector(r, v), m.multiplyVector(mat, v));
});

test('fromEuler 仅 yaw 时与绕 z 轴角一致', () => {
  const a = q.fromEuler(0, 0, 0.9);
  const b = q.fromAxisAngle(vec3(0, 0, 1), 0.9);
  assert.ok(Math.abs(a.w - b.w) < EPS && Math.abs(a.z - b.z) < EPS);
});

test('multiply：绕 z 两次 90° 等于 180°', () => {
  const r90 = q.fromAxisAngle(vec3(0, 0, 1), Math.PI / 2);
  const r180 = q.multiply(r90, r90);
  assertVecClose(q.rotateVector(r180, vec3(1, 0, 0)), vec3(-1, 0, 0));
});

test('integrate：常角速率积分后模长恒为 1，角度近似正确', () => {
  const omega = vec3(0, 0, 1);
  let attitude = q.IDENTITY_QUATERNION;
  const dt = 0.005;
  const steps = 200; // 1 s，转过 1 rad
  for (let i = 0; i < steps; i++) attitude = q.integrate(attitude, omega, dt);
  assert.ok(Math.abs(q.norm(attitude) - 1) < 1e-12);
  const expected = q.fromAxisAngle(vec3(0, 0, 1), 1);
  const rotated = q.rotateVector(attitude, vec3(1, 0, 0));
  const target = q.rotateVector(expected, vec3(1, 0, 0));
  // 一阶姿态积分全局误差 O(dt)，容差 0.01 rad 量级
  assertVecClose(rotated, target, 0.01);
});

test('slerp：端点、中点、对径点', () => {
  const a = q.IDENTITY_QUATERNION;
  const b = q.fromAxisAngle(vec3(0, 0, 1), Math.PI / 2);
  const mid = q.slerp(a, b, 0.5);
  const expected = q.fromAxisAngle(vec3(0, 0, 1), Math.PI / 4);
  assert.ok(Math.abs(mid.w - expected.w) < 1e-9);
  const start = q.slerp(a, b, 0);
  assert.ok(Math.abs(start.w - a.w) < 1e-9 && Math.abs(start.z - a.z) < 1e-9);
  const negB = { w: -b.w, x: -b.x, y: -b.y, z: -b.z };
  const midNeg = q.slerp(a, negB, 0.5);
  assert.ok(Math.abs(midNeg.w - expected.w) < 1e-9);
});

test('fromRotationMatrix：各分支往返一致（含非对角主导情形）', () => {
  const cases = [
    q.IDENTITY_QUATERNION,
    q.fromAxisAngle(vec3(0, 0, 1), 0.4),
    q.fromAxisAngle(vec3(1, 0, 0), 0.7),
    q.fromAxisAngle(vec3(0, 1, 0), 1.2),
    q.fromEuler(0.3, -0.4, 2.1),
    q.fromEuler(1.2, 1.5, -0.8), // 绕 x 主导，走 x 分支
  ];
  for (const original of cases) {
    const round = q.fromRotationMatrix(q.toRotationMatrix(original));
    const dot = Math.abs(original.w * round.w + original.x * round.x + original.y * round.y + original.z * round.z);
    assert.ok(Math.abs(dot - 1) < 1e-12, `round-trip 失败：dot=${dot}`);
    // 矩阵本身也须逐元素还原
    const mat = q.toRotationMatrix(round);
    const expected = q.toRotationMatrix(original);
    for (let i = 0; i < 9; i++) assert.ok(Math.abs(mat[i]! - expected[i]!) < 1e-12);
  }
});