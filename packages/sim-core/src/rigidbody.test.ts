import assert from 'node:assert/strict';
import { test } from 'node:test';
import { fromAxisAngle } from './math/quat.js';
import { GRAVITY, MASS } from './constants.js';
import {
  mechanicalEnergy,
  rotationalAcceleration,
  translationalAcceleration,
} from './rigidbody.js';
import { INERTIA_MATRIX } from './quadrotor.js';
import { makeState } from './test-fixtures.js';

test('悬停力平衡：机体系 −mg 推力抵消重力，加速度为零', () => {
  const a = translationalAcceleration(MASS, makeState().attitude, { x: 0, y: 0, z: -MASS * GRAVITY });
  assert.ok(Math.abs(a.x) < 1e-12 && Math.abs(a.y) < 1e-12 && Math.abs(a.z) < 1e-12);
});

test('横滚 0.2 rad 时推力产生 +y 水平加速度（NED 右手系）', () => {
  const attitude = fromAxisAngle({ x: 1, y: 0, z: 0 }, 0.2);
  const a = translationalAcceleration(MASS, attitude, { x: 0, y: 0, z: -MASS * GRAVITY });
  assert.ok(Math.abs(a.y - GRAVITY * Math.sin(0.2)) < 1e-12);
  assert.ok(Math.abs(a.z - GRAVITY * (1 - Math.cos(0.2))) < 1e-12);
});

test('纯滚转力矩：α_x = τ_x / J_xx', () => {
  const alpha = rotationalAcceleration(INERTIA_MATRIX, { x: 0, y: 0, z: 0 }, { x: 0.3, y: 0, z: 0 });
  assert.ok(Math.abs(alpha.x - 0.3 / 0.029125) < 1e-9);
  assert.ok(Math.abs(alpha.y) < 1e-12 && Math.abs(alpha.z) < 1e-12);
});

test('陀螺耦合：ω=(1,0,10) 零力矩时产生 +y 角加速度', () => {
  const alpha = rotationalAcceleration(INERTIA_MATRIX, { x: 1, y: 0, z: 10 }, { x: 0, y: 0, z: 0 });
  const expectedY = (10 * 0.029125 - 1 * 0.055225 * 10) / -0.029125;
  assert.ok(Math.abs(alpha.x) < 1e-12);
  assert.ok(Math.abs(alpha.y - expectedY) < 1e-9);
});

test('机械能：动能 + 势能 + 转动能数值正确', () => {
  const state = makeState({ velocity: { x: 1, y: 2, z: 3 }, angularVelocity: { x: 0.1, y: 0, z: 0 } });
  const expected = 0.5 * MASS * 14 + MASS * GRAVITY * 2 + 0.5 * 0.029125 * 0.01;
  assert.ok(Math.abs(mechanicalEnergy(state, MASS, INERTIA_MATRIX) - expected) < 1e-12);
});