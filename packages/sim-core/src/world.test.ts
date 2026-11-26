import assert from 'node:assert/strict';
import { test } from 'node:test';
import {
  createWorld,
  groundHeightAt,
  isInsideObstacle,
  raycast,
  rayIntersectAabb,
} from './world.js';

const BOX = { min: { x: -1, y: -1, z: -1 }, max: { x: 1, y: 1, z: 1 } };

test('射线正面命中 AABB：距离、命中点、法线正确', () => {
  const hit = rayIntersectAabb({ x: -5, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }, BOX);
  assert.ok(hit);
  assert.ok(Math.abs(hit.distance - 4) < 1e-12);
  assert.deepEqual(hit.normal, { x: -1, y: 0, z: 0 });
});

test('射线偏离 AABB：无命中', () => {
  assert.equal(rayIntersectAabb({ x: -5, y: 5, z: 0 }, { x: 1, y: 0, z: 0 }, BOX), null);
});

test('射线背向 AABB：无命中', () => {
  assert.equal(rayIntersectAabb({ x: -5, y: 0, z: 0 }, { x: -1, y: 0, z: 0 }, BOX), null);
});

test('射线起点在盒内：距离 0', () => {
  const hit = rayIntersectAabb({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }, BOX);
  assert.ok(hit);
  assert.equal(hit.distance, 0);
});

test('raycast 取最近障碍', () => {
  const near = { min: { x: 2, y: -1, z: -1 }, max: { x: 3, y: 1, z: 1 } };
  const far = { min: { x: 6, y: -1, z: -1 }, max: { x: 7, y: 1, z: 1 } };
  const world = createWorld([far, near]);
  const hit = raycast(world, { x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }, 100);
  assert.ok(hit);
  assert.equal(hit.obstacleIndex, 1);
  assert.ok(Math.abs(hit.distance - 2) < 1e-12);
});

test('raycast 命中地面：法线朝上（NED −z），下标 −1', () => {
  const world = createWorld();
  const hit = raycast(world, { x: 0, y: 0, z: -5 }, { x: 0, y: 0, z: 1 }, 100);
  assert.ok(hit);
  assert.ok(Math.abs(hit.distance - 5) < 1e-12);
  assert.deepEqual(hit.normal, { x: 0, y: 0, z: -1 });
  assert.equal(hit.obstacleIndex, -1);
});

test('maxDistance 截断：超出量程无命中', () => {
  const world = createWorld([BOX]);
  assert.equal(raycast(world, { x: -5, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }, 3), null);
});

test('地面高度采样与障碍内判定', () => {
  const world = createWorld([BOX], 0.5);
  assert.equal(groundHeightAt(world, 10, -3), 0.5);
  assert.equal(isInsideObstacle(world, { x: 0, y: 0, z: 0 }), true);
  assert.equal(isInsideObstacle(world, { x: 2, y: 0, z: 0 }), false);
});