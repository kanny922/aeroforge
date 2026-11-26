/**
 * 参考轨迹测试：各 course 的起点/终点/时长/分段窗口，穿门航向，
 * 悬停相位（warehouse 拍照点），以及编队沿 x 平移。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { vec3 } from '@aeroforge/sim-core';
import { GATE_CENTER_Z } from './geometry.js';
import { loadBuiltinLevel } from './levels.js';
import { createMissionReference, referenceForAircraft } from './reference.js';

const EPS = 1e-6;

test('reference：square 起点终点闭合，4 段窗口，边 1 沿 +x、边 2 沿 +y', () => {
  const reference = createMissionReference(loadBuiltinLevel('square-01'));
  assert.ok(Math.abs(reference.start.x) < EPS && Math.abs(reference.start.y) < EPS, `start=${JSON.stringify(reference.start)}`);
  assert.ok(Math.abs(reference.start.z + 2) < EPS);
  assert.ok(Math.abs(reference.goal.x) < EPS && Math.abs(reference.goal.y) < EPS, `goal=${JSON.stringify(reference.goal)}`);
  assert.equal(reference.windows.length, 4);
  assert.deepStrictEqual(reference.windows.map((window) => window.label), ['边 1', '边 2', '边 3', '边 4']);
  assert.ok(reference.duration > 10 && reference.duration < 12, `duration=${reference.duration}`);
  const edgeOne = reference.evaluate(reference.windows[0]!.end * 0.5);
  assert.ok(edgeOne.velocity.x > 1, `vx=${edgeOne.velocity.x}`);
  assert.ok(Math.abs(edgeOne.yaw) < 0.2, `yaw=${edgeOne.yaw}`);
  const edgeTwo = reference.evaluate((reference.windows[1]!.start + reference.windows[1]!.end) / 2);
  assert.ok(edgeTwo.velocity.y > 1, `vy=${edgeTwo.velocity.y}`);
  assert.ok(Math.abs(edgeTwo.yaw - Math.PI / 2) < 0.2, `yaw=${edgeTwo.yaw}`);
});

test('reference：gate 按门中心串联，起点 x=0、终点 x=20、飞行高度 = 门中心', () => {
  const reference = createMissionReference(loadBuiltinLevel('gate-01'));
  assert.ok(Math.abs(reference.start.x) < EPS);
  assert.ok(Math.abs(reference.start.z - GATE_CENTER_Z) < EPS);
  assert.ok(Math.abs(reference.goal.x - 20) < EPS);
  assert.equal(reference.windows.length, 6);
  assert.deepStrictEqual(
    reference.windows.map((window) => window.label),
    ['穿门 1', '穿门 2', '穿门 3', '穿门 4', '穿门 5', '退出'],
  );
  for (const time of [1, 4, 8, 12]) {
    const sample = reference.evaluate(time);
    assert.ok(Math.abs(sample.position.y) < 1e-6 && Math.abs(sample.position.z - GATE_CENTER_Z) < 1e-6);
  }
});

test('reference：warehouse 两个拍照悬停相位（速度 0、位置固定、时长 2s）', () => {
  const reference = createMissionReference(loadBuiltinLevel('warehouse'));
  const labels = reference.windows.map((window) => window.label);
  const holdIndex = labels.indexOf('悬停 3');
  assert.ok(holdIndex >= 0, labels.join(','));
  const hold = reference.windows[holdIndex]!;
  assert.ok(Math.abs(hold.end - hold.start - 2) < EPS);
  const sample = reference.evaluate((hold.start + hold.end) / 2);
  assert.deepStrictEqual(sample.position, vec3.vec3(2.5, 0, -2));
  assert.deepStrictEqual(sample.velocity, vec3.ZERO_VEC3);
  assert.deepStrictEqual(sample.acceleration, vec3.ZERO_VEC3);
});

test('reference：hover 为定点悬停，时长取关卡 durationSeconds', () => {
  const level = loadBuiltinLevel('hover-01');
  const reference = createMissionReference(level);
  assert.equal(reference.duration, level.durationSeconds);
  const sample = reference.evaluate(level.durationSeconds / 2);
  assert.deepStrictEqual(sample.position, vec3.vec3(0, 0, -2));
  assert.deepStrictEqual(sample.velocity, vec3.ZERO_VEC3);
});

test('reference：编队三机沿 x 等距平移 ±2m，且越界编号抛错', () => {
  const level = loadBuiltinLevel('formation');
  assert.equal(level.formation?.count, 3);
  const xs = [0, 1, 2].map((index) => referenceForAircraft(level, index).start.x);
  xs.forEach((x, index) => assert.ok(Math.abs(x - (index - 1) * 2) < EPS, `x=${xs.join(',')}`));
  assert.throws(() => referenceForAircraft(level, 3), /超出编队规模/);
});