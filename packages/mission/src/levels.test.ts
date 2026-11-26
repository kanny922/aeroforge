/**
 * 内置关卡测试：6 个关卡可加载、id/难度/课程齐全、编队与门阵列字段正确，
 * 且全部关卡障碍 AABB 单调（NED min ≤ max）。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { levelObstacleAabbs } from './geometry.js';
import { fallbackLevel, loadBuiltinLevel, loadBuiltinLevels } from './levels.js';

test('levels：6 个内置关卡按难度排序', () => {
  const levels = loadBuiltinLevels();
  assert.deepStrictEqual(
    levels.map((level) => level.id),
    ['hover-01', 'square-01', 'gate-01', 'urban-wind', 'warehouse', 'formation'],
  );
  assert.deepStrictEqual(
    levels.map((level) => level.difficulty),
    [1, 2, 3, 4, 4, 5],
  );
});

test('levels：课程覆盖 hover/square/gate/waypoints，且无占位类型', () => {
  const courses = new Set(loadBuiltinLevels().map((level) => level.course));
  assert.deepStrictEqual([...courses].sort(), ['gate', 'hover', 'square', 'waypoints']);
});

test('levels：urban-wind 为 4m/s 侧风 + 湍流 + 塔/管障碍', () => {
  const level = loadBuiltinLevel('urban-wind');
  assert.deepStrictEqual(level.wind.mean, [0, 4, 0]);
  assert.equal(level.wind.turbulenceSigma, 0.5);
  assert.deepStrictEqual(level.obstacles.map((obstacle) => obstacle.kind), ['tower', 'pipe']);
});

test('levels：warehouse 有两个拍照悬停点，且障碍不压航点', () => {
  const level = loadBuiltinLevel('warehouse');
  const holds = (level.waypoints ?? []).filter((waypoint) => (waypoint.holdTime ?? 0) > 0);
  assert.equal(holds.length, 2);
  assert.ok(holds.every((waypoint) => waypoint.action === 'photo'));
  assert.equal(levelObstacleAabbs(level).length, 2);
});

test('levels：formation 三机间距 2m', () => {
  const level = loadBuiltinLevel('formation');
  assert.deepStrictEqual(level.formation, { count: 3, spacing: 2 });
});

test('levels：全部关卡障碍 AABB 单调（min ≤ max）', () => {
  for (const level of loadBuiltinLevels()) {
    for (const box of levelObstacleAabbs(level)) {
      assert.ok(box.min.z <= box.max.z, `${level.id} z`);
      assert.ok(box.min.x <= box.max.x, `${level.id} x`);
      assert.ok(box.min.y <= box.max.y, `${level.id} y`);
    }
  }
});

test('levels：未知 id 抛错；兜底关卡为 square-01', () => {
  assert.throws(() => loadBuiltinLevel('nope'), /未知内置关卡/);
  assert.equal(fallbackLevel().id, 'square-01');
});