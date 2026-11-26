/**
 * 障碍几何测试：NED AABB 单调（min ≤ max）、门洞净空（中心可穿过、立柱/顶梁命中）、
 * 各类障碍默认尺寸，以及全部内置关卡的几何断言。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { isInsideObstacle, vec3 } from '@aeroforge/sim-core';
import { createLevelWorld, GATE_CENTER_Z, levelObstacleAabbs, obstacleBoxes } from './geometry.js';
import { loadBuiltinLevels } from './levels.js';

const EPS = 1e-9;

function assertVec(actual: { x: number; y: number; z: number }, expected: readonly [number, number, number]): void {
  for (const [axis, value] of [['x', expected[0]], ['y', expected[1]], ['z', expected[2]]] as const) {
    assert.ok(Math.abs(actual[axis] - value) < EPS, `${axis}: ${actual[axis]} ≠ ${value}`);
  }
}

test('geometry：所有内置关卡 AABB 单调（min ≤ max）', () => {
  for (const level of loadBuiltinLevels()) {
    const boxes = levelObstacleAabbs(level);
    for (const box of boxes) {
      assert.ok(box.min.x <= box.max.x, `${level.id} x`);
      assert.ok(box.min.y <= box.max.y, `${level.id} y`);
      assert.ok(box.min.z <= box.max.z, `${level.id} z`);
    }
  }
});

test('geometry：ringGate 门洞净宽 2.4 × 净高 2.2（中心不命中，立柱/顶梁命中）', () => {
  const boxes = obstacleBoxes({ kind: 'ringGate', center: [4, 0] });
  assert.equal(boxes.length, 3);
  const world = createLevelWorld({
    id: 'g',
    name: 'g',
    difficulty: 1,
    course: 'gate',
    durationSeconds: 10,
    drone: {},
    wind: { mean: [0, 0, 0], turbulenceSigma: 0 },
    obstacles: [{ kind: 'ringGate', center: [4, 0] }],
    scoring: { weights: { time: 1 } },
  });
  assert.equal(isInsideObstacle(world, vec3.vec3(4, 0, GATE_CENTER_Z)), false, '门洞中心应可穿过');
  assert.equal(isInsideObstacle(world, vec3.vec3(4, 1.35, GATE_CENTER_Z)), true, '右立柱应命中');
  assert.equal(isInsideObstacle(world, vec3.vec3(4, -1.35, GATE_CENTER_Z)), true, '左立柱应命中');
  assert.equal(isInsideObstacle(world, vec3.vec3(4, 0, -2.3)), true, '顶梁应命中');
  assert.equal(isInsideObstacle(world, vec3.vec3(4, 0, -0.2)), false, '门洞下方仍净空');
});

test('geometry：shelf / tower / pipe 默认尺寸与 NED 区间', () => {
  const [shelf] = obstacleBoxes({ kind: 'shelf', center: [0, 0] });
  assert.deepStrictEqual(shelf!.min, { x: -1.2, y: -0.6, z: -2 });
  assert.deepStrictEqual(shelf!.max, { x: 1.2, y: 0.6, z: 0 });
  const [tower] = obstacleBoxes({ kind: 'tower', center: [1, 1] });
  assert.deepStrictEqual(tower!.min, { x: 0.5, y: 0.5, z: -6 });
  assert.deepStrictEqual(tower!.max, { x: 1.5, y: 1.5, z: 0 });
  const [pipe] = obstacleBoxes({ kind: 'pipe', center: [0, 0] });
  assertVec(pipe!.min, [-2, -0.3, -1.7]);
  assertVec(pipe!.max, [2, 0.3, -1.1]);
});

test('geometry：size 覆盖生效且仍单调', () => {
  const [wide] = obstacleBoxes({ kind: 'tower', center: [0, 0], size: [2, 2, 3] });
  assert.deepStrictEqual(wide!.min, { x: -1, y: -1, z: -3 });
  assert.deepStrictEqual(wide!.max, { x: 1, y: 1, z: 0 });
});

test('geometry：gate-01 的门阵列全部位于 y=0 且可穿', () => {
  const level = loadBuiltinLevels().find((candidate) => candidate.id === 'gate-01')!;
  const gates = level.obstacles.filter((obstacle) => obstacle.kind === 'ringGate');
  assert.equal(gates.length, 5);
  assert.deepStrictEqual(gates.map((gate) => gate.center[0]), [4, 7, 10, 13, 16]);
  const world = createLevelWorld(level);
  for (const gate of gates) {
    assert.equal(isInsideObstacle(world, vec3.vec3(gate.center[0], 0, GATE_CENTER_Z)), false);
  }
});