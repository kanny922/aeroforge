import { test } from 'node:test';
import assert from 'node:assert/strict';
import { createPrng, createWorld, vec3, type Aabb, type World } from '@aeroforge/sim-core';
import { rrtStarPlan } from './rrtstar.js';

const bounds: Aabb = { min: vec3.vec3(0, 0, -2.5), max: vec3.vec3(8, 8, -1.5) };
const wallWorld: World = createWorld(
  [{ min: vec3.vec3(3.75, 0, -3), max: vec3.vec3(4.25, 5, -1) }],
  -1e9,
);
const start = vec3.vec3(0.5, 4, -2);
const goal = vec3.vec3(7.5, 4, -2);

function options(seed: number) {
  return { prng: createPrng(seed), world: wallWorld, bounds, maxIterations: 2000, stepSize: 0.5 };
}

function pathClearOfObstacles(path: readonly { x: number; y: number; z: number }[], world: World, margin: number): boolean {
  const sampleCount = 40;
  for (let i = 0; i + 1 < path.length; i++) {
    for (let k = 0; k <= sampleCount; k++) {
      const t = k / sampleCount;
      const point = vec3.vec3(
        path[i]!.x + t * (path[i + 1]!.x - path[i]!.x),
        path[i]!.y + t * (path[i + 1]!.y - path[i]!.y),
        path[i]!.z + t * (path[i + 1]!.z - path[i]!.z),
      );
      for (const box of world.obstacles) {
        if (
          point.x > box.min.x - margin && point.x < box.max.x + margin &&
          point.y > box.min.y - margin && point.y < box.max.y + margin &&
          point.z > box.min.z - margin && point.z < box.max.z + margin
        ) {
          return false;
        }
      }
    }
  }
  return true;
}

test('绕障：RRT* 找到无碰撞路径且端点正确', () => {
  const path = rrtStarPlan(start, goal, options(42));
  assert.ok(path, '应找到路径');
  assert.ok(vec3.length(vec3.subtract(path[0]!, start)) < 1e-9);
  assert.ok(vec3.length(vec3.subtract(path[path.length - 1]!, goal)) < 1e-9);
  assert.ok(pathClearOfObstacles(path, wallWorld, 0.05), '路径不应穿过障碍');
});

test('确定性：相同种子两次规划逐点一致', () => {
  const first = rrtStarPlan(start, goal, options(7));
  const second = rrtStarPlan(start, goal, options(7));
  assert.deepStrictEqual(first, second);
});

test('目标在障碍内 → null', () => {
  const blocked = rrtStarPlan(start, vec3.vec3(4, 4, -2), options(42));
  assert.equal(blocked, null);
});
