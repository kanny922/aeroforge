import { test } from 'node:test';
import assert from 'node:assert/strict';
import { vec3 } from '@aeroforge/sim-core';
import { astarPlan, type GridWorld } from './astar.js';

/** 单层网格：x∈[0,8]，y∈[0,8]，z∈[−2.25,−1.75]，分辨率 0.25 */
const world: GridWorld = {
  obstacles: [],
  bounds: { min: vec3.vec3(0, 0, -2.25), max: vec3.vec3(8, 8, -1.75) },
  resolution: 0.25,
};

function wallWorld(): GridWorld {
  return {
    obstacles: [
      { min: vec3.vec3(3.75, 0, -3), max: vec3.vec3(4.25, 5, -1) }, // 横墙，上方 y∈[5,8] 留绕行通道
    ],
    bounds: world.bounds,
    resolution: 0.25,
  };
}

function blockWorld(): GridWorld {
  return {
    obstacles: [
      { min: vec3.vec3(3.5, 2, -3), max: vec3.vec3(4.5, 4, -1) }, // 中央小块，直线必经
    ],
    bounds: world.bounds,
    resolution: 0.25,
  };
}

test('绕障：横墙两侧无障碍，A* 找到可行路径且端点正确', () => {
  const result = astarPlan(vec3.vec3(0.5, 4, -2), vec3.vec3(7.5, 4, -2), wallWorld());
  assert.ok(result, '应找到路径');
  const path = result.path;
  assert.ok(vec3.length(vec3.subtract(path[0]!, vec3.vec3(0.5, 4, -2))) < 0.5);
  assert.ok(vec3.length(vec3.subtract(path[path.length - 1]!, vec3.vec3(7.5, 4, -2))) < 0.5);
  for (const point of path) {
    const insideWall = point.x >= 3.75 && point.x <= 4.25 && point.y >= 0 && point.y <= 5;
    assert.ok(!insideWall, `路径点穿墙：${JSON.stringify(point)}`);
  }
});

test('障碍距离罚项：罚权增大后路径最小净空显著提升', () => {
  const unpenalized = astarPlan(vec3.vec3(0.5, 3, -2), vec3.vec3(7.5, 3, -2), blockWorld(), { penaltyWeight: 0 });
  const penalized = astarPlan(vec3.vec3(0.5, 3, -2), vec3.vec3(7.5, 3, -2), blockWorld(), { penaltyWeight: 10, safeDistance: 0.5 });
  assert.ok(unpenalized && penalized);
  const minClearance = (points: readonly { x: number; y: number; z: number }[]): number => {
    let nearest = Infinity;
    for (const point of points) {
      const dx = Math.max(3.5 - point.x, 0, point.x - 4.5);
      const dy = Math.max(2 - point.y, 0, point.y - 4);
      nearest = Math.min(nearest, Math.sqrt(dx * dx + dy * dy));
    }
    return nearest;
  };
  const clearanceWithout = minClearance(unpenalized.path);
  const clearanceWith = minClearance(penalized.path);
  assert.ok(clearanceWith > clearanceWithout, `净空应提升：罚=${clearanceWith}，无罚=${clearanceWithout}`);
  assert.ok(clearanceWith >= 0.45, `罚后净空应 ≥ safeDistance−栅格误差：${clearanceWith}`);
});

test('起点在障碍内 → null', () => {
  const blocked = astarPlan(vec3.vec3(4, 3, -2), vec3.vec3(7.5, 3, -2), blockWorld());
  assert.equal(blocked, null);
});

test('空场景：路径近似直线，代价 ≈ 欧氏距离', () => {
  const result = astarPlan(vec3.vec3(0.5, 3, -2), vec3.vec3(7.5, 3, -2), world);
  assert.ok(result);
  const euclidean = 7;
  assert.ok(result.cost < euclidean * 1.2, `代价=${result.cost}`);
  for (const point of result.path) assert.ok(Math.abs(point.y - 3) < 0.3);
});

test('确定性：两次规划逐点一致', () => {
  const first = astarPlan(vec3.vec3(0.5, 4, -2), vec3.vec3(7.5, 4, -2), wallWorld());
  const second = astarPlan(vec3.vec3(0.5, 4, -2), vec3.vec3(7.5, 4, -2), wallWorld());
  assert.deepStrictEqual(first, second);
});
