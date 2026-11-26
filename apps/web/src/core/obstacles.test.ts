import assert from 'node:assert/strict';
import { describe, it } from 'node:test';
import { createWorld, isInsideObstacle, type Vec3 } from '@aeroforge/sim-core';
import { obstacleAabbs } from './obstacles.js';

describe('obstacleAabbs', () => {
  it('全部 AABB 满足 min.z ≤ max.z（NED 区间单调）', () => {
    const aabbs = obstacleAabbs();
    assert.ok(aabbs.length > 0);
    for (const [index, box] of aabbs.entries()) {
      assert.ok(box.min.z <= box.max.z, `AABB[${index}] z 区间倒置：min.z=${box.min.z} > max.z=${box.max.z}`);
    }
  });

  it('障碍中心点测命中，货架上方悬空点不命中', () => {
    const world = createWorld(obstacleAabbs());
    const probes: readonly (readonly [string, Vec3, boolean])[] = [
      ['货架中心 (6,0,-1)', { x: 6, y: 0, z: -1 }, true],
      ['塔架中心 (-3,2.5,-3)', { x: -3, y: 2.5, z: -3 }, true],
      ['管道中心 (2,-3,-1.4)', { x: 2, y: -3, z: -1.4 }, true],
      ['货架上方 (6,0,-3)', { x: 6, y: 0, z: -3 }, false],
    ];
    for (const [label, position, expected] of probes) {
      const actual = isInsideObstacle(world, position);
      assert.equal(actual, expected, `${label} 期望 ${expected}`);
      console.log(`  [点测] ${label} → ${actual}`);
    }
  });

  it('门洞通行区不命中，门柱与上梁命中', () => {
    const world = createWorld(obstacleAabbs());
    assert.equal(isInsideObstacle(world, { x: 9, y: 0, z: -2 }), false, '门洞中心应可穿过');
    assert.equal(isInsideObstacle(world, { x: 9, y: 1.2, z: -2 }), true, '右立柱应命中');
    assert.equal(isInsideObstacle(world, { x: 9, y: 0, z: -2.8 }), true, '上梁应命中');
  });
});