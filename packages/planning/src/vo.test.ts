import { test } from 'node:test';
import assert from 'node:assert/strict';
import { vec3, type Vec3 } from '@aeroforge/sim-core';
import { computeSafeVelocity, spheresFromAabbs, type MovingObstacle } from './vo.js';

const position = vec3.vec3(0, 0, -2);

/** 时域 τ 内沿速度 v 运动与障碍的最小间距（模拟验证用） */
function minSeparationOverHorizon(position: Vec3, velocity: Vec3, obstacle: MovingObstacle, timeHorizon: number, ownRadius: number): number {
  let nearest = Infinity;
  for (let step = 0; step <= 200; step++) {
    const t = (timeHorizon * step) / 200;
    const own = vec3.addScaled(position, velocity, t);
    const other = vec3.addScaled(obstacle.position, obstacle.velocity, t);
    nearest = Math.min(nearest, vec3.length(vec3.subtract(own, other)) - obstacle.radius - ownRadius);
  }
  return nearest;
}

test('正前方静态障碍：安全速度偏转且时域内不相撞', () => {
  const obstacle = { position: vec3.vec3(0, 5, -2), velocity: vec3.ZERO_VEC3, radius: 1 };
  const preferred = vec3.vec3(0, 3, 0);
  const safe = computeSafeVelocity(preferred, position, [obstacle], { timeHorizon: 2 });
  assert.ok(vec3.lengthSquared(vec3.subtract(safe, preferred)) > 1e-6, '应偏离偏好速度');
  assert.ok(minSeparationOverHorizon(position, safe, obstacle, 2, 0.6) > -0.05, '时域内不得相撞');
});

test('无障碍：原样返回偏好速度', () => {
  const preferred = vec3.vec3(1, 2, 0.5);
  const safe = computeSafeVelocity(preferred, position, []);
  assert.deepStrictEqual(safe, preferred);
});

test('同速同向障碍（相对静止）：偏好速度安全', () => {
  const obstacle = { position: vec3.vec3(0, 5, -2), velocity: vec3.vec3(0, 3, 0), radius: 1 };
  const preferred = vec3.vec3(0, 3, 0);
  const safe = computeSafeVelocity(preferred, position, [obstacle]);
  assert.deepStrictEqual(safe, preferred);
});

test('迎面而来障碍：偏好速度相撞，输出必须避让', () => {
  const obstacle = { position: vec3.vec3(0, 5, -2), velocity: vec3.vec3(0, -3, 0), radius: 1 };
  const preferred = vec3.vec3(0, 3, 0);
  assert.ok(minSeparationOverHorizon(position, preferred, obstacle, 2, 0.6) < 0, '前提：偏好速度确实相撞');
  const safe = computeSafeVelocity(preferred, position, [obstacle]);
  assert.ok(minSeparationOverHorizon(position, safe, obstacle, 2, 0.6) > -0.05, '输出必须避让');
});

test('AABB → 球体：中心与外接半径正确', () => {
  const spheres = spheresFromAabbs([{ min: vec3.vec3(0, 0, -3), max: vec3.vec3(2, 4, -1) }]);
  assert.equal(spheres.length, 1);
  assert.deepStrictEqual(spheres[0]!.position, vec3.vec3(1, 2, -2));
  assert.ok(Math.abs(spheres[0]!.radius - Math.sqrt(1 + 4 + 1)) < 1e-12);
});

test('确定性：相同输入两次输出逐位一致', () => {
  const obstacles = [
    { position: vec3.vec3(0, 5, -2), velocity: vec3.ZERO_VEC3, radius: 1 },
    { position: vec3.vec3(2, 2, -2), velocity: vec3.vec3(-1, 0, 0), radius: 0.5 },
  ];
  const preferred = vec3.vec3(0.5, 2, 0.2);
  const first = computeSafeVelocity(preferred, position, obstacles);
  const second = computeSafeVelocity(preferred, position, obstacles);
  assert.deepStrictEqual(first, second);
});
