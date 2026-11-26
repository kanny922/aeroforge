/**
 * 世界几何：AABB 障碍集合 + 射线求交（碰撞 / LiDAR 用）+ 地面高度采样。
 * 坐标：NED，m。射线求交用 slab 法（Kay & Kajiya 1986），返回最近命中。
 * 地面为平面 z = groundHeight（NED 向下为正，法线朝上即 −z）。
 * 纯函数、零随机性；障碍集合不可变。
 */

import type { Vec3 } from './math/vec3.js';

/** 轴对齐包围盒 */
export interface Aabb {
  readonly min: Vec3;
  readonly max: Vec3;
}

/** 射线命中结果 */
export interface RayHit {
  /** 沿射线距离，m */
  readonly distance: number;
  readonly point: Vec3;
  /** 命中面外法线（单位向量） */
  readonly normal: Vec3;
  /** 障碍下标；−1 表示地面 */
  readonly obstacleIndex: number;
}

export interface World {
  readonly obstacles: readonly Aabb[];
  /** 地面高度（NED z），m；默认 0 */
  readonly groundHeight: number;
}

export function createWorld(obstacles: readonly Aabb[] = [], groundHeight = 0): World {
  return { obstacles, groundHeight };
}

/** slab 法射线 × AABB；未命中返回 null。direction 无需归一化（distance 按 |direction| 参数化）。 */
export function rayIntersectAabb(
  origin: Vec3,
  direction: Vec3,
  box: Aabb,
): { distance: number; normal: Vec3 } | null {
  const originAxes = [origin.x, origin.y, origin.z];
  const directionAxes = [direction.x, direction.y, direction.z];
  const minAxes = [box.min.x, box.min.y, box.min.z];
  const maxAxes = [box.max.x, box.max.y, box.max.z];
  let tMin = -Infinity;
  let tMax = Infinity;
  let hitAxis = 0;
  let hitSign = 1;
  for (let axis = 0; axis < 3; axis++) {
    const o = originAxes[axis]!;
    const d = directionAxes[axis]!;
    const lo = minAxes[axis]!;
    const hi = maxAxes[axis]!;
    if (Math.abs(d) < 1e-12) {
      if (o < lo || o > hi) return null;
      continue;
    }
    let t1 = (lo - o) / d;
    let t2 = (hi - o) / d;
    let sign = -1;
    if (t1 > t2) {
      const swap = t1;
      t1 = t2;
      t2 = swap;
      sign = 1;
    }
    if (t1 > tMin) {
      tMin = t1;
      hitAxis = axis;
      hitSign = sign;
    }
    tMax = Math.min(tMax, t2);
    if (tMin > tMax) return null;
  }
  if (tMax < 0) return null;
  const distance = Math.max(tMin, 0);
  return {
    distance,
    normal: {
      x: hitAxis === 0 ? hitSign : 0,
      y: hitAxis === 1 ? hitSign : 0,
      z: hitAxis === 2 ? hitSign : 0,
    },
  };
}

/** 最近命中（障碍 + 地面）；maxDistance 之外视为无命中 */
export function raycast(
  world: World,
  origin: Vec3,
  direction: Vec3,
  maxDistance: number,
): RayHit | null {
  let best: RayHit | null = null;
  for (let i = 0; i < world.obstacles.length; i++) {
    const hit = rayIntersectAabb(origin, direction, world.obstacles[i]!);
    if (hit && hit.distance <= maxDistance && (best === null || hit.distance < best.distance)) {
      best = {
        distance: hit.distance,
        point: {
          x: origin.x + hit.distance * direction.x,
          y: origin.y + hit.distance * direction.y,
          z: origin.z + hit.distance * direction.z,
        },
        normal: hit.normal,
        obstacleIndex: i,
      };
    }
  }
  if (Math.abs(direction.z) > 1e-12) {
    const t = (world.groundHeight - origin.z) / direction.z;
    if (t >= 0 && t <= maxDistance && (best === null || t < best.distance)) {
      best = {
        distance: t,
        point: { x: origin.x + t * direction.x, y: origin.y + t * direction.y, z: world.groundHeight },
        normal: { x: 0, y: 0, z: -1 },
        obstacleIndex: -1,
      };
    }
  }
  return best;
}

/** 地面高度采样（MVP 平坦地面；接口为地形扩展预留） */
export function groundHeightAt(world: World, _x: number, _y: number): number {
  return world.groundHeight;
}

/** 点是否位于任一障碍内（碰撞检测） */
export function isInsideObstacle(world: World, position: Vec3): boolean {
  return world.obstacles.some(
    (box) =>
      position.x >= box.min.x &&
      position.x <= box.max.x &&
      position.y >= box.min.y &&
      position.y <= box.max.y &&
      position.z >= box.min.z &&
      position.z <= box.max.z,
  );
}