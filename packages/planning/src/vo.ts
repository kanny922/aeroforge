/**
 * 速度障碍（VO）局部避障（3D）。
 * 物理含义：对每个障碍（动/静球体）构造速度禁区——在时域 τ 内与障碍相撞的
 * 所有速度的集合；候选速度在禁区外最小化与偏好速度的偏差。
 * 候选集：斐波那契球面方向 × 速度档 + 偏好速度 + 停止（确定性，无随机源）。
 * 相撞判据：相对运动最近距离（截断 τ 的胶囊-球求交，精确）。
 * 参考：Fiorini & Shiller 1998。
 */

import { vec3, type Aabb, type Vec3 } from '@aeroforge/sim-core';

export interface MovingObstacle {
  readonly position: Vec3;
  readonly velocity: Vec3;
  /** 障碍半径，m */
  readonly radius: number;
}

export interface VelocityObstacleOptions {
  /** 相撞预警时域，s，默认 2.0 */
  readonly timeHorizon?: number;
  /** 候选速度上限，m/s，默认 10 */
  readonly maxSpeed?: number;
  /** 斐波那契球面方向数，默认 120 */
  readonly directionCount?: number;
  /** 每方向速度档数（maxSpeed·k/speedCount），默认 5 */
  readonly speedCount?: number;
  /** 本机半径 + 附加安全距离，m，默认 0.6 */
  readonly ownRadius?: number;
}

/** 斐波那契球面均匀方向 */
function fibonacciSphereDirections(count: number): Vec3[] {
  const goldenAngle = Math.PI * (3 - Math.sqrt(5));
  const directions: Vec3[] = [];
  for (let i = 0; i < count; i++) {
    const z = 1 - (2 * (i + 0.5)) / count;
    const radius = Math.sqrt(Math.max(0, 1 - z * z));
    const theta = goldenAngle * i;
    directions.push(vec3.vec3(radius * Math.cos(theta), radius * Math.sin(theta), z));
  }
  return directions;
}

/** 候选速度是否与时域 τ 内某障碍相撞（相对运动胶囊-球求交） */
function collides(position: Vec3, candidate: Vec3, obstacle: MovingObstacle, timeHorizon: number, combinedRadius: number): boolean {
  const relativePosition = vec3.subtract(position, obstacle.position);
  const relativeVelocity = vec3.subtract(candidate, obstacle.velocity);
  const positionSq = vec3.lengthSquared(relativePosition);
  if (positionSq <= combinedRadius * combinedRadius) return true;
  const velocitySq = vec3.lengthSquared(relativeVelocity);
  if (velocitySq < 1e-12) return false;
  let closestTime = -vec3.dot(relativePosition, relativeVelocity) / velocitySq;
  closestTime = Math.max(0, Math.min(timeHorizon, closestTime));
  const closest = vec3.addScaled(relativePosition, relativeVelocity, closestTime);
  return vec3.lengthSquared(closest) <= combinedRadius * combinedRadius;
}

/** 候选速度的禁区侵犯量（>0 表示安全裕度） */
function safetyMargin(position: Vec3, candidate: Vec3, obstacles: readonly MovingObstacle[], timeHorizon: number, ownRadius: number): number {
  let margin = Infinity;
  for (const obstacle of obstacles) {
    const combinedRadius = obstacle.radius + ownRadius;
    const relativePosition = vec3.subtract(position, obstacle.position);
    const relativeVelocity = vec3.subtract(candidate, obstacle.velocity);
    const velocitySq = vec3.lengthSquared(relativeVelocity);
    if (velocitySq < 1e-12) {
      margin = Math.min(margin, vec3.length(relativePosition) - combinedRadius);
      continue;
    }
    let closestTime = -vec3.dot(relativePosition, relativeVelocity) / velocitySq;
    closestTime = Math.max(0, Math.min(timeHorizon, closestTime));
    margin = Math.min(margin, vec3.length(vec3.addScaled(relativePosition, relativeVelocity, closestTime)) - combinedRadius);
  }
  return margin;
}

/** 静态 AABB 障碍 → 球体（中心 + 外接半径），供 VO 使用 */
export function spheresFromAabbs(obstacles: readonly Aabb[]): MovingObstacle[] {
  return obstacles.map((box) => {
    const center = vec3.scale(vec3.add(box.min, box.max), 0.5);
    return { position: center, velocity: vec3.ZERO_VEC3, radius: 0.5 * vec3.length(vec3.subtract(box.max, box.min)) };
  });
}

/**
 * 计算安全速度：禁区外离 preferred 最近的候选；全部候选均不安全时
 * 返回安全裕度最大的候选（最小侵犯）。障碍为空时返回 preferred 本身。
 */
export function computeSafeVelocity(
  preferred: Vec3,
  position: Vec3,
  obstacles: readonly MovingObstacle[],
  options: VelocityObstacleOptions = {},
): Vec3 {
  if (obstacles.length === 0) return preferred;
  const timeHorizon = options.timeHorizon ?? 2.0;
  const maxSpeed = options.maxSpeed ?? 10;
  const directionCount = options.directionCount ?? 120;
  const speedCount = options.speedCount ?? 5;
  const ownRadius = options.ownRadius ?? 0.6;
  const preferredSpeed = vec3.length(preferred);
  const candidates: Vec3[] = [preferred, vec3.ZERO_VEC3];
  for (const direction of fibonacciSphereDirections(directionCount)) {
    for (let k = 1; k <= speedCount; k++) {
      candidates.push(vec3.scale(direction, (maxSpeed * k) / speedCount));
    }
  }
  if (preferredSpeed > 1e-9) candidates.push(vec3.scale(preferred, maxSpeed / preferredSpeed));
  let best: Vec3 | null = null;
  let bestCost = Infinity;
  let bestFallback: Vec3 | null = null;
  let bestFallbackMargin = -Infinity;
  for (const candidate of candidates) {
    let feasible = true;
    for (const obstacle of obstacles) {
      if (collides(position, candidate, obstacle, timeHorizon, obstacle.radius + ownRadius)) {
        feasible = false;
        break;
      }
    }
    if (feasible) {
      const cost = vec3.lengthSquared(vec3.subtract(candidate, preferred));
      if (cost < bestCost) {
        bestCost = cost;
        best = candidate;
      }
    } else {
      const margin = safetyMargin(position, candidate, obstacles, timeHorizon, ownRadius);
      if (margin > bestFallbackMargin) {
        bestFallbackMargin = margin;
        bestFallback = candidate;
      }
    }
  }
  return best ?? bestFallback ?? preferred;
}
