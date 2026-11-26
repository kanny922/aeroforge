/**
 * RRT*（采样渐近最优全局规划，与 A* 对比用）。
 * 物理含义：在边界盒内按注入 PRNG 均匀采样（宪法第 3 条），
 * 每步「选最近节点向样本延伸 → 邻域内选最优父节点 → 邻域重连」，
 * 迭代后路径代价渐近收敛于最优；输出经贪心捷径平滑的 NED 航点序列。
 * 碰撞检查：格点/线段对膨胀 clearance 后的 AABB（线段用射线求交，步长参数化）。
 * 参考：Karaman & Frazzoli 2011。
 */

import {
  createWorld,
  raycast,
  vec3,
  type Aabb,
  type Prng,
  type Vec3,
  type World,
} from '@aeroforge/sim-core';

export interface RrtStarOptions {
  /** 随机源（注入，保证可复现） */
  readonly prng: Prng;
  readonly world: World;
  readonly bounds: Aabb;
  readonly maxIterations?: number;
  /** 单步延伸长度，m，默认 0.8 */
  readonly stepSize?: number;
  /** 采样取目标点的概率，默认 0.1 */
  readonly goalBias?: number;
  /** 到达判据半径，m，默认 1.0 */
  readonly goalRadius?: number;
  /** 邻域半径（选父/重连），m，默认 2.0 */
  readonly neighborRadius?: number;
  /** 障碍附加安全距离，m，默认 0.1 */
  readonly obstacleClearance?: number;
}

interface TreeNode {
  readonly position: Vec3;
  readonly parent: number;
  readonly cost: number;
}

function inflateObstacles(obstacles: readonly Aabb[], margin: number): Aabb[] {
  return obstacles.map((box) => ({
    min: vec3.vec3(box.min.x - margin, box.min.y - margin, box.min.z - margin),
    max: vec3.vec3(box.max.x + margin, box.max.y + margin, box.max.z + margin),
  }));
}

/** 点是否与膨胀障碍碰撞 */
function pointBlocked(position: Vec3, world: World): boolean {
  for (const box of world.obstacles) {
    if (
      position.x >= box.min.x && position.x <= box.max.x &&
      position.y >= box.min.y && position.y <= box.max.y &&
      position.z >= box.min.z && position.z <= box.max.z
    ) {
      return true;
    }
  }
  return false;
}

/** 线段（膨胀障碍 + 地面避让）碰撞检查 */
function segmentBlocked(from: Vec3, to: Vec3, world: World): boolean {
  const direction = vec3.subtract(to, from);
  const hit = raycast(world, from, direction, 1);
  return hit !== null && hit.distance < 1;
}

/**
 * RRT* 规划。返回经捷径平滑的航点序列；迭代上限内未到达目标返回 null。
 */
export function rrtStarPlan(start: Vec3, goal: Vec3, options: RrtStarOptions): Vec3[] | null {
  const maxIterations = options.maxIterations ?? 1500;
  const stepSize = options.stepSize ?? 0.8;
  const goalBias = options.goalBias ?? 0.1;
  const goalRadius = options.goalRadius ?? 1.0;
  const neighborRadius = options.neighborRadius ?? 2.0;
  const clearance = options.obstacleClearance ?? 0.1;
  const world = createWorld(inflateObstacles(options.world.obstacles, clearance), -1e9);
  if (pointBlocked(start, world) || pointBlocked(goal, world)) return null;
  const prng = options.prng;
  const bounds = options.bounds;
  const nodes: TreeNode[] = [{ position: start, parent: -1, cost: 0 }];
  const samplePosition = (): Vec3 => {
    if (prng.next() < goalBias) return goal;
    return vec3.vec3(
      bounds.min.x + prng.next() * (bounds.max.x - bounds.min.x),
      bounds.min.y + prng.next() * (bounds.max.y - bounds.min.y),
      bounds.min.z + prng.next() * (bounds.max.z - bounds.min.z),
    );
  };
  let bestGoalNode = -1;
  for (let iteration = 0; iteration < maxIterations; iteration++) {
    const sample = samplePosition();
    let nearest = 0;
    let nearestDistance = Infinity;
    for (let i = 0; i < nodes.length; i++) {
      const distance = vec3.lengthSquared(vec3.subtract(nodes[i]!.position, sample));
      if (distance < nearestDistance) {
        nearestDistance = distance;
        nearest = i;
      }
    }
    const delta = vec3.subtract(sample, nodes[nearest]!.position);
    const deltaLength = vec3.length(delta);
    if (deltaLength < 1e-9) continue;
    const stepLength = Math.min(stepSize, deltaLength);
    const newPosition = vec3.add(nodes[nearest]!.position, vec3.scale(delta, stepLength / deltaLength));
    if (pointBlocked(newPosition, world) || segmentBlocked(nodes[nearest]!.position, newPosition, world)) continue;
    const neighbors: number[] = [];
    for (let i = 0; i < nodes.length; i++) {
      if (vec3.lengthSquared(vec3.subtract(nodes[i]!.position, newPosition)) <= neighborRadius * neighborRadius) neighbors.push(i);
    }
    let parent = nearest;
    let minCost = nodes[nearest]!.cost + stepLength;
    for (const candidate of neighbors) {
      const edge = vec3.length(vec3.subtract(nodes[candidate]!.position, newPosition));
      const cost = nodes[candidate]!.cost + edge;
      if (cost < minCost && !segmentBlocked(nodes[candidate]!.position, newPosition, world)) {
        parent = candidate;
        minCost = cost;
      }
    }
    const newNode = { position: newPosition, parent, cost: minCost };
    const newNodeIndex = nodes.length;
    nodes.push(newNode);
    for (const candidate of neighbors) {
      const edge = vec3.length(vec3.subtract(newPosition, nodes[candidate]!.position));
      if (minCost + edge < nodes[candidate]!.cost && !segmentBlocked(newPosition, nodes[candidate]!.position, world)) {
        nodes[candidate] = { position: nodes[candidate]!.position, parent: newNodeIndex, cost: minCost + edge };
      }
    }
    if (vec3.length(vec3.subtract(newPosition, goal)) <= goalRadius && !segmentBlocked(newPosition, goal, world)) {
      const goalCost = minCost + vec3.length(vec3.subtract(newPosition, goal));
      if (bestGoalNode === -1 || goalCost < nodes[bestGoalNode]!.cost) bestGoalNode = newNodeIndex;
    }
  }
  if (bestGoalNode === -1) return null;
  const rawPath: Vec3[] = [];
  let cursor = bestGoalNode;
  while (cursor !== -1) {
    rawPath.push(nodes[cursor]!.position);
    cursor = nodes[cursor]!.parent;
  }
  rawPath.reverse();
  rawPath.push(goal);
  return smoothPath(rawPath, world);
}

/** 贪心捷径平滑：反复尝试连接不相邻航点，能直连则删中间点 */
function smoothPath(path: Vec3[], world: World): Vec3[] {
  const smoothed = [...path];
  let changed = true;
  let passes = 0;
  while (changed && passes < 20) {
    changed = false;
    passes++;
    for (let i = 0; i + 2 < smoothed.length; i++) {
      for (let j = smoothed.length - 1; j > i + 1; j--) {
        if (!segmentBlocked(smoothed[i]!, smoothed[j]!, world)) {
          smoothed.splice(i + 1, j - i - 1);
          changed = true;
          break;
        }
      }
    }
  }
  return smoothed;
}
