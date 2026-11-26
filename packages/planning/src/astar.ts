/**
 * 3D 栅格 A*（26 邻域），全局路径规划。
 * 物理含义：在 AABB 障碍与边界包围盒内，从 start 到 goal 求最短可行格点路径；
 * 边代价 = 欧氏边长 × (1 + 障碍距离罚)，离障碍越近罚越大（通道居中偏好）；
 * 26 邻域对角线边按 collisionStep 细采样防穿过薄障碍棱角。
 * 启发式 h = 直线欧氏距离（乘 1+1e-6 破平局），代价乘子 ≥1 故可采纳。
 * 确定性：无随机源；邻域遍历顺序固定。参考：Hart, Nilsson & Raphael 1968。
 */

import { createWorld, isInsideObstacle, vec3, type Aabb, type Vec3 } from '@aeroforge/sim-core';

export interface GridWorld {
  readonly obstacles: readonly Aabb[];
  readonly bounds: Aabb;
  /** 栅格分辨率，m */
  readonly resolution: number;
}

export interface AstarOptions {
  /** 障碍安全距离，m；格点距障碍 < safeDistance 时罚项生效，默认 0.3 */
  readonly safeDistance?: number;
  /** 罚项权重，1/m²；边代价乘 (1 + weight·max(0, safeDistance−d)²)，默认 10 */
  readonly penaltyWeight?: number;
  /** 边碰撞细采样步长，m，默认 resolution/2 */
  readonly collisionStep?: number;
}

/** 最小二叉堆（按 f 值），A* 开集 */
class MinHeap {
  private readonly priorities: number[] = [];
  private readonly items: number[] = [];

  get size(): number {
    return this.items.length;
  }

  push(priority: number, item: number): void {
    const priorities = this.priorities;
    const items = this.items;
    priorities.push(priority);
    items.push(item);
    let i = items.length - 1;
    while (i > 0) {
      const parent = (i - 1) >> 1;
      if (priorities[parent]! <= priorities[i]!) break;
      this.swap(i, parent);
      i = parent;
    }
  }

  pop(): { priority: number; item: number } {
    const priorities = this.priorities;
    const items = this.items;
    this.swap(0, items.length - 1);
    const priority = priorities.pop()!;
    const item = items.pop()!;
    let i = 0;
    for (;;) {
      const left = 2 * i + 1;
      const right = left + 1;
      if (left >= items.length) break;
      let smaller = left;
      if (right < items.length && priorities[right]! < priorities[left]!) smaller = right;
      if (priorities[smaller]! >= priorities[i]!) break;
      this.swap(i, smaller);
      i = smaller;
    }
    return { priority, item };
  }

  private swap(a: number, b: number): void {
    const priorities = this.priorities;
    const items = this.items;
    const p = priorities[a]!;
    priorities[a] = priorities[b]!;
    priorities[b] = p;
    const it = items[a]!;
    items[a] = items[b]!;
    items[b] = it;
  }
}

/** 点到 AABB 的欧氏距离（含盒内 0） */
function pointAabbDistance(point: Vec3, box: Aabb): number {
  const dx = Math.max(box.min.x - point.x, 0, point.x - box.max.x);
  const dy = Math.max(box.min.y - point.y, 0, point.y - box.max.y);
  const dz = Math.max(box.min.z - point.z, 0, point.z - box.max.z);
  return Math.sqrt(dx * dx + dy * dy + dz * dz);
}

export interface AstarResult {
  /** NED 航点序列（含起终点，格点中心坐标） */
  readonly path: readonly Vec3[];
  /** 路径总代价（含罚项） */
  readonly cost: number;
  /** 扩展格点数（调试/报告用） */
  readonly expanded: number;
}

/**
 * 3D 栅格 A*。start/goal 吸附到最近自由格点；起终点在障碍内或无路径时返回 null。
 */
export function astarPlan(start: Vec3, goal: Vec3, world: GridWorld, options: AstarOptions = {}): AstarResult | null {
  const resolution = world.resolution;
  const safeDistance = options.safeDistance ?? 0.3;
  const penaltyWeight = options.penaltyWeight ?? 10;
  const collisionStep = options.collisionStep ?? resolution / 2;
  const obstacleWorld = createWorld(world.obstacles, -1e9);
  const nx = Math.max(1, Math.ceil((world.bounds.max.x - world.bounds.min.x) / resolution));
  const ny = Math.max(1, Math.ceil((world.bounds.max.y - world.bounds.min.y) / resolution));
  const nz = Math.max(1, Math.ceil((world.bounds.max.z - world.bounds.min.z) / resolution));
  const cellCount = nx * ny * nz;
  const min = world.bounds.min;
  const indexOf = (ix: number, iy: number, iz: number): number => ix + nx * (iy + ny * iz);
  const centerOf = (cell: number): Vec3 => {
    const ix = cell % nx;
    const iy = ((cell - ix) / nx) % ny;
    const iz = Math.floor(cell / (nx * ny));
    return vec3.vec3(min.x + (ix + 0.5) * resolution, min.y + (iy + 0.5) * resolution, min.z + (iz + 0.5) * resolution);
  };
  const distanceToObstacles = new Float32Array(cellCount);
  for (let cell = 0; cell < cellCount; cell++) {
    const center = centerOf(cell);
    let nearest = Infinity;
    for (const box of world.obstacles) nearest = Math.min(nearest, pointAabbDistance(center, box));
    distanceToObstacles[cell] = nearest;
  }
  const freeCellNear = (position: Vec3): number => {
    const ix = Math.round((position.x - min.x) / resolution - 0.5);
    const iy = Math.round((position.y - min.y) / resolution - 0.5);
    const iz = Math.round((position.z - min.z) / resolution - 0.5);
    if (ix < 0 || iy < 0 || iz < 0 || ix >= nx || iy >= ny || iz >= nz) return -1;
    return indexOf(ix, iy, iz);
  };
  const startCell = freeCellNear(start);
  const goalCell = freeCellNear(goal);
  if (startCell < 0 || goalCell < 0 || isInsideObstacle(obstacleWorld, centerOf(startCell)) || isInsideObstacle(obstacleWorld, centerOf(goalCell))) {
    return null;
  }
  const startCenter = centerOf(startCell);
  const goalCenter = centerOf(goalCell);
  const segmentBlocked = (from: Vec3, to: Vec3): boolean => {
    const delta = vec3.subtract(to, from);
    const length = vec3.length(delta);
    const samples = Math.max(2, Math.ceil(length / collisionStep));
    for (let i = 1; i < samples; i++) {
      if (isInsideObstacle(obstacleWorld, vec3.addScaled(from, delta, i / samples))) return true;
    }
    return false;
  };
  const offsets: [number, number, number][] = [];
  for (let dx = -1; dx <= 1; dx++) {
    for (let dy = -1; dy <= 1; dy++) {
      for (let dz = -1; dz <= 1; dz++) {
        if (dx !== 0 || dy !== 0 || dz !== 0) offsets.push([dx, dy, dz]);
      }
    }
  }
  const gScore = new Float64Array(cellCount).fill(Infinity);
  const parent = new Int32Array(cellCount).fill(-1);
  const closed = new Uint8Array(cellCount);
  const open = new MinHeap();
  const goalVector = goalCenter;
  gScore[startCell] = 0;
  open.push(vec3.length(vec3.subtract(startCenter, goalVector)) * 1.000001, startCell);
  let expanded = 0;
  while (open.size > 0) {
    const { item: current } = open.pop();
    if (closed[current]) continue;
    closed[current] = 1;
    expanded++;
    if (current === goalCell) break;
    const currentCenter = centerOf(current);
    const cx = current % nx;
    const cy = ((current - cx) / nx) % ny;
    const cz = Math.floor(current / (nx * ny));
    for (const [dx, dy, dz] of offsets) {
      const ix = cx + dx;
      const iy = cy + dy;
      const iz = cz + dz;
      if (ix < 0 || iy < 0 || iz < 0 || ix >= nx || iy >= ny || iz >= nz) continue;
      const neighbor = indexOf(ix, iy, iz);
      if (closed[neighbor]) continue;
      const neighborCenter = centerOf(neighbor);
      if (isInsideObstacle(obstacleWorld, neighborCenter) || segmentBlocked(currentCenter, neighborCenter)) continue;
      const edgeLength = vec3.length(vec3.subtract(neighborCenter, currentCenter));
      const clearance = Math.max(0, safeDistance - distanceToObstacles[neighbor]!);
      const edgeCost = edgeLength * (1 + penaltyWeight * clearance * clearance);
      const tentative = gScore[current]! + edgeCost;
      if (tentative < gScore[neighbor]!) {
        gScore[neighbor] = tentative;
        parent[neighbor] = current;
        open.push(tentative + vec3.length(vec3.subtract(neighborCenter, goalVector)) * 1.000001, neighbor);
      }
    }
  }
  if (!closed[goalCell]) return null;
  const path: Vec3[] = [];
  let cell = goalCell;
  while (cell !== -1) {
    path.push(centerOf(cell));
    cell = parent[cell]!;
  }
  path.reverse();
  return { path, cost: gScore[goalCell]!, expanded };
}
