/**
 * 关卡障碍 → sim-core 世界几何（NED AABB）。
 * 物理含义：障碍按类别生成一组轴对齐包围盒；z 轴 NED 向下（地面 0，向上为负），
 * 因此「底面」参数取接近 0 的值、「顶面」取更负的值；生成后统一断言 min.z ≤ max.z
 * （apps/web obstacles.ts 曾因 bottom/top 反转导致点测恒不命中，这里每个盒子都断言）。
 * 默认尺寸：shelf 2.4×1.2×2，tower 1×1×6，pipe 4×0.6×0.6（悬于 z=−1.4），
 * ringGate 固定门洞：净宽 2.4 m、净高 2.2 m、框厚 0.3 m。
 * 参考：apps/web/src/core/obstacles.ts（几何口径一致，门洞尺寸按本任务要求调整）。
 */

import { createWorld, type Aabb, type World } from '@aeroforge/sim-core';
import type { LevelSpec, ObstacleSpec, Vec3Tuple } from './types.js';

/** 默认整体尺寸 [x, y, z]，m */
export const OBSTACLE_DEFAULT_SIZE: Readonly<Record<string, Vec3Tuple>> = {
  shelf: [2.4, 1.2, 2.0],
  tower: [1.0, 1.0, 6.0],
  pipe: [4.0, 0.6, 0.6],
};

/** 门洞几何：净宽 2.4、净高 2.2、框厚 0.3（ringGate 固定，不可覆盖） */
export const GATE_OPENING_WIDTH = 2.4;
export const GATE_OPENING_HEIGHT = 2.2;
const GATE_FRAME = 0.3;
const GATE_DEPTH = 0.3;
export const GATE_CENTER_Z = -GATE_OPENING_HEIGHT / 2;

/** NED 盒子：bottom 为底面 z（更接近 0），top 为顶面 z（更负）；返回 min.z ≤ max.z */
function box(
  label: string,
  centerX: number,
  centerY: number,
  bottom: number,
  top: number,
  halfX: number,
  halfY: number,
): Aabb {
  const aabb: Aabb = {
    min: { x: centerX - halfX, y: centerY - halfY, z: Math.min(bottom, top) },
    max: { x: centerX + halfX, y: centerY + halfY, z: Math.max(bottom, top) },
  };
  if (!(aabb.min.x <= aabb.max.x && aabb.min.y <= aabb.max.y && aabb.min.z <= aabb.max.z)) {
    throw new Error(`障碍 ${label}：AABB 非单调（min 必须 ≤ max）`);
  }
  return aabb;
}

/** 单个障碍规格 → 一组 AABB（ringGate 拆成左右立柱 + 顶梁） */
export function obstacleBoxes(spec: ObstacleSpec, index = 0): readonly Aabb[] {
  const [centerX, centerY] = spec.center;
  const label = `${spec.kind}#${index}@(${centerX},${centerY})`;
  if (spec.kind === 'ringGate') {
    const halfFrame = GATE_FRAME / 2;
    const pillarOffsetY = GATE_OPENING_WIDTH / 2 + halfFrame;
    const top = -(GATE_OPENING_HEIGHT + GATE_FRAME);
    return [
      box(`${label}-left`, centerX, centerY - pillarOffsetY, 0, top, GATE_DEPTH / 2, halfFrame),
      box(`${label}-right`, centerX, centerY + pillarOffsetY, 0, top, GATE_DEPTH / 2, halfFrame),
      box(
        `${label}-beam`,
        centerX,
        centerY,
        -GATE_OPENING_HEIGHT,
        top,
        GATE_DEPTH / 2,
        GATE_OPENING_WIDTH / 2 + GATE_FRAME,
      ),
    ];
  }
  const size = spec.size ?? OBSTACLE_DEFAULT_SIZE[spec.kind]!;
  const [sizeX, sizeY, sizeZ] = size;
  const halfX = sizeX / 2;
  const halfY = sizeY / 2;
  if (spec.kind === 'pipe') {
    const centerZ = -1.4;
    return [box(label, centerX, centerY, centerZ + sizeZ / 2, centerZ - sizeZ / 2, halfX, halfY)];
  }
  return [box(label, centerX, centerY, 0, -sizeZ, halfX, halfY)];
}

/** 关卡全部障碍的 AABB（顺序即 world.obstacles 下标） */
export function levelObstacleAabbs(level: LevelSpec): readonly Aabb[] {
  return level.obstacles.flatMap((spec, index) => obstacleBoxes(spec, index));
}

/** 由关卡装配碰撞世界（地面平面 z = 0） */
export function createLevelWorld(level: LevelSpec): World {
  return createWorld(levelObstacleAabbs(level), 0);
}