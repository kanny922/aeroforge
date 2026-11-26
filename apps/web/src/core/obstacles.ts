/**
 * 视觉世界障碍布局（渲染层与相机 Worker 共享同一几何，保证深度图与画面一致）。
 * AABB 的 z 区间现按 NED 约定单调：min.z ≤ max.z（min.z 在更高处、更负）。
 * 该几何也正是 sim-core 接触判定的查询世界；但物理 Worker 仍只启用地面平面，
 * 因为货架顶面 z=−2 与航线高度重合，接入即必撞（见 physics-worker.ts）。
 * 单位：NED AABB（z 向下，地面 z=0，障碍 z ∈ [−h, 0] 即离地 h 高）。
 */

import type { Aabb } from '@aeroforge/sim-core';

export type ObstacleKind = 'shelf' | 'tower' | 'ringGate' | 'pipe';

export interface VisualObstacle {
  readonly kind: ObstacleKind;
  /** 分解为若干 AABB（圆环门 = 双立柱 + 上梁） */
  readonly parts: readonly Aabb[];
}

/** NED 参数顺序：bottom 为底面 z（接近 0），top 为顶面 z（更负）；min.z 取 top */
function box(centerX: number, centerY: number, bottom: number, top: number, halfX: number, halfY: number): Aabb {
  return { min: { x: centerX - halfX, y: centerY - halfY, z: top }, max: { x: centerX + halfX, y: centerY + halfY, z: bottom } };
}

/** 货架：2.4×1.2 m 占地，2 m 高 */
function shelf(x: number, y: number): VisualObstacle {
  return { kind: 'shelf', parts: [box(x, y, 0, -2, 1.2, 0.6)] };
}

/** 塔架：1×1 m 截面，6 m 高 */
function tower(x: number, y: number): VisualObstacle {
  return { kind: 'tower', parts: [box(x, y, 0, -6, 0.5, 0.5)] };
}

/** 管道：沿东西方向 4 m 长，直径 0.6 m，离地 1.4 m */
function pipe(x: number, y: number): VisualObstacle {
  return { kind: 'pipe', parts: [box(x, y, -1.1, -1.7, 2, 0.3)] };
}

/** 圆环门：双立柱（±1.2 m）+ 上梁，门洞 2.4 m 宽、2.2 m 高（穿越航线 x=9） */
function ringGate(x: number, y: number): VisualObstacle {
  return {
    kind: 'ringGate',
    parts: [box(x, y - 1.2, 0, -2.8, 0.15, 0.15), box(x, y + 1.2, 0, -2.8, 0.15, 0.15), box(x, y, -2.6, -3, 0.15, 1.2)],
  };
}

/** 关卡障碍布局（square 航线周边 + gate 航线穿门） */
export const VISUAL_OBSTACLES: readonly VisualObstacle[] = [
  shelf(6, 0),
  tower(-3, 2.5),
  pipe(2, -3),
  ringGate(9, 0),
  shelf(12, 2),
  tower(4, -4),
  pipe(15, -2),
];

/** 全部障碍的 AABB 平铺（相机传感器 world 用） */
export function obstacleAabbs(): Aabb[] {
  return VISUAL_OBSTACLES.flatMap((obstacle) => obstacle.parts);
}
