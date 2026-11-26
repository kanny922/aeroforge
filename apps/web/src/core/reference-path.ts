import type { Vec3 } from '@aeroforge/sim-core';

export interface TrajectorySampler {
  readonly duration: number;
  evaluate(time: number): { readonly position: Vec3 };
}

/** 等时采样闭合规划轨迹，供 HUD 小地图显示完整航线 */
export function sampleReferencePath(trajectory: TrajectorySampler, count = 120): Vec3[] {
  const path: Vec3[] = [];
  for (let index = 0; index < count; index++) {
    path.push(trajectory.evaluate((index / count) * trajectory.duration).position);
  }
  path.push(trajectory.evaluate(trajectory.duration).position);
  return path;
}
