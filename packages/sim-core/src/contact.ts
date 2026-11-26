/**
 * 触地 / 撞障检测（炸机判据）。
 * 物理含义：机体按质点处理（与 world.ts 的 isInsideObstacle 同口径，MVP 不做接触动力学），
 *   每物理步之后检测是否已进入障碍体或穿越地面平面；命中即不可逆炸机事件。
 * 状态量：SimState.position / velocity / time（本模块只读，无随机性、无副作用）。
 * 判定顺序与关键公式（NED，z 向下为正）：
 *   1) 障碍优先：isInsideObstacle(world, p) → cause='obstacle'，接触点取质心 p（已在盒内）
 *   2) 地面其次：p.z > groundHeightAt(world, p.x, p.y) 且 v.z > 0 → cause='ground'，
 *      接触点 (p.x, p.y, 地面高度)。v.z ≤ 0 表示机体正离开地面，不计触地
 *      （贴地噪声/已钳停状态不会因浮点余量被反复判为撞击）。
 *   impactSpeed = |v|（撞击速度，能量类评分指标 ∝ v²）。
 * 参考：world.ts（AABB/地面平面几何，slab 法射线）；钳停语义见 sim.ts Simulation.applyCrash。
 */

import type { Vec3 } from './math/vec3.js';
import { length } from './math/vec3.js';
import { groundHeightAt, isInsideObstacle, type World } from './world.js';
import type { SimState } from './types.js';

/** 一次接触事件：时间、接触点、撞击速度与成因 */
export interface ContactEvent {
  readonly time: number;
  readonly position: Vec3;
  readonly impactSpeed: number;
  readonly cause: 'ground' | 'obstacle';
}

/** 检测当前状态是否已接触障碍或地面；未接触返回 null */
export function detectContact(state: SimState, world: World): ContactEvent | null {
  const impactSpeed = length(state.velocity);
  if (isInsideObstacle(world, state.position)) {
    return { time: state.time, position: state.position, impactSpeed, cause: 'obstacle' };
  }
  const ground = groundHeightAt(world, state.position.x, state.position.y);
  if (state.position.z > ground && state.velocity.z > 0) {
    return {
      time: state.time,
      position: { x: state.position.x, y: state.position.y, z: ground },
      impactSpeed,
      cause: 'ground',
    };
  }
  return null;
}
