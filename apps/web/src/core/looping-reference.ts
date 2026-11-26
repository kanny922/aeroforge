/**
 * 循环航线参考生成器（编队演示用）：把有限 min-snap 轨迹 wrap 成周期参考。
 * 适用前提：闭合轨迹且两端静止（squareCourse 首尾同航点），wrap 处
 * 位置/速度连续，仅加速度跳变（参考前馈一拍毛刺，姿态环限幅吸收）。
 * 回绕时重置航向历史：避免 wrap 处 Δyaw 被误读为偏航角速率前馈打满限幅。
 */

import { FIXED_TIMESTEP, vec3 } from '@aeroforge/sim-core';
import type { MinSnapTrajectory } from '@aeroforge/planning';
import type { ReferenceState } from '@aeroforge/control';

export function loopingMinSnapReference(trajectory: MinSnapTrajectory): (time: number) => ReferenceState {
  let previousYaw = 0;
  let previousWrapped = 0;
  return (time: number): ReferenceState => {
    const wrapped = time % trajectory.duration;
    if (wrapped < previousWrapped) previousYaw = 0;
    previousWrapped = wrapped;
    const evaluation = trajectory.evaluate(wrapped);
    const speed = vec3.length(evaluation.velocity);
    const yaw = speed > 0.05 ? Math.atan2(evaluation.velocity.y, evaluation.velocity.x) : previousYaw;
    const yawRate = speed > 0.05 ? wrapAngle(yaw - previousYaw) / FIXED_TIMESTEP : 0;
    previousYaw = yaw;
    return {
      position: evaluation.position,
      velocity: evaluation.velocity,
      acceleration: evaluation.acceleration,
      yaw,
      yawRate,
    };
  };
}

function wrapAngle(angle: number): number {
  while (angle > Math.PI) angle -= 2 * Math.PI;
  while (angle < -Math.PI) angle += 2 * Math.PI;
  return angle;
}
