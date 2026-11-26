/**
 * SET_POSITION_TARGET_LOCAL_NED(84) → 控制器参考。
 * type_mask 各位：bit0-2 忽略 x/y/z，bit3-5 忽略 vx/vy/vz，
 * bit6-8 忽略 afx/afy/afz，bit9 强制位（不参与换算），bit10 忽略 yaw，
 * bit11 忽略 yaw_rate。coordinate_frame=1 为局部 NED；=7 为相对 home 的 NED。
 */

import { vec3, type Vec3 } from '@aeroforge/sim-core';
import type { SetPositionTargetLocalNedMessage } from '@aeroforge/protocol';
import type { ReferenceState } from '@aeroforge/control';

const MAX_REFERENCE_DISTANCE_METERS = 50_000;
const MAV_FRAME_LOCAL_NED = 1;
const MAV_FRAME_LOCAL_OFFSET_NED = 7;
const YAW_IGNORE_MASK = 1 << 10;
const YAW_RATE_IGNORE_MASK = 1 << 11;

function isFiniteVector(value: Vec3): boolean {
  return Number.isFinite(value.x) && Number.isFinite(value.y) && Number.isFinite(value.z);
}

/** 不合法坐标系/数值/地面以下目标返回 null */
export function referenceFromSetpoint(
  message: SetPositionTargetLocalNedMessage,
  current: Vec3,
  home: Vec3,
): ReferenceState | null {
  if (message.coordinateFrame !== MAV_FRAME_LOCAL_NED && message.coordinateFrame !== MAV_FRAME_LOCAL_OFFSET_NED) {
    return null;
  }
  const offset = message.coordinateFrame === MAV_FRAME_LOCAL_OFFSET_NED ? home : vec3.ZERO_VEC3;
  const position = {
    x: (message.typeMask & 1) === 0 ? message.x + offset.x : current.x,
    y: (message.typeMask & 2) === 0 ? message.y + offset.y : current.y,
    z: (message.typeMask & 4) === 0 ? message.z + offset.z : current.z,
  };
  const velocity = {
    x: (message.typeMask & 8) === 0 ? message.vx : 0,
    y: (message.typeMask & 16) === 0 ? message.vy : 0,
    z: (message.typeMask & 32) === 0 ? message.vz : 0,
  };
  const acceleration = {
    x: (message.typeMask & 64) === 0 ? message.afx : 0,
    y: (message.typeMask & 128) === 0 ? message.afy : 0,
    z: (message.typeMask & 256) === 0 ? message.afz : 0,
  };
  if (!isFiniteVector(position) || !isFiniteVector(velocity) || !isFiniteVector(acceleration)) return null;
  if (position.z > -0.05 || Math.hypot(position.x, position.y) > MAX_REFERENCE_DISTANCE_METERS) return null;
  return {
    position,
    velocity,
    acceleration,
    yaw: (message.typeMask & YAW_IGNORE_MASK) === 0 ? message.yaw : 0,
    yawRate: (message.typeMask & YAW_RATE_IGNORE_MASK) === 0 ? message.yawRate : 0,
  };
}