/**
 * 仿真快照 → MAVLink 遥测消息（仅在此层做四元数→欧拉角与 NED→WGS84 适配）。
 * 发送内容：
 *   HEARTBEAT 1Hz（type=QUADROTOR, autopilot=PX4, version=3）；
 *   ATTITUDE + LOCAL_POSITION_NED 20Hz；Mode B 额外以 10Hz 发 GLOBAL_POSITION_INT。
 * 炸机后桥接层不再调用本文件的姿态/位置构造器；心跳 custom_mode 置 crash 位。
 */

import type { LocalDatum } from '@aeroforge/adapters';
import { localNedToGeodetic } from '@aeroforge/adapters';
import type { Quaternion, SimState, Vec3 } from '@aeroforge/sim-core';
import type { SimulationSession } from './session.js';
import {
  MAV_AUTOPILOT_PX4,
  MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
  MAV_MODE_FLAG_SAFETY_ARMED,
  MAV_STATE_ACTIVE,
  MAV_STATE_CRITICAL,
  MAV_TYPE_QUADROTOR,
  type AttitudeMessage,
  type CommandAckMessage,
  type GlobalPositionIntMessage,
  type HeartbeatMessage,
  type LocalPositionNedMessage,
} from '@aeroforge/protocol';

const MAV_STATE_STANDBY = 3;
const PX4_MAIN_MODE_POSCTL = 22;
const PX4_MAIN_MODE_AUTO_TAKEOFF = 2;
const PX4_MAIN_MODE_AUTO_LAND = 6;
/** 自定义 crash 标志位（低 16 位；不与 PX4 main/sub mode 编码重叠） */
export const CRASH_CUSTOM_MODE_FLAG = 0x8000;

/** MAV_RESULT_ACCEPTED / TEMPORARILY_REJECTED / DENIED / UNSUPPORTED / FAILED */
export const MAV_RESULT = {
  ACCEPTED: 0,
  TEMPORARILY_REJECTED: 1,
  DENIED: 2,
  UNSUPPORTED: 3,
  FAILED: 4,
} as const;

/** NED 航空序 ZYX 四元数 → (roll, pitch, yaw)，输出弧度 */
export function quaternionToEuler(attitude: Quaternion): { roll: number; pitch: number; yaw: number } {
  const { w, x, y, z } = attitude;
  const sinPitch = 2 * (w * y - z * x);
  const pitch = Math.asin(Math.max(-1, Math.min(1, sinPitch)));
  return {
    roll: Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
    pitch,
    yaw: Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
  };
}

function timeBootMs(state: SimState): number {
  return Math.round(state.time * 1000) >>> 0;
}

function clampInt16(value: number): number {
  return Math.max(-32_768, Math.min(32_767, Math.round(value)));
}

/** 心跳：飞行模式/炸机位在 custom_mode，炸机后仍持续发送 */
export function heartbeatOf(session: SimulationSession): HeartbeatMessage {
  const mainMode =
    session.flightPhase === 'takeoff'
      ? PX4_MAIN_MODE_AUTO_TAKEOFF
      : session.flightPhase === 'landing'
        ? PX4_MAIN_MODE_AUTO_LAND
        : PX4_MAIN_MODE_POSCTL;
  return {
    name: 'HEARTBEAT',
    type: MAV_TYPE_QUADROTOR,
    autopilot: MAV_AUTOPILOT_PX4,
    baseMode: MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (session.isArmed ? MAV_MODE_FLAG_SAFETY_ARMED : 0),
    customMode: ((mainMode << 16) | (session.crashed ? CRASH_CUSTOM_MODE_FLAG : 0)) >>> 0,
    systemStatus: session.crashed ? MAV_STATE_CRITICAL : session.isArmed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY,
    mavlinkVersion: 3,
  };
}

export function attitudeOf(state: SimState): AttitudeMessage {
  const euler = quaternionToEuler(state.attitude);
  return {
    name: 'ATTITUDE',
    timeBootMs: timeBootMs(state),
    roll: euler.roll,
    pitch: euler.pitch,
    yaw: euler.yaw,
    rollSpeed: state.angularVelocity.x,
    pitchSpeed: state.angularVelocity.y,
    yawSpeed: state.angularVelocity.z,
  };
}

export function localPositionOf(state: SimState): LocalPositionNedMessage {
  return {
    name: 'LOCAL_POSITION_NED',
    timeBootMs: timeBootMs(state),
    x: state.position.x,
    y: state.position.y,
    z: state.position.z,
    vx: state.velocity.x,
    vy: state.velocity.y,
    vz: state.velocity.z,
  };
}

/** WGS84 平面近似由 adapters 完成；相对高度以起飞点为 home */
export function globalPositionOf(
  state: SimState,
  datum: LocalDatum,
  home: Vec3,
): GlobalPositionIntMessage {
  const geodetic = localNedToGeodetic(state.position, datum);
  const yaw = quaternionToEuler(state.attitude).yaw;
  const headingDegrees = ((yaw * 180) / Math.PI + 360) % 360;
  return {
    name: 'GLOBAL_POSITION_INT',
    timeBootMs: timeBootMs(state),
    lat: Math.round(geodetic.latitudeDeg * 1e7),
    lon: Math.round(geodetic.longitudeDeg * 1e7),
    alt: Math.round(geodetic.altitudeM * 1000),
    relativeAlt: Math.round((home.z - state.position.z) * 1000),
    vx: clampInt16(state.velocity.x * 100),
    vy: clampInt16(state.velocity.y * 100),
    vz: clampInt16(state.velocity.z * 100),
    hdg: Math.round(headingDegrees * 100),
  };
}

export function commandAckOf(
  command: number,
  result: number,
  targetSystem: number,
  targetComponent: number,
): CommandAckMessage {
  return {
    name: 'COMMAND_ACK',
    command,
    result,
    progress: 0,
    resultParam2: 0,
    targetSystem,
    targetComponent,
  };
}