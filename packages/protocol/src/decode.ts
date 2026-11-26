/**
 * 消息负载解码：偏移与 encode.ts 严格互逆；短负载按 v2 语义补零，
 * 因此被截断的尾部字段读出 0（例：COMMAND_LONG 的 confirmation 缺省为 0）。
 * 未知消息 ID 返回 null，由流解析器按长度整帧丢弃（不崩溃、不误判 CRC）。
 */

import { MAVLINK_PAYLOAD_LENGTHS } from './mavlink.js';
import { PayloadReader } from './payload.js';
import type { MavlinkMessage } from './messages.js';

/** 解码单个已知消息；未知 ID 返回 null */
export function decodePayload(messageId: number, payload: Uint8Array): MavlinkMessage | null {
  const expectedLength = MAVLINK_PAYLOAD_LENGTHS.get(messageId);
  if (expectedLength === undefined) return null;
  const reader = new PayloadReader(payload, expectedLength);
  switch (messageId) {
    case 0:
      return {
        name: 'HEARTBEAT',
        customMode: reader.u32(),
        type: reader.u8(),
        autopilot: reader.u8(),
        baseMode: reader.u8(),
        systemStatus: reader.u8(),
        mavlinkVersion: reader.u8(),
      };
    case 30:
      return {
        name: 'ATTITUDE',
        timeBootMs: reader.u32(),
        roll: reader.f32(),
        pitch: reader.f32(),
        yaw: reader.f32(),
        rollSpeed: reader.f32(),
        pitchSpeed: reader.f32(),
        yawSpeed: reader.f32(),
      };
    case 32:
      return {
        name: 'LOCAL_POSITION_NED',
        timeBootMs: reader.u32(),
        x: reader.f32(),
        y: reader.f32(),
        z: reader.f32(),
        vx: reader.f32(),
        vy: reader.f32(),
        vz: reader.f32(),
      };
    case 33:
      return {
        name: 'GLOBAL_POSITION_INT',
        timeBootMs: reader.u32(),
        lat: reader.i32(),
        lon: reader.i32(),
        alt: reader.i32(),
        relativeAlt: reader.i32(),
        vx: reader.i16(),
        vy: reader.i16(),
        vz: reader.i16(),
        hdg: reader.u16(),
      };
    case 84:
      return {
        name: 'SET_POSITION_TARGET_LOCAL_NED',
        timeBootMs: reader.u32(),
        x: reader.f32(),
        y: reader.f32(),
        z: reader.f32(),
        vx: reader.f32(),
        vy: reader.f32(),
        vz: reader.f32(),
        afx: reader.f32(),
        afy: reader.f32(),
        afz: reader.f32(),
        yaw: reader.f32(),
        yawRate: reader.f32(),
        typeMask: reader.u16(),
        targetSystem: reader.u8(),
        targetComponent: reader.u8(),
        coordinateFrame: reader.u8(),
      };
    case 76:
      return {
        name: 'COMMAND_LONG',
        param1: reader.f32(),
        param2: reader.f32(),
        param3: reader.f32(),
        param4: reader.f32(),
        param5: reader.f32(),
        param6: reader.f32(),
        param7: reader.f32(),
        command: reader.u16(),
        targetSystem: reader.u8(),
        targetComponent: reader.u8(),
        confirmation: reader.u8(),
      };
    case 77:
      return {
        name: 'COMMAND_ACK',
        command: reader.u16(),
        result: reader.u8(),
        progress: reader.u8(),
        resultParam2: reader.i32(),
        targetSystem: reader.u8(),
        targetComponent: reader.u8(),
      };
    case 20:
      return {
        name: 'PARAM_REQUEST_READ',
        paramIndex: reader.i16(),
        targetSystem: reader.u8(),
        targetComponent: reader.u8(),
        paramId: reader.ascii(16),
      };
    case 22:
      return {
        name: 'PARAM_VALUE',
        paramValue: reader.f32(),
        paramCount: reader.u16(),
        paramIndex: reader.u16(),
        paramId: reader.ascii(16),
        paramType: reader.u8(),
      };
    case 70: {
      const chan1Raw = reader.u16();
      const chan2Raw = reader.u16();
      const chan3Raw = reader.u16();
      const chan4Raw = reader.u16();
      const chan5Raw = reader.u16();
      const chan6Raw = reader.u16();
      const chan7Raw = reader.u16();
      const chan8Raw = reader.u16();
      const targetSystem = reader.u8();
      const targetComponent = reader.u8();
      return {
        name: 'RC_CHANNELS_OVERRIDE',
        targetSystem,
        targetComponent,
        chan1Raw,
        chan2Raw,
        chan3Raw,
        chan4Raw,
        chan5Raw,
        chan6Raw,
        chan7Raw,
        chan8Raw,
        chan9Raw: reader.u16(),
        chan10Raw: reader.u16(),
        chan11Raw: reader.u16(),
        chan12Raw: reader.u16(),
        chan13Raw: reader.u16(),
        chan14Raw: reader.u16(),
        chan15Raw: reader.u16(),
        chan16Raw: reader.u16(),
        chan17Raw: reader.u16(),
        chan18Raw: reader.u16(),
      };
    }
    default:
      return null;
  }
}