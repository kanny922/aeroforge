/**
 * 消息负载编码：线序严格按 MAVLink 规则「先按字段类型宽度降序，再按 XML 声明序」。
 * 所有消息均写满基础长度；v2 的尾部零截断由 frame.ts 统一处理（不能在此截断，
 * 否则 CRC_EXTRA 对应的字段偏移会与规范不一致）。
 * 参考：common.xml 各消息字段表；pymavlink v20 编码结果（golden 样例见测试）。
 */

import { MAVLINK_PAYLOAD_LENGTHS, MAVLINK_MESSAGE_IDS } from './mavlink.js';
import { PayloadWriter } from './payload.js';
import { messageIdOf, type MavlinkMessage } from './messages.js';

/** 按消息类型编码为完整基础长度负载 */
export function encodePayload(message: MavlinkMessage): Uint8Array {
  const messageId = messageIdOf(message);
  const writer = new PayloadWriter(MAVLINK_PAYLOAD_LENGTHS.get(messageId) ?? 0);
  switch (message.name) {
    case 'HEARTBEAT':
      // 线序：custom_mode(4) → type/autopilot/base_mode/system_status/mavlink_version
      writer.u32(message.customMode);
      writer.u8(message.type);
      writer.u8(message.autopilot);
      writer.u8(message.baseMode);
      writer.u8(message.systemStatus);
      writer.u8(message.mavlinkVersion);
      break;
    case 'ATTITUDE':
      // 线序：time_boot_ms(4) → roll/pitch/yaw/rollspeed/pitchspeed/yawspeed
      writer.u32(message.timeBootMs);
      writer.f32(message.roll);
      writer.f32(message.pitch);
      writer.f32(message.yaw);
      writer.f32(message.rollSpeed);
      writer.f32(message.pitchSpeed);
      writer.f32(message.yawSpeed);
      break;
    case 'LOCAL_POSITION_NED':
      writer.u32(message.timeBootMs);
      writer.f32(message.x);
      writer.f32(message.y);
      writer.f32(message.z);
      writer.f32(message.vx);
      writer.f32(message.vy);
      writer.f32(message.vz);
      break;
    case 'GLOBAL_POSITION_INT':
      // 线序：time(4) → lat/lon/alt/relative_alt(4×4) → vx/vy/vz(2×3) → hdg(2)
      writer.u32(message.timeBootMs);
      writer.i32(message.lat);
      writer.i32(message.lon);
      writer.i32(message.alt);
      writer.i32(message.relativeAlt);
      writer.i16(message.vx);
      writer.i16(message.vy);
      writer.i16(message.vz);
      writer.u16(message.hdg);
      break;
    case 'SET_POSITION_TARGET_LOCAL_NED':
      // 线序：time(4) → x..yaw_rate(11×4) → type_mask(2) → target/frame(1×3)
      writer.u32(message.timeBootMs);
      writer.f32(message.x);
      writer.f32(message.y);
      writer.f32(message.z);
      writer.f32(message.vx);
      writer.f32(message.vy);
      writer.f32(message.vz);
      writer.f32(message.afx);
      writer.f32(message.afy);
      writer.f32(message.afz);
      writer.f32(message.yaw);
      writer.f32(message.yawRate);
      writer.u16(message.typeMask);
      writer.u8(message.targetSystem);
      writer.u8(message.targetComponent);
      writer.u8(message.coordinateFrame);
      break;
    case 'COMMAND_LONG':
      // 线序：param1..param7(7×4) → command(2) → target_system/target_component/confirmation
      writer.f32(message.param1);
      writer.f32(message.param2);
      writer.f32(message.param3);
      writer.f32(message.param4);
      writer.f32(message.param5);
      writer.f32(message.param6);
      writer.f32(message.param7);
      writer.u16(message.command);
      writer.u8(message.targetSystem);
      writer.u8(message.targetComponent);
      writer.u8(message.confirmation);
      break;
    case 'COMMAND_ACK':
      // 线序：command(2) → result(1) → progress(1) → result_param2(4) → target(1+1)
      writer.u16(message.command);
      writer.u8(message.result);
      writer.u8(message.progress);
      writer.i32(message.resultParam2);
      writer.u8(message.targetSystem);
      writer.u8(message.targetComponent);
      break;
    case 'PARAM_REQUEST_READ':
      // 线序：param_index(2) → target_system/target_component → param_id[16]
      // （char[N] 按 N 个 1 字节字段参与稳定排序，故排在两个 uint8 之后）
      writer.i16(message.paramIndex);
      writer.u8(message.targetSystem);
      writer.u8(message.targetComponent);
      writer.ascii(message.paramId, 16);
      break;
    case 'PARAM_VALUE':
      // 线序：param_value(4) → param_count(2) → param_index(2) → param_id[16] → param_type(1)
      writer.f32(message.paramValue);
      writer.u16(message.paramCount);
      writer.u16(message.paramIndex);
      writer.ascii(message.paramId, 16);
      writer.u8(message.paramType);
      break;
    case 'RC_CHANNELS_OVERRIDE':
      // 线序：chan1..chan8(2×8) → target_system/target_component → chan9..chan18(扩展)
      for (const channel of [
        message.chan1Raw, message.chan2Raw, message.chan3Raw, message.chan4Raw,
        message.chan5Raw, message.chan6Raw, message.chan7Raw, message.chan8Raw,
      ]) writer.u16(channel);
      writer.u8(message.targetSystem);
      writer.u8(message.targetComponent);
      for (const channel of [
        message.chan9Raw ?? 0, message.chan10Raw ?? 0, message.chan11Raw ?? 0,
        message.chan12Raw ?? 0, message.chan13Raw ?? 0, message.chan14Raw ?? 0,
        message.chan15Raw ?? 0, message.chan16Raw ?? 0, message.chan17Raw ?? 0,
        message.chan18Raw ?? 0,
      ]) writer.u16(channel);
      break;
  }
  return writer.bytes;
}

/** MAVLink v2 负载尾部零截断（至少保留 1 字节） */
export function truncatePayload(payload: Uint8Array): Uint8Array {
  let length = payload.length;
  while (length > 1 && payload[length - 1] === 0) length -= 1;
  return payload.subarray(0, length);
}

/** 便捷：消息 → 帧负载长度（截断后），供测试断言 */
export function payloadLengthOf(message: MavlinkMessage): number {
  return truncatePayload(encodePayload(message)).length;
}

/** 类型守卫用：消息 ID → 是否本库支持 */
export function isSupportedMessageId(messageId: number): boolean {
  return (
    messageId === MAVLINK_MESSAGE_IDS.HEARTBEAT ||
    messageId === MAVLINK_MESSAGE_IDS.PARAM_REQUEST_READ ||
    messageId === MAVLINK_MESSAGE_IDS.PARAM_VALUE ||
    messageId === MAVLINK_MESSAGE_IDS.ATTITUDE ||
    messageId === MAVLINK_MESSAGE_IDS.LOCAL_POSITION_NED ||
    messageId === MAVLINK_MESSAGE_IDS.GLOBAL_POSITION_INT ||
    messageId === MAVLINK_MESSAGE_IDS.RC_CHANNELS_OVERRIDE ||
    messageId === MAVLINK_MESSAGE_IDS.COMMAND_LONG ||
    messageId === MAVLINK_MESSAGE_IDS.COMMAND_ACK ||
    messageId === MAVLINK_MESSAGE_IDS.SET_POSITION_TARGET_LOCAL_NED
  );
}