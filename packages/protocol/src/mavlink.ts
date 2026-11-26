/**
 * MAVLink v2 协议常量与 x25 校验（手写，零第三方依赖）。
 * 物理含义：MAVLink 帧 = 8 字节头 + 负载 + 2 字节校验；校验为 x25/CRC-16
 *   累积到负载末尾后再混入该消息类型的静态 CRC_EXTRA（见 MAVLink 规范
 *   "CRC_EXTRA computation"）。CRC_EXTRA 必须查规范静态表，不能由字段现算：
 *   现算等于自己和自己对拍，字段顺序/类型写错时校验仍会"自洽通过"。
 * 参考：MAVLink Developer Guide, Serialization / Packet Serialization (v2)、
 *   common.xml 消息定义；CRC_EXTRA 取自 mavlink/mavlink 仓库 message_definitions
 *   生成的静态表（与 pymavlink 2.x 一致）。
 */

/** MAVLink v2 起始符 */
export const MAVLINK_STX_V2 = 0xfd;

/** v2 头长度：STX + len + incompat + compat + seq + sysid + compid + 24 位 msgid */
export const MAVLINK_V2_HEADER_LENGTH = 10;

/** 帧尾校验长度 */
export const MAVLINK_CHECKSUM_LENGTH = 2;

/** 签名帧附加长度（incompatibility_flags bit0） */
export const MAVLINK_SIGNATURE_LENGTH = 13;

/** 本任务支持的消息 ID（MAVLink common 方言） */
export const MAVLINK_MESSAGE_IDS = {
  HEARTBEAT: 0,
  PARAM_REQUEST_READ: 20,
  PARAM_VALUE: 22,
  ATTITUDE: 30,
  LOCAL_POSITION_NED: 32,
  GLOBAL_POSITION_INT: 33,
  RC_CHANNELS_OVERRIDE: 70,
  COMMAND_LONG: 76,
  COMMAND_ACK: 77,
  SET_POSITION_TARGET_LOCAL_NED: 84,
} as const;

/**
 * 静态 CRC_EXTRA 表（MAVLink common.xml 生成物，禁止现算）。
 * 同一数值可对应多条消息（COMMAND_ACK 与 SET_POSITION_TARGET_LOCAL_NED 均为 143）。
 */
export const MAVLINK_CRC_EXTRA: ReadonlyMap<number, number> = new Map([
  [MAVLINK_MESSAGE_IDS.HEARTBEAT, 50],
  [MAVLINK_MESSAGE_IDS.PARAM_REQUEST_READ, 214],
  [MAVLINK_MESSAGE_IDS.PARAM_VALUE, 220],
  [MAVLINK_MESSAGE_IDS.ATTITUDE, 39],
  [MAVLINK_MESSAGE_IDS.LOCAL_POSITION_NED, 185],
  [MAVLINK_MESSAGE_IDS.GLOBAL_POSITION_INT, 104],
  [MAVLINK_MESSAGE_IDS.RC_CHANNELS_OVERRIDE, 124],
  [MAVLINK_MESSAGE_IDS.COMMAND_LONG, 152],
  [MAVLINK_MESSAGE_IDS.COMMAND_ACK, 143],
  [MAVLINK_MESSAGE_IDS.SET_POSITION_TARGET_LOCAL_NED, 143],
]);

/** 各消息基础负载长度（v2 实际长度可因尾部零截断而更短；数组字段按完整扩展长度） */
export const MAVLINK_PAYLOAD_LENGTHS: ReadonlyMap<number, number> = new Map([
  [MAVLINK_MESSAGE_IDS.HEARTBEAT, 9],
  [MAVLINK_MESSAGE_IDS.PARAM_REQUEST_READ, 20],
  [MAVLINK_MESSAGE_IDS.PARAM_VALUE, 25],
  [MAVLINK_MESSAGE_IDS.ATTITUDE, 28],
  [MAVLINK_MESSAGE_IDS.LOCAL_POSITION_NED, 28],
  [MAVLINK_MESSAGE_IDS.GLOBAL_POSITION_INT, 28],
  // 18 = 基础 8 通道 + 目标 ID；38 = 含 chan9–18 扩展
  [MAVLINK_MESSAGE_IDS.RC_CHANNELS_OVERRIDE, 38],
  [MAVLINK_MESSAGE_IDS.COMMAND_LONG, 33],
  [MAVLINK_MESSAGE_IDS.COMMAND_ACK, 10],
  [MAVLINK_MESSAGE_IDS.SET_POSITION_TARGET_LOCAL_NED, 53],
]);

/** 仿真机系统/组件 ID */
export const SIM_SYSTEM_ID = 1;
export const SIM_COMPONENT_ID = 1;

/** 地面站（QGC / pymavlink）默认系统/组件 ID */
export const GCS_SYSTEM_ID = 255;
export const GCS_COMPONENT_ID = 190;

/** MAV_TYPE_QUADROTOR */
export const MAV_TYPE_QUADROTOR = 2;
/** MAV_AUTOPILOT_PX4 */
export const MAV_AUTOPILOT_PX4 = 12;
/** MAV_STATE_ACTIVE / MAV_STATE_CRITICAL */
export const MAV_STATE_ACTIVE = 4;
export const MAV_STATE_CRITICAL = 5;
/** MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | MAV_MODE_FLAG_SAFETY_ARMED */
export const MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1;
export const MAV_MODE_FLAG_SAFETY_ARMED = 128;

/** x25 单字节更新（MAVLink 规范 CRC-16/MCRF4XX 变体，初值 0xFFFF） */
export function x25CrcUpdate(crc: number, byte: number): number {
  let tmp = byte ^ (crc & 0xff);
  tmp = (tmp ^ (tmp << 4)) & 0xff;
  return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xffff;
}

/**
 * x25 累积校验：对 bytes 逐字节累积，最后混入 CRC_EXTRA。
 * 调用方负责只传「帧头 len..msgid + 负载」，不含 STX。
 */
export function x25Crc(bytes: Uint8Array, crcExtra: number): number {
  let crc = 0xffff;
  for (let i = 0; i < bytes.length; i++) crc = x25CrcUpdate(crc, bytes[i]!);
  return x25CrcUpdate(crc, crcExtra);
}

/** 帧解析失败（仅结构性失败；CRC 错误由帧结构体报告，供流解析器重同步） */
export class MavlinkDecodeError extends Error {
  constructor(message: string) {
    super(message);
    this.name = 'MavlinkDecodeError';
  }
}