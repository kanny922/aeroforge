/**
 * MAVLink v2 成帧与流解析。
 * 帧格式（小端）：
 *   STX(0xFD) | len | incompat | compat | seq | sysid | compid | msgid(3B) |
 *   payload(lenB) | checksum(2B) | [signature(13B) 当 incompat bit0=1]
 * v2 特性：
 *   1) 负载按实际长度发送（尾部零截断，至少 1 字节），解码时缺失字节补 0；
 *   2) CRC = x25(len..msgid + payload) 再混入静态 CRC_EXTRA；
 *   3) 未知消息 ID 无 CRC_EXTRA 可验，按 len 整帧前进并交给调用方（message=null）；
 *   4) 已知消息 CRC 错则丢 1 字节重同步，绝不抛出到事件循环。
 * 签名帧（bit0）只做长度跳过：本实现不校验签名，但能正确越过 13 字节签名
 * 继续解析后续帧。参考：MAVLink v2 序列化规范。
 */

import {
  MAVLINK_CHECKSUM_LENGTH,
  MAVLINK_CRC_EXTRA,
  MAVLINK_MESSAGE_IDS,
  MAVLINK_SIGNATURE_LENGTH,
  MAVLINK_STX_V2,
  MAVLINK_V2_HEADER_LENGTH,
  MavlinkDecodeError,
  SIM_COMPONENT_ID,
  SIM_SYSTEM_ID,
  x25Crc,
} from './mavlink.js';
import { decodePayload } from './decode.js';
import { encodePayload, truncatePayload } from './encode.js';
import { messageIdOf, type MavlinkMessage } from './messages.js';

export interface MavlinkHeader {
  readonly sequence: number;
  readonly systemId: number;
  readonly componentId: number;
  readonly messageId: number;
  readonly incompatibilityFlags: number;
  readonly compatibilityFlags: number;
}

export type ChecksumStatus = 'valid' | 'invalid' | 'unknown';

export interface MavlinkFrame {
  readonly header: MavlinkHeader;
  /** 线上实际负载（可能已被尾部零截断） */
  readonly payload: Uint8Array;
  readonly checksum: number;
  /** 无法校验（未知消息）时为 null */
  readonly computedChecksum: number | null;
  readonly checksumStatus: ChecksumStatus;
  readonly signed: boolean;
}

export interface EncodeFrameOptions {
  readonly sequence: number;
  readonly systemId?: number;
  readonly componentId?: number;
  readonly compatibilityFlags?: number;
}

/** 编码完整帧（不含签名；incompat 恒 0） */
export function encodeMessage(message: MavlinkMessage, options: EncodeFrameOptions): Uint8Array {
  const messageId = messageIdOf(message);
  const payload = truncatePayload(encodePayload(message));
  const frame = new Uint8Array(MAVLINK_V2_HEADER_LENGTH + payload.length + MAVLINK_CHECKSUM_LENGTH);
  frame[0] = MAVLINK_STX_V2;
  frame[1] = payload.length;
  frame[2] = 0;
  frame[3] = (options.compatibilityFlags ?? 0) & 0xff;
  frame[4] = options.sequence & 0xff;
  frame[5] = (options.systemId ?? SIM_SYSTEM_ID) & 0xff;
  frame[6] = (options.componentId ?? SIM_COMPONENT_ID) & 0xff;
  frame[7] = messageId & 0xff;
  frame[8] = (messageId >>> 8) & 0xff;
  frame[9] = (messageId >>> 16) & 0xff;
  frame.set(payload, MAVLINK_V2_HEADER_LENGTH);
  const crcExtra = MAVLINK_CRC_EXTRA.get(messageId);
  if (crcExtra === undefined) throw new MavlinkDecodeError(`未知消息 ID ${messageId}，无法编码`);
  const crc = x25Crc(frame.subarray(1, MAVLINK_V2_HEADER_LENGTH + payload.length), crcExtra);
  frame[MAVLINK_V2_HEADER_LENGTH + payload.length] = crc & 0xff;
  frame[MAVLINK_V2_HEADER_LENGTH + payload.length + 1] = (crc >>> 8) & 0xff;
  return frame;
}

/** 一帧的线长（含签名） */
export function frameLengthOf(payloadLength: number, signed: boolean): number {
  return (
    MAVLINK_V2_HEADER_LENGTH +
    payloadLength +
    MAVLINK_CHECKSUM_LENGTH +
    (signed ? MAVLINK_SIGNATURE_LENGTH : 0)
  );
}

/**
 * 解码一帧（必须恰好完整）。结构性错误抛 MavlinkDecodeError；
 * CRC 结果写入 checksumStatus，交上层决定丢弃或重同步。
 */
export function decodeFrame(bytes: Uint8Array): MavlinkFrame {
  if (bytes.length < MAVLINK_V2_HEADER_LENGTH + MAVLINK_CHECKSUM_LENGTH) {
    throw new MavlinkDecodeError(`帧过短：${bytes.length} 字节`);
  }
  if (bytes[0] !== MAVLINK_STX_V2) throw new MavlinkDecodeError('STX 不是 0xFD');
  const payloadLength = bytes[1]!;
  const incompatibilityFlags = bytes[2]!;
  const compatibilityFlags = bytes[3]!;
  const signed = (incompatibilityFlags & 0x01) !== 0;
  const expected = frameLengthOf(payloadLength, signed);
  if (bytes.length !== expected) {
    throw new MavlinkDecodeError(`帧长不符：期望 ${expected}，实际 ${bytes.length}`);
  }
  const messageId = bytes[7]! | (bytes[8]! << 8) | (bytes[9]! << 16);
  const payload = bytes.slice(MAVLINK_V2_HEADER_LENGTH, MAVLINK_V2_HEADER_LENGTH + payloadLength);
  const checksumOffset = MAVLINK_V2_HEADER_LENGTH + payloadLength;
  const checksum = bytes[checksumOffset]! | (bytes[checksumOffset + 1]! << 8);
  const crcExtra = MAVLINK_CRC_EXTRA.get(messageId);
  let computedChecksum: number | null = null;
  let checksumStatus: ChecksumStatus = 'unknown';
  if (crcExtra !== undefined) {
    computedChecksum = x25Crc(
      bytes.subarray(1, MAVLINK_V2_HEADER_LENGTH + payloadLength),
      crcExtra,
    );
    checksumStatus = computedChecksum === checksum ? 'valid' : 'invalid';
  }
  return {
    header: {
      sequence: bytes[4]!,
      systemId: bytes[5]!,
      componentId: bytes[6]!,
      messageId,
      incompatibilityFlags,
      compatibilityFlags,
    },
    payload,
    checksum,
    computedChecksum,
    checksumStatus,
    signed,
  };
}

export interface ParsedFrame {
  readonly frame: MavlinkFrame;
  /** 未知消息（MAVLink 方言扩展）为 null */
  readonly message: MavlinkMessage | null;
}

/**
 * 流式解析器：可任意切块喂入（UDP 单包整帧也能用），自动跳过前导噪声、
 * 未知消息、坏 CRC 帧；所有失败只影响重同步，不抛异常。
 */
export class MavlinkStreamParser {
  private buffer = new Uint8Array(0);
  /** 丢弃的非帧字节数（噪声 + 重同步） */
  discardedBytes = 0;
  /** 已知消息 CRC 失败次数 */
  checksumFailures = 0;
  /** 未知消息帧数（合法跳过） */
  unknownMessages = 0;

  push(chunk: Uint8Array): ParsedFrame[] {
    if (chunk.length > 0) {
      const merged = new Uint8Array(this.buffer.length + chunk.length);
      merged.set(this.buffer, 0);
      merged.set(chunk, this.buffer.length);
      this.buffer = merged;
    }
    const parsed: ParsedFrame[] = [];
    for (;;) {
      const start = this.buffer.indexOf(MAVLINK_STX_V2);
      if (start < 0) {
        this.discardedBytes += this.buffer.length;
        this.buffer = new Uint8Array(0);
        break;
      }
      if (start > 0) {
        this.discardedBytes += start;
        this.buffer = this.buffer.subarray(start);
      }
      if (this.buffer.length < MAVLINK_V2_HEADER_LENGTH + MAVLINK_CHECKSUM_LENGTH) break;
      const payloadLength = this.buffer[1]!;
      const signed = (this.buffer[2]! & 0x01) !== 0;
      const total = frameLengthOf(payloadLength, signed);
      if (this.buffer.length < total) break;
      let frame: MavlinkFrame;
      try {
        frame = decodeFrame(this.buffer.subarray(0, total));
      } catch {
        this.discardedBytes += 1;
        this.buffer = this.buffer.subarray(1);
        continue;
      }
      if (frame.checksumStatus === 'invalid') {
        this.checksumFailures += 1;
        this.discardedBytes += 1;
        this.buffer = this.buffer.subarray(1);
        continue;
      }
      const message = decodePayload(frame.header.messageId, frame.payload);
      if (message === null) this.unknownMessages += 1;
      parsed.push({ frame, message });
      this.buffer = this.buffer.subarray(total);
    }
    return parsed;
  }

  reset(): void {
    this.buffer = new Uint8Array(0);
  }
}