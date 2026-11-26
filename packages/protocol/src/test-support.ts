/**
 * 测试共用：十六进制 ↔ 字节、单帧解码。
 * golden 十六进制全部由 pymavlink 2.x（v20 dialect）实际打包生成，
 * 用于防止「编码器与解码器同错自洽」；生成参数见各测试注释。
 */

import { MavlinkStreamParser, type ParsedFrame } from './frame.js';

export function hexToBytes(hex: string): Uint8Array {
  const clean = hex.replace(/\s+/g, '');
  if (clean.length % 2 !== 0) throw new Error('十六进制长度为奇数');
  const bytes = new Uint8Array(clean.length / 2);
  for (let i = 0; i < bytes.length; i++) {
    bytes[i] = Number.parseInt(clean.slice(i * 2, i * 2 + 2), 16);
  }
  return bytes;
}

export function bytesToHex(bytes: Uint8Array): string {
  return Array.from(bytes, (byte) => byte.toString(16).padStart(2, '0')).join('');
}

/** 解析单帧（用于 golden 样例）；多帧/坏帧行为在 frame.test.ts 覆盖 */
export function parseSingleFrame(hex: string): ParsedFrame {
  const parsed = new MavlinkStreamParser().push(hexToBytes(hex));
  if (parsed.length !== 1) throw new Error(`期望 1 帧，实际 ${parsed.length} 帧`);
  return parsed[0]!;
}