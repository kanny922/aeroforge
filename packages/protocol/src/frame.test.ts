/**
 * 成帧/流解析测试：切块、噪声、坏 CRC 重同步、未知消息按长度跳过、
 * 签名帧越过 13 字节签名、全零负载截断到 1 字节。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { MAVLINK_CRC_EXTRA, x25Crc } from './mavlink.js';
import { encodeMessage, MavlinkStreamParser } from './frame.js';
import type { AttitudeMessage, HeartbeatMessage } from './messages.js';
import { bytesToHex, hexToBytes } from './test-support.js';

const heartbeat: HeartbeatMessage = {
  name: 'HEARTBEAT',
  type: 2,
  autopilot: 12,
  baseMode: 0,
  customMode: 0,
  systemStatus: 3,
  mavlinkVersion: 3,
};

test('序列号按 8 位截断', () => {
  const frame = encodeMessage(heartbeat, { sequence: 300 });
  assert.equal(frame[4], 44);
});

test('分块喂入：一帧被拆成 1 + 2 + 剩余字节', () => {
  const frame = encodeMessage(heartbeat, { sequence: 1 });
  const parser = new MavlinkStreamParser();
  assert.equal(parser.push(frame.subarray(0, 1)).length, 0);
  assert.equal(parser.push(frame.subarray(1, 3)).length, 0);
  const parsed = parser.push(frame.subarray(3));
  assert.equal(parsed.length, 1);
  assert.deepStrictEqual(parsed[0]!.message, heartbeat);
});

test('噪声前缀 + 连续两帧', () => {
  const first = encodeMessage(heartbeat, { sequence: 1 });
  const second = encodeMessage(
    { name: 'ATTITUDE', timeBootMs: 1, roll: 0, pitch: 0, yaw: 0, rollSpeed: 0, pitchSpeed: 0, yawSpeed: 0 },
    { sequence: 2 },
  );
  const stream = new Uint8Array(2 + first.length + second.length);
  stream.set([0x00, 0x7f], 0);
  stream.set(first, 2);
  stream.set(second, 2 + first.length);
  const parser = new MavlinkStreamParser();
  const parsed = parser.push(stream);
  assert.equal(parsed.length, 2);
  assert.equal(parser.discardedBytes, 2);
  assert.equal(parsed[1]!.message?.name, 'ATTITUDE');
});

test('坏 CRC：丢弃坏帧后仍能解析后续好帧', () => {
  const good = encodeMessage(heartbeat, { sequence: 3 });
  const bad = good.slice();
  bad[10] = bad[10]! ^ 0xff;
  const stream = new Uint8Array(bad.length + good.length);
  stream.set(bad, 0);
  stream.set(good, bad.length);
  const parser = new MavlinkStreamParser();
  const parsed = parser.push(stream);
  assert.equal(parser.checksumFailures, 1);
  assert.equal(parsed.length, 1);
  assert.deepStrictEqual(parsed[0]!.message, heartbeat);
});

test('未知消息：按 len 整帧跳过后继续解析', () => {
  // 未知 msgid=1000，负载 3 字节；CRC_EXTRA 未知 → 不校验，按长度接受
  const unknown = hexToBytes('fd030000070101e803000102030000');
  const good = encodeMessage(heartbeat, { sequence: 4 });
  const stream = new Uint8Array(unknown.length + good.length);
  stream.set(unknown, 0);
  stream.set(good, unknown.length);
  const parser = new MavlinkStreamParser();
  const parsed = parser.push(stream);
  assert.equal(parsed.length, 2);
  assert.equal(parser.unknownMessages, 1);
  assert.equal(parsed[0]!.message, null);
  assert.equal(parsed[0]!.frame.checksumStatus, 'unknown');
  assert.deepStrictEqual(parsed[1]!.message, heartbeat);
});

test('签名帧：越过 13 字节签名继续解析', () => {
  const base = encodeMessage(heartbeat, { sequence: 5 });
  const signed = new Uint8Array(base.length + 13);
  signed.set(base, 0);
  signed[2] = 0x01;
  const crc = x25Crc(signed.subarray(1, 19), MAVLINK_CRC_EXTRA.get(0)!);
  signed[19] = crc & 0xff;
  signed[20] = (crc >>> 8) & 0xff;
  const parser = new MavlinkStreamParser();
  const parsed = parser.push(signed);
  assert.equal(parsed.length, 1);
  assert.equal(parsed[0]!.frame.signed, true);
  assert.equal(parsed[0]!.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(parsed[0]!.message, heartbeat);
});

test('全零负载截断到 1 字节且可解码', () => {
  const zeroAttitude: AttitudeMessage = {
    name: 'ATTITUDE',
    timeBootMs: 0,
    roll: 0,
    pitch: 0,
    yaw: 0,
    rollSpeed: 0,
    pitchSpeed: 0,
    yawSpeed: 0,
  };
  const frame = encodeMessage(zeroAttitude, { sequence: 6 });
  assert.equal(frame[1], 1);
  const parsed = new MavlinkStreamParser().push(frame);
  assert.deepStrictEqual(parsed[0]!.message, zeroAttitude);
  assert.equal(bytesToHex(frame.subarray(0, 2)), 'fd01');
});