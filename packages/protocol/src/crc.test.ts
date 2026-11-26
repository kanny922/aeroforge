/**
 * x25 校验与静态 CRC_EXTRA 表测试。
 * CRC_EXTRA 从 MAVLink common.xml 生成表抄入；这里逐条锁定，防止手改字段后
 * 校验值与官方不兼容。x25 的「123456789」检查值为 0x6F91（CRC-16/MCRF4XX）。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import {
  MAVLINK_CRC_EXTRA,
  MAVLINK_MESSAGE_IDS,
  x25Crc,
  x25CrcUpdate,
} from './mavlink.js';

test('x25：标准检查向量 "123456789" = 0x6F91（不含 CRC_EXTRA）', () => {
  const bytes = new TextEncoder().encode('123456789');
  let crc = 0xffff;
  for (const byte of bytes) crc = x25CrcUpdate(crc, byte);
  assert.equal(crc, 0x6f91);
});

test('x25：整体累积 = 逐字节更新后再混入 CRC_EXTRA', () => {
  const bytes = Uint8Array.from([0xfd, 0x09, 0x00, 0x01, 0x02]);
  let crc = 0xffff;
  for (const byte of bytes) crc = x25CrcUpdate(crc, byte);
  assert.equal(x25Crc(bytes, 77), x25CrcUpdate(crc, 77));
  assert.notEqual(x25Crc(bytes, 77), x25Crc(bytes, 78));
});

test('CRC_EXTRA：十类消息静态值逐条锁定', () => {
  const expected: [number, number][] = [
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
  ];
  assert.equal(MAVLINK_CRC_EXTRA.size, expected.length);
  for (const [messageId, crcExtra] of expected) {
    assert.equal(MAVLINK_CRC_EXTRA.get(messageId), crcExtra, `msgid ${messageId}`);
  }
});