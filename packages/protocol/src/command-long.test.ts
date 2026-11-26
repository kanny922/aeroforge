/**
 * COMMAND_LONG(76) 编解码测试。
 * golden：pymavlink v20 MAVLink_command_long_message(
 *   1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)，seq=0 / 1 / 1。
 * 注意 v2 尾部零截断：confirmation=0 被裁掉，线上负载 32 字节（基础长度 33）。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { encodeMessage } from './frame.js';
import type { CommandLongMessage } from './messages.js';
import { bytesToHex, parseSingleFrame } from './test-support.js';

const GOLDEN =
  'fd2000000001014c00000000803f000000000000000000000000000000000000000000000000900101013bf3';

const MESSAGE: CommandLongMessage = {
  name: 'COMMAND_LONG',
  targetSystem: 1,
  targetComponent: 1,
  command: 400,
  confirmation: 0,
  param1: 1,
  param2: 0,
  param3: 0,
  param4: 0,
  param5: 0,
  param6: 0,
  param7: 0,
};

test('COMMAND_LONG：字段级往返', () => {
  const parsed = parseSingleFrame(bytesToHex(encodeMessage(MESSAGE, { sequence: 5 })));
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(parsed.message, MESSAGE);
});

test('COMMAND_LONG：pymavlink golden 字节（含尾部零截断）', () => {
  const parsed = parseSingleFrame(GOLDEN);
  assert.equal(parsed.frame.header.messageId, 76);
  assert.equal(parsed.frame.payload.length, 32, 'confirmation 尾零应被截断');
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(parsed.message, MESSAGE);
  assert.equal(bytesToHex(encodeMessage(MESSAGE, { sequence: 0 })), GOLDEN);
});