/**
 * COMMAND_ACK(77) 编解码测试。
 * golden：pymavlink v20 MAVLink_command_ack_message(400, 0, 100, 0, 255, 190)，
 * seq=0 / sysid=1 / compid=1（COMMAND_ACK 含 v2 扩展字段，负载 10 字节）。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { encodeMessage } from './frame.js';
import type { CommandAckMessage } from './messages.js';
import { bytesToHex, parseSingleFrame } from './test-support.js';

const GOLDEN = 'fd0a00000001014d00009001006400000000ffbeb596';

const MESSAGE: CommandAckMessage = {
  name: 'COMMAND_ACK',
  command: 400,
  result: 0,
  progress: 100,
  resultParam2: 0,
  targetSystem: 255,
  targetComponent: 190,
};

test('COMMAND_ACK：字段级往返', () => {
  const parsed = parseSingleFrame(bytesToHex(encodeMessage(MESSAGE, { sequence: 13 })));
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(parsed.message, MESSAGE);
});

test('COMMAND_ACK：pymavlink golden 字节', () => {
  const parsed = parseSingleFrame(GOLDEN);
  assert.equal(parsed.frame.header.messageId, 77);
  assert.equal(parsed.frame.payload.length, 10);
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(parsed.message, MESSAGE);
  assert.equal(bytesToHex(encodeMessage(MESSAGE, { sequence: 0 })), GOLDEN);
});