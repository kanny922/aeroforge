/**
 * LOCAL_POSITION_NED(32) 编解码测试。
 * golden：pymavlink v20 MAVLink_local_position_ned_message(
 *   123456, 1.5, -2.25, -3.0, 0.5, -0.75, 0.125)，seq=0 / 1 / 1。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { encodeMessage } from './frame.js';
import type { LocalPositionNedMessage } from './messages.js';
import { bytesToHex, parseSingleFrame } from './test-support.js';

const GOLDEN =
  'fd1c000000010120000040e201000000c03f000010c0000040c00000003f000040bf0000003e0950';

test('LOCAL_POSITION_NED：字段级往返', () => {
  const message: LocalPositionNedMessage = {
    name: 'LOCAL_POSITION_NED',
    timeBootMs: 1000,
    x: 1.5,
    y: -2.25,
    z: -3,
    vx: 0.5,
    vy: -0.75,
    vz: 0.125,
  };
  const parsed = parseSingleFrame(bytesToHex(encodeMessage(message, { sequence: 3 })));
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(parsed.message, message);
});

test('LOCAL_POSITION_NED：pymavlink golden 字节', () => {
  const parsed = parseSingleFrame(GOLDEN);
  const message = parsed.message as LocalPositionNedMessage;
  assert.equal(parsed.frame.header.messageId, 32);
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(message, {
    name: 'LOCAL_POSITION_NED',
    timeBootMs: 123456,
    x: 1.5,
    y: -2.25,
    z: -3,
    vx: 0.5,
    vy: -0.75,
    vz: 0.125,
  });
  assert.equal(bytesToHex(encodeMessage(message, { sequence: 0 })), GOLDEN);
});