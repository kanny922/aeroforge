/**
 * ATTITUDE(30) 编解码测试。
 * golden：pymavlink v20 MAVLink_attitude_message(
 *   123456, 0.5, -0.25, 1.5, 0.01, 0.02, -0.03)，seq=0 / 1 / 1。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { encodeMessage } from './frame.js';
import type { AttitudeMessage } from './messages.js';
import { bytesToHex, parseSingleFrame } from './test-support.js';

const GOLDEN =
  'fd1c00000001011e000040e201000000003f000080be0000c03f0ad7233c0ad7a33c8fc2f5bc0ba7';

test('ATTITUDE：字段级往返', () => {
  const message: AttitudeMessage = {
    name: 'ATTITUDE',
    timeBootMs: 123456,
    roll: 0.5,
    pitch: -0.25,
    yaw: 1.5,
    rollSpeed: 0.25,
    pitchSpeed: -0.5,
    yawSpeed: 0.75,
  };
  const parsed = parseSingleFrame(bytesToHex(encodeMessage(message, { sequence: 9 })));
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(parsed.message, message);
});

test('ATTITUDE：pymavlink golden 字节', () => {
  const parsed = parseSingleFrame(GOLDEN);
  const message = parsed.message as AttitudeMessage;
  assert.equal(parsed.frame.header.messageId, 30);
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.equal(message.name, 'ATTITUDE');
  assert.equal(message.timeBootMs, 123456);
  assert.equal(message.roll, 0.5);
  assert.equal(message.pitch, -0.25);
  assert.equal(message.yaw, 1.5);
  assert.equal(message.rollSpeed, Math.fround(0.01));
  assert.equal(message.pitchSpeed, Math.fround(0.02));
  assert.equal(message.yawSpeed, Math.fround(-0.03));
  assert.equal(bytesToHex(encodeMessage(message, { sequence: 0 })), GOLDEN);
});