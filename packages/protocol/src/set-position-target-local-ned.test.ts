/**
 * SET_POSITION_TARGET_LOCAL_NED(84) 编解码测试。
 * golden：pymavlink v20 MAVLink_set_position_target_local_ned_message(
 *   123456, 1, 1, 1, 3576, 1.5, -2.25, -3.0, 0.5, -0.75, 0.125, 0, 0, 0, 1.5, 0)，
 * seq=0 / 1 / 1。type_mask=3576 即 bit3-5|bit6-8|bit10 置位（只使用位置）。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { encodeMessage } from './frame.js';
import type { SetPositionTargetLocalNedMessage } from './messages.js';
import { bytesToHex, parseSingleFrame } from './test-support.js';

const GOLDEN =
  'fd35000000010154000040e201000000c03f000010c0000040c00000003f000040bf0000003e' +
  '0000000000000000000000000000c03f00000000f80d010101920e';

const MESSAGE: SetPositionTargetLocalNedMessage = {
  name: 'SET_POSITION_TARGET_LOCAL_NED',
  timeBootMs: 123456,
  targetSystem: 1,
  targetComponent: 1,
  coordinateFrame: 1,
  typeMask: 3576,
  x: 1.5,
  y: -2.25,
  z: -3,
  vx: 0.5,
  vy: -0.75,
  vz: 0.125,
  afx: 0,
  afy: 0,
  afz: 0,
  yaw: 1.5,
  yawRate: 0,
};

test('SET_POSITION_TARGET_LOCAL_NED：字段级往返', () => {
  const parsed = parseSingleFrame(bytesToHex(encodeMessage(MESSAGE, { sequence: 21 })));
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(parsed.message, MESSAGE);
});

test('SET_POSITION_TARGET_LOCAL_NED：pymavlink golden 字节', () => {
  const parsed = parseSingleFrame(GOLDEN);
  assert.equal(parsed.frame.header.messageId, 84);
  assert.equal(parsed.frame.payload.length, 53);
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(parsed.message, MESSAGE);
  assert.equal(bytesToHex(encodeMessage(MESSAGE, { sequence: 0 })), GOLDEN);
});