/**
 * GLOBAL_POSITION_INT(33) 编解码测试。
 * golden：pymavlink v20 MAVLink_global_position_int_message(
 *   123456, 472053000, 85394200, 488000, 3000, 100, -50, -25, 9000)，seq=0 / 1 / 1。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { encodeMessage } from './frame.js';
import type { GlobalPositionIntMessage } from './messages.js';
import { bytesToHex, parseSingleFrame } from './test-support.js';

const GOLDEN =
  'fd1c000000010121000040e2010008f5221c1803170540720700b80b00006400ceffe7ff28233c27';

test('GLOBAL_POSITION_INT：字段级往返', () => {
  const message: GlobalPositionIntMessage = {
    name: 'GLOBAL_POSITION_INT',
    timeBootMs: 2000,
    lat: 472053000,
    lon: 85394200,
    alt: 488000,
    relativeAlt: 3000,
    vx: 100,
    vy: -50,
    vz: -25,
    hdg: 9000,
  };
  const parsed = parseSingleFrame(bytesToHex(encodeMessage(message, { sequence: 11 })));
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(parsed.message, message);
});

test('GLOBAL_POSITION_INT：pymavlink golden 字节', () => {
  const parsed = parseSingleFrame(GOLDEN);
  const message = parsed.message as GlobalPositionIntMessage;
  assert.equal(parsed.frame.header.messageId, 33);
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(message, {
    name: 'GLOBAL_POSITION_INT',
    timeBootMs: 123456,
    lat: 472053000,
    lon: 85394200,
    alt: 488000,
    relativeAlt: 3000,
    vx: 100,
    vy: -50,
    vz: -25,
    hdg: 9000,
  });
  assert.equal(bytesToHex(encodeMessage(message, { sequence: 0 })), GOLDEN);
});