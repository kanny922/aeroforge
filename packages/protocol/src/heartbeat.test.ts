/**
 * HEARTBEAT(0) 编解码测试。
 * golden：pymavlink v20 MAVLink_heartbeat_message(2,12,0,0,3,3)，
 * seq=0 / sysid=1 / compid=1 的实际打包字节。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { encodeMessage } from './frame.js';
import type { HeartbeatMessage } from './messages.js';
import { bytesToHex, parseSingleFrame } from './test-support.js';

const GOLDEN = 'fd09000000010100000000000000020c000303b331';

test('HEARTBEAT：字段级往返', () => {
  const message: HeartbeatMessage = {
    name: 'HEARTBEAT',
    type: 2,
    autopilot: 12,
    baseMode: 129,
    customMode: 0x160000,
    systemStatus: 4,
    mavlinkVersion: 3,
  };
  const parsed = parseSingleFrame(bytesToHex(encodeMessage(message, { sequence: 7 })));
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.equal(parsed.frame.header.sequence, 7);
  assert.deepStrictEqual(parsed.message, message);
});

test('HEARTBEAT：pymavlink golden 字节', () => {
  const parsed = parseSingleFrame(GOLDEN);
  assert.equal(parsed.frame.header.messageId, 0);
  assert.equal(parsed.frame.header.systemId, 1);
  assert.equal(parsed.frame.header.componentId, 1);
  assert.equal(parsed.frame.payload.length, 9);
  assert.equal(parsed.frame.checksumStatus, 'valid');
  const message = parsed.message as HeartbeatMessage;
  assert.deepStrictEqual(message, {
    name: 'HEARTBEAT',
    customMode: 0,
    type: 2,
    autopilot: 12,
    baseMode: 0,
    systemStatus: 3,
    mavlinkVersion: 3,
  });
  assert.equal(bytesToHex(encodeMessage(message, { sequence: 0 })), GOLDEN);
});