/**
 * PARAM_REQUEST_READ(20) 编解码测试。
 * golden：pymavlink v20 MAVLink_param_request_read_message(1, 1, b'MPC_XY_P', -1)，
 * seq=0 / 1 / 1。线序要点：param_index(2) 在 char[16] 之前（MAVLink 宽度降序规则）。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { encodeMessage } from './frame.js';
import type { ParamRequestReadMessage } from './messages.js';
import { bytesToHex, parseSingleFrame } from './test-support.js';

const GOLDEN = 'fd0c0000000101140000ffff01014d50435f58595f5055bf';

const MESSAGE: ParamRequestReadMessage = {
  name: 'PARAM_REQUEST_READ',
  targetSystem: 1,
  targetComponent: 1,
  paramId: 'MPC_XY_P',
  paramIndex: -1,
};

test('PARAM_REQUEST_READ：字段级往返', () => {
  const parsed = parseSingleFrame(bytesToHex(encodeMessage(MESSAGE, { sequence: 2 })));
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(parsed.message, MESSAGE);
});

test('PARAM_REQUEST_READ：pymavlink golden 字节', () => {
  const parsed = parseSingleFrame(GOLDEN);
  assert.equal(parsed.frame.header.messageId, 20);
  assert.equal(parsed.frame.payload.length, 12, 'param_id 尾部 NUL 被截断');
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(parsed.message, MESSAGE);
  assert.equal(bytesToHex(encodeMessage(MESSAGE, { sequence: 0 })), GOLDEN);
});