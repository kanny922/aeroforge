/**
 * PARAM_VALUE(22) 编解码测试。
 * golden：pymavlink v20 MAVLink_param_value_message(
 *   b'MPC_XY_P', 0.95, 9, 120, 5)，seq=0 / 1 / 1。
 * param_id 为 char[16]：按 16 个 1 字节字段参与宽度稳定排序，故位于两个 uint16 之后。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { encodeMessage } from './frame.js';
import type { ParamValueMessage } from './messages.js';
import { bytesToHex, parseSingleFrame } from './test-support.js';

const GOLDEN = 'fd1900000001011600003333733f780005004d50435f58595f500000000000000000096372';

const MESSAGE: ParamValueMessage = {
  name: 'PARAM_VALUE',
  paramId: 'MPC_XY_P',
  paramValue: Math.fround(0.95),
  paramType: 9,
  paramCount: 120,
  paramIndex: 5,
};

test('PARAM_VALUE：字段级往返', () => {
  const parsed = parseSingleFrame(bytesToHex(encodeMessage(MESSAGE, { sequence: 4 })));
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(parsed.message, MESSAGE);
});

test('PARAM_VALUE：pymavlink golden 字节', () => {
  const parsed = parseSingleFrame(GOLDEN);
  assert.equal(parsed.frame.header.messageId, 22);
  assert.equal(parsed.frame.payload.length, 25);
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(parsed.message, MESSAGE);
  assert.equal(bytesToHex(encodeMessage(MESSAGE, { sequence: 0 })), GOLDEN);
});