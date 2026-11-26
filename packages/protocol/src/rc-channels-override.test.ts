/**
 * RC_CHANNELS_OVERRIDE(70) 编解码测试。
 * golden：pymavlink v20 MAVLink_rc_channels_override_message(
 *   1, 1, 1500, 1600, 1400, 1500, 1000, 1000, 1000, 1800)，seq=0 / 1 / 1。
 * 未提供的 chan9–18 扩展字段写 0 后被 v2 尾部零截断，线上负载 18 字节。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { encodeMessage } from './frame.js';
import type { RcChannelsOverrideMessage } from './messages.js';
import { bytesToHex, parseSingleFrame } from './test-support.js';

const GOLDEN = 'fd120000000101460000dc0540067805dc05e803e803e8030807010118e5';

const MESSAGE: RcChannelsOverrideMessage = {
  name: 'RC_CHANNELS_OVERRIDE',
  targetSystem: 1,
  targetComponent: 1,
  chan1Raw: 1500,
  chan2Raw: 1600,
  chan3Raw: 1400,
  chan4Raw: 1500,
  chan5Raw: 1000,
  chan6Raw: 1000,
  chan7Raw: 1000,
  chan8Raw: 1800,
};

test('RC_CHANNELS_OVERRIDE：基础字段往返', () => {
  const parsed = parseSingleFrame(bytesToHex(encodeMessage(MESSAGE, { sequence: 8 })));
  assert.equal(parsed.frame.checksumStatus, 'valid');
  assert.deepStrictEqual(parsed.message, {
    ...MESSAGE,
    chan9Raw: 0,
    chan10Raw: 0,
    chan11Raw: 0,
    chan12Raw: 0,
    chan13Raw: 0,
    chan14Raw: 0,
    chan15Raw: 0,
    chan16Raw: 0,
    chan17Raw: 0,
    chan18Raw: 0,
  });
});

test('RC_CHANNELS_OVERRIDE：pymavlink golden 字节', () => {
  const parsed = parseSingleFrame(GOLDEN);
  assert.equal(parsed.frame.header.messageId, 70);
  assert.equal(parsed.frame.payload.length, 18, '扩展通道全 0 应被截断');
  assert.equal(parsed.frame.checksumStatus, 'valid');
  const message = parsed.message as RcChannelsOverrideMessage;
  assert.equal(message.chan1Raw, 1500);
  assert.equal(message.chan2Raw, 1600);
  assert.equal(message.chan3Raw, 1400);
  assert.equal(message.chan4Raw, 1500);
  assert.equal(message.chan5Raw, 1000);
  assert.equal(message.chan6Raw, 1000);
  assert.equal(message.chan7Raw, 1000);
  assert.equal(message.chan8Raw, 1800);
  assert.equal(message.chan9Raw, 0);
  assert.equal(bytesToHex(encodeMessage(MESSAGE, { sequence: 0 })), GOLDEN);
});