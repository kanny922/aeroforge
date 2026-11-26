/** SET_POSITION_TARGET_LOCAL_NED → ReferenceState 的掩码/坐标系/非法输入测试。 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import type { SetPositionTargetLocalNedMessage } from '@aeroforge/protocol';
import { referenceFromSetpoint } from './reference.js';

const HOME = { x: 0, y: 0, z: -2 };
const CURRENT = { x: 5, y: 6, z: -4 };

function setpoint(overrides: Partial<SetPositionTargetLocalNedMessage> = {}): SetPositionTargetLocalNedMessage {
  return {
    name: 'SET_POSITION_TARGET_LOCAL_NED',
    timeBootMs: 0,
    targetSystem: 1,
    targetComponent: 1,
    coordinateFrame: 1,
    typeMask: 0,
    x: 1,
    y: 2,
    z: -3,
    vx: 0.5,
    vy: -0.25,
    vz: 0.75,
    afx: 0.1,
    afy: 0.2,
    afz: -0.3,
    yaw: 1.5,
    yawRate: -0.5,
    ...overrides,
  };
}

test('typeMask=0：全部字段进入参考', () => {
  const reference = referenceFromSetpoint(setpoint(), CURRENT, HOME);
  assert.deepStrictEqual(reference, {
    position: { x: 1, y: 2, z: -3 },
    velocity: { x: 0.5, y: -0.25, z: 0.75 },
    acceleration: { x: 0.1, y: 0.2, z: -0.3 },
    yaw: 1.5,
    yawRate: -0.5,
  });
});

test('位置专用掩码 3576：忽略速度/加速度/偏航，只使用位置', () => {
  const reference = referenceFromSetpoint(setpoint({ typeMask: 3576 }), CURRENT, HOME);
  assert.deepStrictEqual(reference?.position, { x: 1, y: 2, z: -3 });
  assert.deepStrictEqual(reference?.velocity, { x: 0, y: 0, z: 0 });
  assert.deepStrictEqual(reference?.acceleration, { x: 0, y: 0, z: 0 });
  assert.equal(reference?.yaw, 0);
  assert.equal(reference?.yawRate, 0);
});

test('逐轴忽略：bit0 忽略 x，保留当前 x；LOCAL_OFFSET_NED 加 home', () => {
  const reference = referenceFromSetpoint(setpoint({ typeMask: 1, coordinateFrame: 7 }), CURRENT, HOME);
  assert.deepStrictEqual(reference?.position, { x: CURRENT.x, y: 2 + HOME.y, z: -3 + HOME.z });
});

test('非法目标返回 null', () => {
  assert.equal(referenceFromSetpoint(setpoint({ coordinateFrame: 0 }), CURRENT, HOME), null);
  assert.equal(referenceFromSetpoint(setpoint({ z: 0 }), CURRENT, HOME), null);
  assert.equal(referenceFromSetpoint(setpoint({ x: 60_000 }), CURRENT, HOME), null);
  assert.equal(referenceFromSetpoint(setpoint({ x: Number.NaN }), CURRENT, HOME), null);
  assert.equal(referenceFromSetpoint(setpoint({ vx: Number.POSITIVE_INFINITY }), CURRENT, HOME), null);
});