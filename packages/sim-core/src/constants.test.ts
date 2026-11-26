import { test } from 'node:test';
import assert from 'node:assert/strict';
import * as c from './constants.js';

test('悬停转速自洽：4·k_T·ω_hover² = mg', () => {
  const omegaHover = Math.sqrt((c.MASS * c.GRAVITY) / (4 * c.THRUST_COEFFICIENT));
  assert.ok(Math.abs(4 * c.THRUST_COEFFICIENT * omegaHover * omegaHover - c.MASS * c.GRAVITY) < 1e-12);
  assert.ok(omegaHover < c.MAX_ROTOR_SPEED);
});

test('几何与系数关系', () => {
  assert.ok(Math.abs(c.MOTOR_OFFSET - c.ARM_LENGTH / Math.SQRT2) < 1e-15);
  assert.ok(Math.abs(c.TORQUE_COEFFICIENT - 0.06 * c.THRUST_COEFFICIENT) < 1e-20);
  assert.ok(Math.abs(c.DISK_AREA - Math.PI * c.ROTOR_RADIUS ** 2) < 1e-15);
});

test('OCV 曲线单调下降且覆盖 DoD [0,1]', () => {
  const curve = c.BATTERY_OCV_CURVE;
  assert.equal(curve[0]?.[0], 0);
  assert.equal(curve[curve.length - 1]?.[0], 1);
  for (let i = 1; i < curve.length; i++) {
    assert.ok(curve[i]![0] > curve[i - 1]![0]);
    assert.ok(curve[i]![1] < curve[i - 1]![1]);
  }
});