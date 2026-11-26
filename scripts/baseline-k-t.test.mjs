import assert from 'node:assert/strict';
import { test } from 'node:test';
import { thrustsFromRotorSpeeds } from '../packages/sim-core/dist/quadrotor.js';

// 固定转速下的推力真值锚点；悬停测试会随 k_T 反算转速，无法单独捕获 k_T 回归。
test('k_T 固定转子速度推力锚点：1000 rad/s → 8.54858 N', () => {
  const thrust = thrustsFromRotorSpeeds([1000, 1000, 1000, 1000])[0];
  assert.ok(Math.abs(thrust - 8.54858) < 1e-12, `单桨推力=${thrust} N`);
});
