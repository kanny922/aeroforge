import assert from 'node:assert/strict';
import { test } from 'node:test';
import { vec3 } from '@aeroforge/sim-core';
import { squareCourseTrajectory } from '@aeroforge/control';
import { loopingMinSnapReference } from './looping-reference.js';

test('循环参考：单周期内与直接求值一致（位置）', () => {
  const trajectory = squareCourseTrajectory();
  const reference = loopingMinSnapReference(trajectory);
  for (const time of [0, 0.5, 2.0, 5.5]) {
    const expected = trajectory.evaluate(time);
    const actual = reference(time);
    assert.ok(Math.abs(actual.position.x - expected.position.x) < 1e-12, `t=${time} x`);
    assert.ok(Math.abs(actual.position.y - expected.position.y) < 1e-12, `t=${time} y`);
    assert.ok(Math.abs(actual.position.z - expected.position.z) < 1e-12, `t=${time} z`);
  }
});

test('循环参考：跨周期回绕位置连续（wrap 处 = 起点）', () => {
  const trajectory = squareCourseTrajectory();
  const reference = loopingMinSnapReference(trajectory);
  const start = reference(0);
  const wrapped = reference(trajectory.duration + 1e-9);
  assert.ok(Math.abs(wrapped.position.x - start.position.x) < 1e-9);
  assert.ok(Math.abs(wrapped.position.y - start.position.y) < 1e-9);
  assert.ok(Math.abs(wrapped.position.z - start.position.z) < 1e-9);
});

test('循环参考：wrap 处航向历史重置，不产生大 yawRate 毛刺', () => {
  const trajectory = squareCourseTrajectory();
  const reference = loopingMinSnapReference(trajectory);
  // 先走到轨迹末端（末段沿 −y 飞行，yaw ≈ −90°）
  reference(trajectory.duration - 0.01);
  const first = reference(trajectory.duration + 1e-9);
  // 起点静止（速度 0）：yaw 保持重置值 0，yawRate 应为 0
  assert.ok(Math.abs(first.yawRate) < 1e-9, `yawRate=${first.yawRate}`);
  // 第二拍开始加速，yawRate 回到正常量级（远小于打满限幅 6 rad/s 对应的毛刺）
  const second = reference(trajectory.duration + 0.05);
  assert.ok(Math.abs(second.yawRate) < 6, `yawRate=${second.yawRate}`);
});

test('循环参考：period 平移不变性（t 与 t+duration 同值）', () => {
  const trajectory = squareCourseTrajectory();
  const reference = loopingMinSnapReference(trajectory);
  for (const time of [0.1, 1.3, 3.7]) {
    const a = reference(time);
    const b = reference(time + 3 * trajectory.duration);
    assert.ok(vec3.length(vec3.subtract(a.position, b.position)) < 1e-9);
    assert.ok(Math.abs(a.yaw - b.yaw) < 1e-9);
  }
});
