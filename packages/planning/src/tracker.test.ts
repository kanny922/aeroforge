import { test } from 'node:test';
import assert from 'node:assert/strict';
import { vec3 } from '@aeroforge/sim-core';
import { createTracker } from './tracker.js';
import type { TrajectoryEvaluation } from './minsnap.js';

function trajectoryAt(position: { x: number; y: number; z: number }, velocity: { x: number; y: number; z: number }, acceleration: { x: number; y: number; z: number }): TrajectoryEvaluation {
  return {
    position: vec3.vec3(position.x, position.y, position.z),
    velocity: vec3.vec3(velocity.x, velocity.y, velocity.z),
    acceleration: vec3.vec3(acceleration.x, acceleration.y, acceleration.z),
    jerk: vec3.ZERO_VEC3,
  };
}

test('零误差：指令加速度 = 前馈', () => {
  const tracker = createTracker();
  const trajectory = trajectoryAt(vec3.vec3(0, 0, -2), vec3.vec3(1, 0, 0), vec3.vec3(0.5, 0, 0));
  const reference = tracker.update(vec3.vec3(0, 0, -2), vec3.vec3(1, 0, 0), trajectory, 0.005);
  assert.ok(Math.abs(reference.acceleration.x - 0.5) < 1e-9);
  assert.ok(Math.abs(reference.acceleration.y) < 1e-9);
});

test('位置误差 +x：指令加速度向参考方向增大', () => {
  const tracker = createTracker({ positionBandwidth: 3, accelerationLimit: 100 });
  const trajectory = trajectoryAt(vec3.vec3(1, 0, -2), vec3.ZERO_VEC3, vec3.ZERO_VEC3);
  const reference = tracker.update(vec3.vec3(0, 0, -2), vec3.ZERO_VEC3, trajectory, 0.005);
  assert.ok(reference.acceleration.x > 3 * 3, `a_cmd.x=${reference.acceleration.x}`);
});

test('速度误差阻尼：飞行器快于参考时指令加速度减小', () => {
  const tracker = createTracker({ damping: 1.0, accelerationLimit: 100 });
  const trajectory = trajectoryAt(vec3.vec3(0, 0, -2), vec3.vec3(0, 0, 0), vec3.vec3(0, 0, 0));
  const reference = tracker.update(vec3.vec3(0, 0, -2), vec3.vec3(1, 0, 0), trajectory, 0.005);
  assert.ok(reference.acceleration.x < -5.9, `a_cmd.x=${reference.acceleration.x}`);
});

test('积分累积与 reset：持续误差下积分项增长，reset 清零', () => {
  const tracker = createTracker({ integralGain: 0.2, accelerationLimit: 100 });
  const trajectory = trajectoryAt(vec3.vec3(0.5, 0, -2), vec3.ZERO_VEC3, vec3.ZERO_VEC3);
  const position = vec3.ZERO_VEC3;
  const first = tracker.update(position, vec3.ZERO_VEC3, trajectory, 0.005);
  tracker.update(position, vec3.ZERO_VEC3, trajectory, 0.005);
  const third = tracker.update(position, vec3.ZERO_VEC3, trajectory, 0.005);
  assert.ok(third.acceleration.x > first.acceleration.x, '积分项应累积');
  tracker.reset();
  const after = tracker.update(position, vec3.ZERO_VEC3, trajectory, 0.005);
  assert.ok(Math.abs(after.acceleration.x - first.acceleration.x) < 1e-9, 'reset 后应回到首步水平');
});

test('航向：yaw 取参考速度方向，低速保持上次航向', () => {
  const tracker = createTracker();
  const moving = trajectoryAt(vec3.vec3(0, 0, -2), vec3.vec3(1, 1, 0), vec3.ZERO_VEC3);
  const first = tracker.update(vec3.ZERO_VEC3, vec3.ZERO_VEC3, moving, 0.005);
  assert.ok(Math.abs(first.yaw - Math.PI / 4) < 1e-9);
  const stopped = trajectoryAt(vec3.vec3(0, 0, -2), vec3.ZERO_VEC3, vec3.ZERO_VEC3);
  const second = tracker.update(vec3.ZERO_VEC3, vec3.ZERO_VEC3, stopped, 0.005);
  assert.ok(Math.abs(second.yaw - Math.PI / 4) < 1e-9, '低速应保持航向');
  assert.ok(Math.abs(second.yawRate) < 1e-9);
});

test('确定性：reset 后相同输入序列输出逐位一致', () => {
  const run = (): number[] => {
    const tracker = createTracker();
    const outputs: number[] = [];
    for (let i = 0; i < 20; i++) {
      const trajectory = trajectoryAt(
        vec3.vec3(0.1 * i, 0.05 * i, -2),
        vec3.vec3(0.2, 0.1, 0),
        vec3.vec3(0.05, -0.02, 0),
      );
      const reference = tracker.update(vec3.vec3(0, 0, -2), vec3.vec3(0.15, 0.05, 0), trajectory, 0.005);
      outputs.push(reference.acceleration.x, reference.acceleration.y, reference.acceleration.z, reference.yaw, reference.yawRate);
    }
    return outputs;
  };
  assert.deepStrictEqual(run(), run());
});
