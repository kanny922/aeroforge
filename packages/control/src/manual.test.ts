import assert from 'node:assert/strict';
import { test } from 'node:test';
import { GRAVITY, MASS, vec3 } from '@aeroforge/sim-core';
import { hoverInitialState } from './acceptance-harness.js';
import { DEFAULT_MANUAL_GAINS, hoverThrust } from './params.js';
import { MANUAL_COMMAND_CENTERED, ManualController } from './manual.js';
import { hoverReference, type VehicleState } from './types.js';

function vehicle(): VehicleState {
  const state = hoverInitialState();
  return {
    position: state.position,
    velocity: state.velocity,
    attitude: state.attitude,
    angularVelocity: state.angularVelocity,
  };
}

test('中位指令悬停：推力 = mg、力矩 = 0', () => {
  const controller = new ManualController();
  controller.setCommand(MANUAL_COMMAND_CENTERED);
  const control = controller.update(vehicle(), hoverReference(vec3.vec3(0, 0, -2)), 0.005);
  assert.ok(Math.abs(control.thrust - hoverThrust(MASS)) < 1e-9, `thrust=${control.thrust}`);
  assert.deepStrictEqual(control.torque, { x: 0, y: 0, z: 0 });
});

test('摇杆方向 → 力矩符号：右滚/低头/右偏航为正轴力矩', () => {
  const controller = new ManualController();
  controller.setCommand({ roll: 1, pitch: 0, yaw: 0, vertical: 0 });
  const roll = controller.update(vehicle(), hoverReference(vec3.vec3(0, 0, -2)), 0.005);
  assert.ok(roll.torque.x > 0, `roll torque.x=${roll.torque.x}`);
  assert.equal(roll.torque.y, 0);
  assert.equal(roll.torque.z, 0);

  controller.setCommand({ roll: 0, pitch: 1, yaw: 0, vertical: 0 });
  const pitch = controller.update(vehicle(), hoverReference(vec3.vec3(0, 0, -2)), 0.005);
  assert.ok(pitch.torque.y > 0, `pitch torque.y=${pitch.torque.y}`);

  controller.setCommand({ roll: 0, pitch: 0, yaw: 1, vertical: 0 });
  const yaw = controller.update(vehicle(), hoverReference(vec3.vec3(0, 0, -2)), 0.005);
  assert.ok(yaw.torque.z > 0, `yaw torque.z=${yaw.torque.z}`);
});

test('垂直速度环：爬升指令推力 > mg，下降指令推力 < mg', () => {
  const controller = new ManualController();
  const hover = hoverThrust(MASS);
  controller.setCommand({ roll: 0, pitch: 0, yaw: 0, vertical: 1 });
  const climb = controller.update(vehicle(), hoverReference(vec3.vec3(0, 0, -2)), 0.005);
  assert.ok(climb.thrust > hover, `climb thrust=${climb.thrust}`);

  controller.setCommand({ roll: 0, pitch: 0, yaw: 0, vertical: -1 });
  const descend = controller.update(vehicle(), hoverReference(vec3.vec3(0, 0, -2)), 0.005);
  assert.ok(descend.thrust < hover, `descend thrust=${descend.thrust}`);
});

test('速率跟踪：机体角速率等于指令时力矩归零', () => {
  const controller = new ManualController();
  controller.setCommand({ roll: 0.5, pitch: -0.25, yaw: 0.75, vertical: 0 });
  const state = vehicle();
  const rate = DEFAULT_MANUAL_GAINS.maxCommandedRate;
  const tracking: VehicleState = {
    ...state,
    angularVelocity: vec3.vec3(0.5 * rate, -0.25 * rate, 0.75 * rate),
  };
  const control = controller.update(tracking, hoverReference(vec3.vec3(0, 0, -2)), 0.005);
  assert.ok(Math.abs(control.torque.x) < 1e-9, `torque.x=${control.torque.x}`);
  assert.ok(Math.abs(control.torque.y) < 1e-9, `torque.y=${control.torque.y}`);
  assert.ok(Math.abs(control.torque.z) < 1e-9, `torque.z=${control.torque.z}`);
});

test('力矩限幅：大角速率误差下 |τ| ≤ maxTorque', () => {
  const controller = new ManualController();
  controller.setCommand({ roll: 1, pitch: 1, yaw: 1, vertical: 0 });
  const state = vehicle();
  const spinning: VehicleState = { ...state, angularVelocity: vec3.vec3(-20, 20, 20) };
  const control = controller.update(spinning, hoverReference(vec3.vec3(0, 0, -2)), 0.005);
  const maxTorque = DEFAULT_MANUAL_GAINS.maxTorque;
  assert.ok(Math.abs(control.torque.x) <= maxTorque + 1e-12, `torque.x=${control.torque.x}`);
  assert.ok(Math.abs(control.torque.y) <= maxTorque + 1e-12, `torque.y=${control.torque.y}`);
  assert.ok(Math.abs(control.torque.z) <= maxTorque + 1e-12, `torque.z=${control.torque.z}`);
});

test('lastCommandedAcceleration：水平姿态下 = (0,0,−T/m)（NED 净加速度，不含重力）', () => {
  const controller = new ManualController();
  controller.setCommand(MANUAL_COMMAND_CENTERED);
  controller.update(vehicle(), hoverReference(vec3.vec3(0, 0, -2)), 0.005);
  const acceleration = controller.lastCommandedAcceleration;
  assert.ok(Math.abs(acceleration.x) < 1e-12);
  assert.ok(Math.abs(acceleration.y) < 1e-12);
  assert.ok(Math.abs(acceleration.z + GRAVITY) < 1e-9, `az=${acceleration.z}`);
});

test('确定性：同指令两次更新输出逐位相同', () => {
  const run = () => {
    const controller = new ManualController();
    controller.setCommand({ roll: 0.3, pitch: -0.2, yaw: 0.1, vertical: 0.4 });
    return controller.update(vehicle(), hoverReference(vec3.vec3(0, 0, -2)), 0.005);
  };
  assert.deepStrictEqual(run(), run());
});

test('reset 清空指令回中位', () => {
  const controller = new ManualController();
  controller.setCommand({ roll: 1, pitch: 1, yaw: 1, vertical: 1 });
  controller.reset();
  const control = controller.update(vehicle(), hoverReference(vec3.vec3(0, 0, -2)), 0.005);
  assert.ok(Math.abs(control.thrust - hoverThrust(MASS)) < 1e-9);
  assert.deepStrictEqual(control.torque, { x: 0, y: 0, z: 0 });
});
