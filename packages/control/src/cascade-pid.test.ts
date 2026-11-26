import { test } from 'node:test';
import assert from 'node:assert/strict';
import { quat, vec3 } from '@aeroforge/sim-core';
import { CascadePidController, STARTUP_RAMP_SECONDS } from './cascade-pid.js';
import { desiredAttitude, thrustForAcceleration } from './attitude-utils.js';
import { DEFAULT_CASCADE_GAINS, parseCascadeGains, serializeCascadeGains } from './params.js';
import { hoverReference, type VehicleState } from './types.js';

const HOVER_THRUST = 1.5 * 9.80665;

function hoverVehicle(overrides: Partial<VehicleState> = {}): VehicleState {
  return {
    position: vec3.vec3(0, 0, -2),
    velocity: vec3.ZERO_VEC3,
    attitude: quat.IDENTITY_QUATERNION,
    angularVelocity: vec3.ZERO_VEC3,
    ...overrides,
  };
}

/** 推进过启动软启动段（1s，200 拍 @5ms），让姿态/速率环达到标称增益 */
function advancePastRamp(controller: CascadePidController, vehicle: VehicleState, reference: ReturnType<typeof hoverReference>): void {
  const ticks = Math.round(STARTUP_RAMP_SECONDS / 0.005);
  for (let i = 0; i < ticks; i++) controller.update(vehicle, reference, 0.005);
}

test('悬停稳态：推力 ≈ mg，力矩 ≈ 0（多步收敛）', () => {
  const controller = new CascadePidController();
  const reference = hoverReference(vec3.vec3(0, 0, -2));
  const vehicle = hoverVehicle();
  let output = controller.update(vehicle, reference, 0.005);
  for (let i = 0; i < 20; i++) output = controller.update(vehicle, reference, 0.005);
  assert.ok(Math.abs(output.thrust - HOVER_THRUST) < 1e-6);
  assert.ok(Math.abs(output.torque.x) < 1e-9);
  assert.ok(Math.abs(output.torque.y) < 1e-9);
  assert.ok(Math.abs(output.torque.z) < 1e-9);
});

test('位置误差 +x：俯仰力矩为正（回拉需绕 +y 抬头），推力 > mg', () => {
  const controller = new CascadePidController();
  const reference = hoverReference(vec3.vec3(0, 0, -2));
  const vehicle = hoverVehicle({ position: vec3.vec3(1, 0, -2) });
  advancePastRamp(controller, vehicle, reference);
  const output = controller.update(vehicle, reference, 0.005);
  assert.ok(output.torque.y > 0, `torque.y=${output.torque.y}`);
  assert.ok(output.thrust > HOVER_THRUST + 0.5);
});

test('角速率阻尼：+x 角速率产生 −x 力矩（D 作用于测量）', () => {
  const controller = new CascadePidController();
  const reference = hoverReference(vec3.vec3(0, 0, -2));
  const vehicle = hoverVehicle({ angularVelocity: vec3.vec3(1, 0, 0) });
  advancePastRamp(controller, vehicle, reference);
  const output = controller.update(vehicle, reference, 0.005);
  assert.ok(output.torque.x < -0.5, `torque.x=${output.torque.x}`);
});

test('启动软启动：首拍速率环增益降至下限（力矩∝带宽²），1s 后达标称，reset 重新生效', () => {
  const reference = hoverReference(vec3.vec3(0, 0, -2));
  // 固定 5.7° 俯仰姿态误差：力矩是速率环增益链的直接探针
  const vehicle = hoverVehicle({ attitude: quat.fromAxisAngle(vec3.vec3(0, 1, 0), 0.1) });
  // 首拍 ramp=0.3 → 力矩 ≈ 0.3²×标称 ≈ 0.13（软启动压住增益，但保留首段跟踪能力）
  const first = new CascadePidController().update(vehicle, reference, 0.005);
  assert.ok(Math.abs(first.torque.y) < 0.2, `first.torque.y=${first.torque.y}`);
  assert.ok(Math.abs(first.torque.y) > 0.05, `first.torque.y=${first.torque.y}`);
  // 200 拍（1s）后达到标称：与一次性 dt=1.0 两次调用（首拍积累积分）输出一致
  const ramped = new CascadePidController();
  advancePastRamp(ramped, vehicle, reference);
  const afterRamp = ramped.update(vehicle, reference, 0.005);
  const directController = new CascadePidController();
  directController.update(vehicle, reference, 1.0);
  const direct = directController.update(vehicle, reference, 1.0);
  assert.ok(Math.abs(afterRamp.torque.y - direct.torque.y) < 0.01, `afterRamp=${afterRamp.torque.y} direct=${direct.torque.y}`);
  assert.ok(afterRamp.torque.y < -0.5, `afterRamp.torque.y=${afterRamp.torque.y}`);
  // reset 后软启动重新生效
  const restarted = new CascadePidController();
  advancePastRamp(restarted, vehicle, reference);
  restarted.reset();
  const afterReset = restarted.update(vehicle, reference, 0.005);
  assert.ok(Math.abs(afterReset.torque.y) < 0.2, `afterReset.torque.y=${afterReset.torque.y}`);
});

test('速度环积分限幅：持续误差下积分被钳制', () => {
  const controller = new CascadePidController();
  const reference = hoverReference(vec3.vec3(0, 0, -2));
  const vehicle = hoverVehicle({ position: vec3.vec3(10, 0, -2) });
  for (let i = 0; i < 400; i++) controller.update(vehicle, reference, 0.005);
  // 积分内部状态不直接暴露，但输出必须有界且方向稳定（力矩限幅 ±2）
  const output = controller.update(vehicle, reference, 0.005);
  assert.ok(Math.abs(output.torque.y) <= DEFAULT_CASCADE_GAINS.maxTorque + 1e-12);
  assert.ok(output.torque.y > 0);
});

test('确定性：reset 后相同输入序列输出逐位一致', () => {
  const run = (): number[] => {
    const controller = new CascadePidController();
    const reference = hoverReference(vec3.vec3(1, 1, -2));
    const vehicle = hoverVehicle({ position: vec3.vec3(0, 0, -2) });
    const outputs: number[] = [];
    for (let i = 0; i < 50; i++) {
      const output = controller.update(vehicle, reference, 0.005);
      outputs.push(output.thrust, output.torque.x, output.torque.y, output.torque.z);
    }
    return outputs;
  };
  assert.deepStrictEqual(run(), run());
});

test('desiredAttitude：悬停 → 水平；+x 加速 → 机头下压（b3 向 −x 倾）', () => {
  const hover = desiredAttitude(vec3.ZERO_VEC3, 0);
  assert.ok(Math.abs(hover.w - 1) < 1e-12 && Math.abs(hover.x) + Math.abs(hover.y) + Math.abs(hover.z) < 1e-12);
  const forward = desiredAttitude(vec3.vec3(2, 0, 0), 0);
  const b3 = quat.rotateVector(forward, vec3.vec3(0, 0, 1));
  assert.ok(b3.x < 0, `b3.x=${b3.x}`); // +x 加速 ⇒ 俯冲 ⇒ body z 向 −x（机尾方向）倾斜
  assert.ok(Math.abs(b3.z - 1) < 0.05);
});

test('thrustForAcceleration：水平加速时推力 > mg', () => {
  const hover = thrustForAcceleration(vec3.ZERO_VEC3, 1.5);
  assert.ok(Math.abs(hover - HOVER_THRUST) < 1e-9);
  const accelerating = thrustForAcceleration(vec3.vec3(2, 0, 0), 1.5);
  assert.ok(accelerating > hover + 0.3);
});

test('增益 JSON 往返：serialize → parse 完全一致', () => {
  const json = serializeCascadeGains(DEFAULT_CASCADE_GAINS);
  assert.deepStrictEqual(parseCascadeGains(json), DEFAULT_CASCADE_GAINS);
  assert.throws(() => parseCascadeGains('{"position":{}}'));
  assert.throws(() => parseCascadeGains(JSON.stringify({ ...DEFAULT_CASCADE_GAINS, maxTorque: 'x' })));
});
