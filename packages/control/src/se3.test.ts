import { test } from 'node:test';
import assert from 'node:assert/strict';
import { quat, vec3 } from '@aeroforge/sim-core';
import { Se3Controller } from './se3.js';
import { DEFAULT_SE3_GAINS } from './params.js';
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

test('悬停稳态：推力 ≈ mg，力矩 ≈ 0', () => {
  const controller = new Se3Controller();
  const reference = hoverReference(vec3.vec3(0, 0, -2));
  const vehicle = hoverVehicle();
  let output = controller.update(vehicle, reference, 0.005);
  for (let i = 0; i < 10; i++) output = controller.update(vehicle, reference, 0.005);
  assert.ok(Math.abs(output.thrust - HOVER_THRUST) < 1e-6);
  assert.ok(Math.abs(output.torque.x) < 1e-9);
  assert.ok(Math.abs(output.torque.y) < 1e-9);
  assert.ok(Math.abs(output.torque.z) < 1e-9);
});

test('位置误差 +x：俯仰力矩为正，与 cascade 符号一致', () => {
  const controller = new Se3Controller();
  const reference = hoverReference(vec3.vec3(0, 0, -2));
  const vehicle = hoverVehicle({ position: vec3.vec3(1, 0, -2) });
  const output = controller.update(vehicle, reference, 0.005);
  assert.ok(output.torque.y > 0, `torque.y=${output.torque.y}`);
  // Lee 推力 = m(g−a_cmd)·b3_actual（投影到实际机体轴）；水平姿态瞬时 T = mg，
  // 随飞行器倾斜才增至 m|g−a_cmd| > mg。
  assert.ok(Math.abs(output.thrust - HOVER_THRUST) < 1e-9);
});

test('大角度误差（倒置 180°）：输出有限且限幅，无 NaN', () => {
  const controller = new Se3Controller();
  const reference = hoverReference(vec3.vec3(0, 0, -2));
  const vehicle = hoverVehicle({ attitude: quat.fromAxisAngle(vec3.vec3(1, 0, 0), Math.PI) });
  const output = controller.update(vehicle, reference, 0.005);
  assert.ok(Number.isFinite(output.thrust));
  assert.ok(Number.isFinite(output.torque.x) && Number.isFinite(output.torque.y) && Number.isFinite(output.torque.z));
  assert.ok(Math.abs(output.torque.x) <= DEFAULT_SE3_GAINS.maxTorque + 1e-12);
  assert.ok(output.thrust < 0.25 * HOVER_THRUST, `倒置时推力投影应接近 0：thrust=${output.thrust}`);
});

test('参考加速度前馈：悬停姿态下水平 a_ref 直接产生倾角力矩', () => {
  const controller = new Se3Controller();
  const reference = { ...hoverReference(vec3.vec3(0, 0, -2)), acceleration: vec3.vec3(2, 0, 0) };
  const vehicle = hoverVehicle();
  const output = controller.update(vehicle, reference, 0.005);
  assert.ok(output.torque.y < 0, `torque.y=${output.torque.y}`); // +x 加速 ⇒ 绕 −y 俯冲
});

test('确定性：reset 后相同输入序列输出逐位一致', () => {
  const run = (): number[] => {
    const controller = new Se3Controller();
    const reference = { ...hoverReference(vec3.vec3(1, 0.5, -2)), acceleration: vec3.vec3(0.5, -0.2, 0) };
    const vehicle = hoverVehicle({ position: vec3.vec3(0.2, 0, -2), angularVelocity: vec3.vec3(0.1, -0.2, 0.3) });
    const outputs: number[] = [];
    for (let i = 0; i < 30; i++) {
      const output = controller.update(vehicle, reference, 0.005);
      outputs.push(output.thrust, output.torque.x, output.torque.y, output.torque.z);
    }
    return outputs;
  };
  assert.deepStrictEqual(run(), run());
});
