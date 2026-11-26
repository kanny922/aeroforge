import { test } from 'node:test';
import assert from 'node:assert/strict';
import { quat, vec3 } from '@aeroforge/sim-core';
import { LqrController, buildLinearizedSystem, discretize, solveDiscreteRiccati, buildCostMatrices } from './lqr.js';
import { identity, inverse, multiply, frobeniusNorm, subtract } from './matrix.js';
import { DEFAULT_LQR_WEIGHTS } from './params.js';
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

test('线性化系统物理符号：+x 位置误差产生回拉（δv̇ 方向正确）', () => {
  const { a, b } = buildLinearizedSystem(1.5, { x: 0.029125, y: 0.029125, z: 0.055225 });
  // δv̇x = −g·δθy：A[3,7] = −g
  assert.ok(Math.abs(a.data[3 * 15 + 7]! + 9.80665) < 1e-12);
  // δv̇y = +g·δθx：A[4,6] = +g
  assert.ok(Math.abs(a.data[4 * 15 + 6]! - 9.80665) < 1e-12);
  // δv̇z = −δT/m：B[5,0] = −1/m
  assert.ok(Math.abs(b.data[5 * 4 + 0]! + 1 / 1.5) < 1e-12);
});

test('离散化精度：e^{A·dt} 与单位阵可逆性（小 dt 下 A_d ≈ I + A·dt）', () => {
  const { a, b } = buildLinearizedSystem(1.5, { x: 0.029125, y: 0.029125, z: 0.055225 });
  const { discreteA } = discretize(a, b, 0.005);
  // A_d[0,3] ≈ dt（δp = δv·dt 主导项）
  assert.ok(Math.abs(discreteA.data[0 * 15 + 3]! - 0.005) < 1e-6);
  // 逆矩阵往返 ≈ 单位阵
  const round = multiply(discreteA, inverse(discreteA));
  assert.ok(frobeniusNorm(subtract(round, identity(15))) < 1e-8);
});

test('Riccati 收敛：P 对称正定（分块求解）', () => {
  const { a, b } = buildLinearizedSystem(1.5, { x: 0.029125, y: 0.029125, z: 0.055225 });
  const { discreteA, discreteB } = discretize(a, b, 0.005);
  const { q, r } = buildCostMatrices(DEFAULT_LQR_WEIGHTS);
  const p = solveDiscreteRiccati(discreteA, discreteB, q, r);
  for (let i = 0; i < 15; i++) {
    for (let j = 0; j < 15; j++) {
      assert.ok(Math.abs(p.data[i * 15 + j]! - p.data[j * 15 + i]!) < 1e-9, `P 不对称 @(${i},${j})`);
    }
    assert.ok(p.data[i * 15 + i]! > 0, `P 对角元非正 @(${i},${i})`);
  }
});

test('线性化解耦性：A/B/Q/R 在轴块划分下块对角（Riccati 分块求解的前提）', () => {
  const { a, b } = buildLinearizedSystem(1.5, { x: 0.029125, y: 0.029125, z: 0.055225 });
  const { discreteA, discreteB } = discretize(a, b, 0.005);
  const { q, r } = buildCostMatrices(DEFAULT_LQR_WEIGHTS);
  const blocks = [
    { stateIndices: [0, 3, 7, 10, 12], inputIndices: [2] },
    { stateIndices: [1, 4, 6, 9, 13], inputIndices: [1] },
    { stateIndices: [2, 5, 14], inputIndices: [0] },
    { stateIndices: [8, 11], inputIndices: [3] },
  ];
  const stateBlockOf = new Map<number, number>();
  const inputBlockOf = new Map<number, number>();
  blocks.forEach((block, k) => {
    block.stateIndices.forEach((i) => stateBlockOf.set(i, k));
    block.inputIndices.forEach((j) => inputBlockOf.set(j, k));
  });
  // 块对角：行与列分属不同块的位置必须为零（同块内部允许任意值）
  const assertBlockDiagonal = (
    m: { rows: number; cols: number; data: Float64Array },
    rowIsState: boolean,
    colIsState: boolean,
  ): void => {
    for (let i = 0; i < m.rows; i++) {
      for (let j = 0; j < m.cols; j++) {
        const rowBlock = rowIsState ? stateBlockOf.get(i) : inputBlockOf.get(i);
        const colBlock = colIsState ? stateBlockOf.get(j) : inputBlockOf.get(j);
        if (rowBlock !== colBlock) {
          assert.ok(Math.abs(m.data[i * m.cols + j]!) < 1e-12, `块外非零 @(${i},${j})`);
        }
      }
    }
  };
  assertBlockDiagonal(a, true, true);
  assertBlockDiagonal(discreteA, true, true);
  assertBlockDiagonal(discreteB, true, false);
  assertBlockDiagonal(q, true, true);
  assertBlockDiagonal(r, false, false);
});

test('悬停稳态：推力 ≈ mg，力矩 ≈ 0', () => {
  const controller = new LqrController();
  const reference = hoverReference(vec3.vec3(0, 0, -2));
  const vehicle = hoverVehicle();
  let output = controller.update(vehicle, reference, 0.005);
  for (let i = 0; i < 10; i++) output = controller.update(vehicle, reference, 0.005);
  assert.ok(Math.abs(output.thrust - HOVER_THRUST) < 1e-6);
  assert.ok(Math.abs(output.torque.x) < 1e-9);
  assert.ok(Math.abs(output.torque.y) < 1e-9);
  assert.ok(Math.abs(output.torque.z) < 1e-9);
});

test('位置误差 +x：俯仰力矩为正（与 cascade/SE3 符号一致）', () => {
  const controller = new LqrController();
  const reference = hoverReference(vec3.vec3(0, 0, -2));
  const vehicle = hoverVehicle({ position: vec3.vec3(1, 0, -2) });
  const output = controller.update(vehicle, reference, 0.005);
  assert.ok(output.torque.y > 0, `torque.y=${output.torque.y}`);
});

test('确定性：reset 后相同输入序列输出逐位一致', () => {
  const run = (): number[] => {
    const controller = new LqrController();
    const reference = { ...hoverReference(vec3.vec3(0.5, -0.3, -2)), acceleration: vec3.vec3(0.2, 0.1, 0) };
    const vehicle = hoverVehicle({ position: vec3.vec3(0.1, 0.2, -2), angularVelocity: vec3.vec3(0.1, -0.1, 0.2) });
    const outputs: number[] = [];
    for (let i = 0; i < 30; i++) {
      const output = controller.update(vehicle, reference, 0.005);
      outputs.push(output.thrust, output.torque.x, output.torque.y, output.torque.z);
    }
    return outputs;
  };
  assert.deepStrictEqual(run(), run());
});
