import assert from 'node:assert/strict';
import { test } from 'node:test';
import { quat, vec3 } from '@aeroforge/sim-core';
import {
  eulerForDisplay,
  interpolateSnapshot,
  quaternionToMatrix,
  toThreeDirection,
  toThreePosition,
  toThreeQuaternion,
  type QuatWxyz,
  type ThreeQuaternion,
} from './frame.js';

/** 用 three 约定 (x,y,z,w) 四元数旋转 three 向量（本地 Hamilton 积，供交叉验证） */
function rotateThree(q: ThreeQuaternion, v: readonly [number, number, number]): [number, number, number] {
  const qx = q[0]!;
  const qy = q[1]!;
  const qz = q[2]!;
  const qw = q[3]!;
  const t: [number, number, number] = [
    2 * (qy * v[2] - qz * v[1]),
    2 * (qz * v[0] - qx * v[2]),
    2 * (qx * v[1] - qy * v[0]),
  ];
  return [
    v[0] + qw * t[0] + (qy * t[2] - qz * t[1]),
    v[1] + qw * t[1] + (qz * t[0] - qx * t[2]),
    v[2] + qw * t[2] + (qx * t[1] - qy * t[0]),
  ];
}

test('坐标映射：NED (1,2,3) → three (北, 上, 东) = (1,−3,2)', () => {
  assert.deepStrictEqual(toThreePosition({ x: 1, y: 2, z: 3 }), [1, -3, 2]);
  assert.deepStrictEqual(toThreeDirection({ x: 1, y: 2, z: 3 }), [1, -3, 2]);
});

test('四元数映射：单位四元数 → 单位四元数（共轭映射 M·I·Mᵀ = I）', () => {
  const mapped = toThreeQuaternion({ w: 1, x: 0, y: 0, z: 0 });
  assert.deepStrictEqual(mapped, [0, 0, 0, 1]);
});

test('交叉验证：任意 sim 姿态下「先旋后映射 ≡ 先映射后旋」', () => {
  const axes = [
    { axis: vec3.vec3(0, 0, 1), angle: 0.7 },
    { axis: vec3.vec3(0, 1, 0), angle: -0.4 },
    { axis: vec3.vec3(1, 0, 0), angle: 1.1 },
    { axis: vec3.normalize(vec3.vec3(1, 2, 3)), angle: 2.0 },
  ];
  const vectors = [vec3.vec3(1, 0, 0), vec3.vec3(0, 0, -1), vec3.vec3(0.3, -0.7, 0.2)];
  for (const { axis, angle } of axes) {
    const q = quat.normalize(quat.fromAxisAngle(axis, angle));
    for (const v of vectors) {
      const rotated = quat.rotateVector(q, v);
      const expected = toThreePosition(rotated);
      const actual = rotateThree(toThreeQuaternion(q), toThreePosition(v));
      for (let i = 0; i < 3; i++) {
        assert.ok(Math.abs(actual[i]! - expected[i]!) < 1e-12, `axis=${JSON.stringify(axis)} v=${JSON.stringify(v)}`);
      }
    }
  }
});

test('旋转矩阵：绕 z（下）轴 90° 偏航 → body x（列 0）指向东', () => {
  const q = quat.fromAxisAngle(vec3.vec3(0, 0, 1), Math.PI / 2);
  const rotation = quaternionToMatrix(q);
  // 行主序矩阵的列 0 = body x 在 NED 下的分量
  const bodyX = [rotation[0]![0]!, rotation[1]![0]!, rotation[2]![0]!];
  assert.ok(Math.abs(bodyX[0]!) < 1e-12);
  assert.ok(Math.abs(bodyX[1]! - 1) < 1e-12, `bodyX.y=${bodyX[1]}`);
  assert.ok(Math.abs(bodyX[2]!) < 1e-12);
});

test('显示欧拉角：与 sim-core fromEuler 往返一致（仅显示层）', () => {
  const cases = [
    { roll: 0.3, pitch: -0.2, yaw: 0.5 },
    { roll: -1.1, pitch: 0.6, yaw: 2.4 },
    { roll: 0, pitch: 0, yaw: -0.9 },
  ];
  for (const expected of cases) {
    const q = quat.fromEuler(expected.roll, expected.pitch, expected.yaw);
    const { yaw, pitch, roll } = eulerForDisplay(q);
    assert.ok(Math.abs(yaw - expected.yaw) < 1e-12, `yaw=${yaw}`);
    assert.ok(Math.abs(pitch - expected.pitch) < 1e-12, `pitch=${pitch}`);
    assert.ok(Math.abs(roll - expected.roll) < 1e-12, `roll=${roll}`);
  }
});

test('快照插值：t=0/1 取端点，中点 90° 旋转取半角，位置线性', () => {
  const before = {
    time: 0,
    position: { x: 0, y: 0, z: -2 },
    attitude: { w: 1, x: 0, y: 0, z: 0 } satisfies QuatWxyz,
  };
  const after = {
    time: 0.1,
    position: { x: 2, y: 0, z: -2 },
    attitude: quat.fromAxisAngle(vec3.vec3(0, 1, 0), Math.PI / 2) satisfies QuatWxyz,
  };
  const start = interpolateSnapshot(before, after, 0);
  assert.deepStrictEqual(start.position, before.position);
  assert.ok(Math.abs(start.attitude.w - 1) < 1e-12);

  const end = interpolateSnapshot(before, after, 1);
  assert.ok(Math.abs(end.position.x - 2) < 1e-12);
  assert.ok(Math.abs(end.attitude.w - after.attitude.w) < 1e-12);

  const mid = interpolateSnapshot(before, after, 0.5);
  assert.ok(Math.abs(mid.position.x - 1) < 1e-12);
  // 90° 的一半 = 45°：绕 +y 45° 的 (w,x,y,z) = (cos22.5°, 0, sin22.5°, 0)
  assert.ok(Math.abs(mid.attitude.w - Math.cos(Math.PI / 8)) < 1e-12, `w=${mid.attitude.w}`);
  assert.ok(Math.abs(mid.attitude.y - Math.sin(Math.PI / 8)) < 1e-12, `y=${mid.attitude.y}`);
});
