import assert from 'node:assert/strict';
import { test } from 'node:test';
import { createPrng, createWorld, quat, vec3 } from '@aeroforge/sim-core';
import { Camera } from './camera.js';
import { CAMERA_HEIGHT, CAMERA_WIDTH } from './constants.js';
import { makeState } from './test-fixtures.js';

test('默认 640×480：缓冲尺寸正确，水平朝下中心像素命中地面深度 ≈ 2 m', () => {
  const camera = new Camera({ prng: createPrng(8), world: createWorld() });
  const m = camera.sample(makeState(), 0);
  assert.ok(m);
  assert.equal(m.width, CAMERA_WIDTH);
  assert.equal(m.height, CAMERA_HEIGHT);
  assert.equal(m.rgb.length, CAMERA_WIDTH * CAMERA_HEIGHT * 3);
  assert.equal(m.depth.length, CAMERA_WIDTH * CAMERA_HEIGHT);
  assert.equal(m.semantic.length, CAMERA_WIDTH * CAMERA_HEIGHT);
  const center = (CAMERA_HEIGHT / 2) * CAMERA_WIDTH + CAMERA_WIDTH / 2;
  assert.equal(m.semantic[center], 1);
  assert.ok(Math.abs(m.depth[center]! - 2) < 0.05, `depth=${m.depth[center]}`);
});

test('障碍语义：机体下方盒子中心像素类别 2、深度 ≈ 1 m', () => {
  const box = { min: vec3.vec3(-0.5, -0.5, -1), max: vec3.vec3(0.5, 0.5, -0.5) };
  const camera = new Camera({ prng: createPrng(8), world: createWorld([box]), width: 64, height: 48 });
  const m = camera.sample(makeState(), 0);
  assert.ok(m);
  const center = 24 * 64 + 32;
  assert.equal(m.semantic[center], 2);
  assert.ok(Math.abs(m.depth[center]! - 1) < 0.05);
});

test('天空语义：抬头姿态顶部像素类别 0、深度 Infinity', () => {
  const attitude = quat.fromAxisAngle(vec3.vec3(0, 1, 0), -2.0);
  const camera = new Camera({ prng: createPrng(8), world: createWorld(), width: 64, height: 48 });
  const m = camera.sample(makeState({ attitude }), 0);
  assert.ok(m);
  assert.equal(m.semantic[0], 0);
  assert.equal(m.depth[0], Infinity);
});

test('真值确定性：同状态两帧逐位相同（无噪声）', () => {
  const camera = new Camera({ prng: createPrng(8), world: createWorld(), width: 32, height: 24 });
  const state = makeState();
  const a = camera.sample(state, 0);
  const b = camera.sample(state, 1 / 30);
  assert.ok(a && b);
  assert.deepStrictEqual(Array.from(a.rgb), Array.from(b.rgb));
  assert.deepStrictEqual(Array.from(a.depth), Array.from(b.depth));
});