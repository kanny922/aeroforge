import assert from 'node:assert/strict';
import { describe, it } from 'node:test';
import { vec3 } from '@aeroforge/sim-core';
import { sampleReferencePath } from './reference-path.js';

describe('sampleReferencePath', () => {
  it('包含周期起点与终点，闭合轨迹首尾相接', () => {
    const path = sampleReferencePath({
      duration: 2 * Math.PI,
      evaluate: (time) => ({ position: vec3.vec3(Math.cos(time), Math.sin(time), -2) }),
    }, 40);
    assert.equal(path.length, 41);
    assert.ok(Math.abs(path[0]!.x - path.at(-1)!.x) < 1e-12);
    assert.ok(Math.abs(path[0]!.y - path.at(-1)!.y) < 1e-12);
  });

  it('固定点数且直接返回采样器坐标', () => {
    const path = sampleReferencePath({ duration: 1, evaluate: (time) => ({ position: vec3.vec3(time, 0, 0) }) }, 4);
    assert.deepEqual(path.map((point) => point.x), [0, 0.25, 0.5, 0.75, 1]);
  });
});
