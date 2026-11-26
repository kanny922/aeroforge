import assert from 'node:assert/strict';
import { test } from 'node:test';
import { createPrng, vec3 } from '@aeroforge/sim-core';
import { Sensor } from './sensor.js';
import { Barometer } from './barometer.js';
import { makeState } from './test-fixtures.js';

class CountingSensor extends Sensor<number> {
  count = 0;
  constructor(seed: number) {
    super(createPrng(seed), 10);
  }
  protected measure(): number {
    return ++this.count;
  }
}

test('频率调度：10Hz 传感器在 100Hz 调用下每 10 次出一次数', () => {
  const sensor = new CountingSensor(1);
  let produced = 0;
  for (let i = 0; i < 100; i++) {
    if (sensor.sample(makeState(), i * 0.01) !== null) produced++;
  }
  assert.equal(produced, 10);
});

test('enable/disable 开关', () => {
  const sensor = new CountingSensor(1);
  sensor.setEnabled(false);
  assert.equal(sensor.sample(makeState(), 0), null);
  sensor.setEnabled(true);
  assert.notEqual(sensor.sample(makeState(), 0), null);
});

test('丢包率 = 1 时全部丢弃，= 0 时不丢', () => {
  const always = new CountingSensor(1);
  always.setPacketLossRate(1);
  for (let i = 0; i < 20; i++) assert.equal(always.sample(makeState(), i * 0.1), null);
  const never = new CountingSensor(1);
  never.setPacketLossRate(0);
  for (let i = 0; i < 20; i++) assert.notEqual(never.sample(makeState(), i * 0.1), null);
});

test('卡死：输出冻结为最后一次有效测量', () => {
  const sensor = new CountingSensor(1);
  const first = sensor.sample(makeState(), 0);
  sensor.setStuck(true);
  for (let i = 1; i < 10; i++) assert.equal(sensor.sample(makeState(), i * 0.1), first);
  sensor.setStuck(false);
  assert.notEqual(sensor.sample(makeState(), 1.0), first);
});

test('漂移突变：气压计偏置跳变后短期均值平移（马尔可夫随后缓慢回归）', () => {
  const state = makeState();
  const before = new Barometer({ prng: createPrng(5), temperatureDriftRate: 0 });
  const after = new Barometer({ prng: createPrng(5), temperatureDriftRate: 0 });
  after.injectDriftJump(1.5);
  const mean = (sensor: Barometer): number => {
    let sum = 0;
    let n = 0;
    for (let i = 0; i < 200; i++) {
      const m = sensor.sample(state, i * 0.02);
      if (m) {
        sum += m.altitude;
        n++;
      }
    }
    return sum / n;
  };
  assert.ok(Math.abs(mean(after) - mean(before) - 1.5) < 0.1);
});

test('确定性：同 seed 同调用序列输出逐位相同', () => {
  const run = (): (number | null)[] => {
    const sensor = new Barometer({ prng: createPrng(9) });
    const out: (number | null)[] = [];
    for (let i = 0; i < 200; i++) out.push(sensor.sample(makeState(), i * 0.005)?.altitude ?? null);
    return out;
  };
  assert.deepStrictEqual(run(), run());
});

test('丢包率统计：0.3 丢包率下保留比例 ≈ 0.7', () => {
  const sensor = new CountingSensor(11);
  sensor.setPacketLossRate(0.3);
  let kept = 0;
  const trials = 5000;
  for (let i = 0; i < trials; i++) {
    if (sensor.sample(makeState(), i * 0.1) !== null) kept++;
  }
  assert.ok(Math.abs(kept / trials - 0.7) < 0.03, `kept=${kept / trials}`);
  assert.ok(vec3.length(vec3.ZERO_VEC3) === 0);
});