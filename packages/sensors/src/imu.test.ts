import assert from 'node:assert/strict';
import { test } from 'node:test';
import { createPrng, GRAVITY, quat, vec3 } from '@aeroforge/sim-core';
import { Imu } from './imu.js';
import { ACCELEROMETER_NOISE_DENSITY, IMU_FREQUENCY_HZ, TURN_ON_BIAS_LIMIT } from './constants.js';
import { makeState } from './test-fixtures.js';

const ZERO_ACCELERATION = (): ReturnType<typeof vec3.vec3> => vec3.ZERO_VEC3;

function collect(imu: Imu, samples: number): { accel: number[]; gyro: number[] } {
  const accel: number[] = [];
  const gyro: number[] = [];
  const state = makeState();
  for (let i = 0; i < samples; i++) {
    const m = imu.sample(state, i / IMU_FREQUENCY_HZ);
    if (m) {
      accel.push(m.accelerometer.z);
      gyro.push(m.gyroscope.x);
    }
  }
  return { accel, gyro };
}

function mean(values: number[]): number {
  return values.reduce((a, b) => a + b, 0) / values.length;
}

function std(values: number[]): number {
  const m = mean(values);
  return Math.sqrt(mean(values.map((v) => (v - m) * (v - m))));
}

test('静态比力：均值 ≈ −g（机体系 z），白噪声 σ ≈ 0.4 m/s²', () => {
  const imu = new Imu({ prng: createPrng(3), accelerationOf: ZERO_ACCELERATION });
  const { accel } = collect(imu, 20000);
  assert.ok(Math.abs(mean(accel) + GRAVITY) < 0.05, `mean=${mean(accel)}`);
  const expectedStd = ACCELEROMETER_NOISE_DENSITY * Math.sqrt(IMU_FREQUENCY_HZ);
  assert.ok(Math.abs(std(accel) - expectedStd) < 0.03, `std=${std(accel)}`);
});

test('开机零偏在 ±0.02 内，随机游走缓慢演化', () => {
  const imu = new Imu({ prng: createPrng(3), accelerationOf: ZERO_ACCELERATION });
  const bias = imu.currentAccelerometerBias;
  for (const component of [bias.x, bias.y, bias.z]) {
    assert.ok(Math.abs(component) <= TURN_ON_BIAS_LIMIT);
  }
  collect(imu, 40000);
  const drifted = imu.currentAccelerometerBias;
  const change = Math.abs(drifted.x - bias.x);
  assert.ok(change > 0 && change < 0.01, `change=${change}`);
});

test('姿态旋转：横滚 90° 时比力转到机体系 −y（Rᵀ 一致性）', () => {
  const attitude = quat.fromAxisAngle(vec3.vec3(1, 0, 0), Math.PI / 2);
  const imu = new Imu({ prng: createPrng(4), accelerationOf: ZERO_ACCELERATION });
  const state = makeState({ attitude });
  let sumY = 0;
  let n = 0;
  for (let i = 0; i < 4000; i++) {
    const m = imu.sample(state, i / IMU_FREQUENCY_HZ);
    if (m) {
      sumY += m.accelerometer.y;
      n++;
    }
  }
  // 横滚 +90°：NED (0,0,−g) → body (0,−g,0)
  assert.ok(Math.abs(sumY / n + GRAVITY) < 0.05, `meanY=${sumY / n}`);
});

test('陀螺：真值角速率 + 零偏，白噪声 σ ≈ 0.02 rad/s', () => {
  const imu = new Imu({ prng: createPrng(6), accelerationOf: ZERO_ACCELERATION });
  const state = makeState({ angularVelocity: vec3.vec3(0.5, 0, 0) });
  const values: number[] = [];
  for (let i = 0; i < 20000; i++) {
    const m = imu.sample(state, i / IMU_FREQUENCY_HZ);
    if (m) values.push(m.gyroscope.x);
  }
  assert.ok(Math.abs(mean(values) - 0.5) < 0.03, `mean=${mean(values)}`);
  assert.ok(Math.abs(std(values) - 0.02) < 0.002, `std=${std(values)}`);
});

test('漂移突变：加速度计零偏三轴跳变', () => {
  const imu = new Imu({ prng: createPrng(7), accelerationOf: ZERO_ACCELERATION });
  const before = imu.currentAccelerometerBias;
  imu.injectDriftJump(0.5);
  const after = imu.currentAccelerometerBias;
  assert.ok(Math.abs(after.x - before.x - 0.5) < 1e-12);
  assert.ok(Math.abs(after.z - before.z - 0.5) < 1e-12);
});

test('确定性：同 seed 两次采样序列逐位相同', () => {
  const run = (): number[] => {
    const imu = new Imu({ prng: createPrng(8), accelerationOf: ZERO_ACCELERATION });
    const state = makeState();
    const out: number[] = [];
    for (let i = 0; i < 1000; i++) {
      const m = imu.sample(state, i / IMU_FREQUENCY_HZ);
      if (m) out.push(m.accelerometer.x, m.gyroscope.z);
    }
    return out;
  };
  assert.deepStrictEqual(run(), run());
});