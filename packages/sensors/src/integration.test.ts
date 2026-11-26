import assert from 'node:assert/strict';
import { test } from 'node:test';
import {
  createPrng,
  createQuadrotorModel,
  createWorld,
  GRAVITY,
  MASS,
  Simulation,
  vec3,
  type SimState,
} from '@aeroforge/sim-core';
import { Imu } from './imu.js';
import { Magnetometer } from './magnetometer.js';
import { Barometer } from './barometer.js';
import { Gps } from './gps.js';
import { OpticalFlow } from './optical-flow.js';
import { Lidar } from './lidar.js';

test('与 sim-core 集成：1s 悬停各传感器采样数等于频率×时间', () => {
  const model = createQuadrotorModel({ enableAerodynamicDrag: false });
  const initialState: SimState = {
    time: 0,
    position: vec3.vec3(0, 0, -2),
    velocity: vec3.ZERO_VEC3,
    attitude: { w: 1, x: 0, y: 0, z: 0 },
    angularVelocity: vec3.ZERO_VEC3,
    rotorSpeeds: [655.8869372416077, 655.8869372416077, 655.8869372416077, 655.8869372416077],
    battery: { stateOfCharge: 1, terminalVoltage: 16.8, current: 0, protection: 'none' },
    wind: { turbulence: vec3.ZERO_VEC3, gust: vec3.ZERO_VEC3 },
  };
  const sim = new Simulation({ model, initialState });
  sim.setControl({ thrust: MASS * GRAVITY, torque: vec3.ZERO_VEC3 });
  const world = createWorld();
  const imu = new Imu({ prng: createPrng(1), accelerationOf: (s) => model.acceleration(s, { thrust: MASS * GRAVITY, torque: vec3.ZERO_VEC3 }) });
  const magnetometer = new Magnetometer({ prng: createPrng(2) });
  const barometer = new Barometer({ prng: createPrng(3) });
  const gps = new Gps({ prng: createPrng(4), world });
  const flow = new OpticalFlow({ prng: createPrng(5), world });
  const lidar = new Lidar({ prng: createPrng(6), world });
  const counts = { imu: 0, mag: 0, baro: 0, gps: 0, flow: 0, lidar: 0 };
  const tick = 1 / 400;
  for (let i = 0; i < 400; i++) {
    const t = i * tick;
    sim.advance(tick);
    const state = sim.currentState;
    if (imu.sample(state, t)) counts.imu++;
    if (magnetometer.sample(state, t)) counts.mag++;
    if (barometer.sample(state, t)) counts.baro++;
    if (gps.sample(state, t)) counts.gps++;
    if (flow.sample(state, t)) counts.flow++;
    if (lidar.sample(state, t)) counts.lidar++;
  }
  assert.deepEqual(counts, { imu: 400, mag: 100, baro: 50, gps: 5, flow: 30, lidar: 10 });
});