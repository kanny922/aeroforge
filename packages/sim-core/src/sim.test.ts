import assert from 'node:assert/strict';
import { test } from 'node:test';
import { FIXED_TIMESTEP, GRAVITY, MASS } from './constants.js';
import { createPrng } from './prng.js';
import { createQuadrotorModel } from './quadrotor.js';
import { Simulation, MAX_STEPS_PER_ADVANCE } from './sim.js';
import { DEFAULT_WIND_CONFIG } from './wind.js';
import { makeHoverState } from './test-fixtures.js';
import type { ControlInput } from './types.js';

const HOVER_CONTROL: ControlInput = { thrust: MASS * GRAVITY, torque: { x: 0, y: 0, z: 0 } };

function makeSimulation(): Simulation {
  const sim = new Simulation({
    model: createQuadrotorModel({ enableAerodynamicDrag: false }),
    initialState: makeHoverState(),
  });
  sim.setControl(HOVER_CONTROL);
  return sim;
}

test('固定步长累加器：advance(12ms) 走 2 步，余量留到下次', () => {
  const sim = makeSimulation();
  assert.equal(sim.advance(0.012), 2);
  assert.ok(Math.abs(sim.currentState.time - 2 * FIXED_TIMESTEP) < 1e-12);
  assert.equal(sim.advance(0.003), 1);
  assert.ok(Math.abs(sim.currentState.time - 3 * FIXED_TIMESTEP) < 1e-12);
});

test('暂停：advance 不推进，stepOnce 仍可单步', () => {
  const sim = makeSimulation();
  sim.pause();
  assert.equal(sim.advance(1), 0);
  assert.equal(sim.currentState.time, 0);
  sim.stepOnce();
  assert.ok(Math.abs(sim.currentState.time - FIXED_TIMESTEP) < 1e-12);
  sim.resume();
  assert.equal(sim.advance(0.005), 1);
});

test('时间缩放：2× 时 advance(10ms) 走 4 步；缩放钳制 [0.1, 4]', () => {
  const sim = makeSimulation();
  sim.setTimeScale(2);
  assert.equal(sim.advance(0.01), 4);
  sim.setTimeScale(100);
  assert.equal(sim.scale, 4);
  sim.setTimeScale(0.001);
  assert.equal(sim.scale, 0.1);
});

test('死亡螺旋防护：单次 advance 步数封顶', () => {
  const sim = makeSimulation();
  assert.equal(sim.advance(100), MAX_STEPS_PER_ADVANCE);
});

test('历史环形缓冲：容量 5、10 步后保留最近 5 个状态（时间升序）', () => {
  const sim = new Simulation({
    model: createQuadrotorModel({ enableAerodynamicDrag: false }),
    initialState: makeHoverState(),
    historyCapacity: 5,
  });
  sim.setControl(HOVER_CONTROL);
  for (let i = 0; i < 10; i++) sim.stepOnce();
  const history = sim.getHistory();
  assert.equal(history.length, 5);
  assert.ok(Math.abs(history[0]!.time - 6 * FIXED_TIMESTEP) < 1e-12);
  assert.equal(history[4], sim.currentState);
});

test('验收：含风全模型同 seed 两次轨迹逐位相同，异 seed 不同', () => {
  const run = (seed: number): unknown => {
    const model = createQuadrotorModel({
      windConfig: { ...DEFAULT_WIND_CONFIG, meanWind: { x: 2, y: 0, z: 0 } },
      prng: createPrng(seed),
    });
    const sim = new Simulation({ model, initialState: makeHoverState() });
    sim.setControl(HOVER_CONTROL);
    for (let i = 0; i < 40; i++) sim.advance(0.05);
    return sim.currentState;
  };
  assert.deepStrictEqual(run(42), run(42));
  assert.notDeepStrictEqual(run(42), run(43));
});

test('验收：性能单步 < 50µs（10 架无人机全模型，Node）', () => {
  const drones = Array.from({ length: 10 }, (_, i) => {
    const model = createQuadrotorModel({
      windConfig: DEFAULT_WIND_CONFIG,
      prng: createPrng(1000 + i),
    });
    const sim = new Simulation({ model, initialState: makeHoverState() });
    sim.setControl(HOVER_CONTROL);
    return sim;
  });
  for (const sim of drones) for (let i = 0; i < 100; i++) sim.stepOnce();
  const stepsPerDrone = 400;
  const start = performance.now();
  for (const sim of drones) for (let i = 0; i < stepsPerDrone; i++) sim.stepOnce();
  const elapsedMicroseconds = (performance.now() - start) * 1000;
  const perStep = elapsedMicroseconds / (drones.length * stepsPerDrone);
  assert.ok(perStep < 50, `perStep=${perStep}µs`);
});