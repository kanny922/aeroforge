import assert from 'node:assert/strict';
import { test } from 'node:test';
import { FIXED_TIMESTEP, GRAVITY, MASS } from './constants.js';
import { detectContact } from './contact.js';
import { createPrng } from './prng.js';
import { createQuadrotorModel } from './quadrotor.js';
import { Simulation } from './sim.js';
import { createWorld } from './world.js';
import { hoverRotorSpeed, makeHoverState, makeState } from './test-fixtures.js';
import { ZERO_VEC3 } from './math/vec3.js';
import { DEFAULT_WIND_CONFIG } from './wind.js';
import type { SimState } from './types.js';

const GROUND = createWorld();
const BOX = createWorld([{ min: { x: 1, y: -0.5, z: -1 }, max: { x: 2, y: 0.5, z: 0 } }]);
/** 高墙（z 从 −3 到地面）：水平冲刺必撞侧面而非先落地 */
const WALL = createWorld([{ min: { x: 1.5, y: -1, z: -3 }, max: { x: 2, y: 1, z: 0 } }]);
const OFF_CONTROL = { thrust: 0, torque: ZERO_VEC3 };

function freeFallModel() {
  return createQuadrotorModel({ enableAerodynamicDrag: false, enableBattery: false });
}

function runUntilCrash(sim: Simulation, maxSeconds = 10): number {
  const steps = Math.round(maxSeconds / FIXED_TIMESTEP);
  for (let i = 0; i < steps && !sim.crashed; i++) sim.stepOnce();
  return steps;
}

test('触地判定：自由落体从 0.5m 落到地面，撞击速度 √(2gh)', () => {
  const sim = new Simulation({
    model: freeFallModel(),
    initialState: makeState({ position: { x: 3, y: -2, z: -0.5 } }),
    world: GROUND,
  });
  sim.setControl(OFF_CONTROL);
  runUntilCrash(sim);
  assert.ok(sim.crashed, '0.5m 自由落体应触地');
  assert.equal(sim.crashInfo?.cause, 'ground');
  assert.equal(sim.crashInfo?.position.z, 0, '接触点钳到地面高度');
  assert.equal(sim.crashInfo?.position.x, 3);
  assert.equal(sim.crashInfo?.position.y, -2);
  const expected = Math.sqrt(2 * GRAVITY * 0.5);
  assert.ok(Math.abs((sim.crashInfo?.impactSpeed ?? 0) - expected) < 0.02, `v=${sim.crashInfo?.impactSpeed}`);
});

test('钳停冻结：炸机后速度/角速率/转速归零，advance 恒返回 0', () => {
  const sim = new Simulation({ model: freeFallModel(), initialState: makeState(), world: GROUND });
  sim.setControl(OFF_CONTROL);
  runUntilCrash(sim);
  const frozen = sim.currentState;
  assert.deepEqual(frozen.velocity, ZERO_VEC3);
  assert.deepEqual(frozen.angularVelocity, ZERO_VEC3);
  assert.deepEqual([...frozen.rotorSpeeds], [0, 0, 0, 0]);
  assert.equal(frozen.position.z, 0, '不得穿地继续掉');
  assert.equal(sim.advance(1), 0);
  sim.stepOnce();
  assert.equal(sim.currentState, frozen, '冻结后状态不再变化');
});

test('障碍优先：下落穿越障碍盒时判为 obstacle 而非 ground', () => {
  const state = makeState({ position: { x: 1.5, y: 0, z: -0.5 }, velocity: { x: 0, y: 0, z: 1 } });
  const contact = detectContact(state, BOX);
  assert.equal(contact?.cause, 'obstacle');
  assert.equal(contact?.impactSpeed, 1);
});

test('地面判据：仅在下穿（v.z>0）且已越过地面时命中', () => {
  const below = { x: 0, y: 0, z: 0.1 };
  assert.equal(detectContact(makeState({ position: below, velocity: { x: 0, y: 0, z: -1 } }), GROUND), null);
  assert.equal(detectContact(makeState({ position: below, velocity: ZERO_VEC3 }), GROUND), null);
  assert.equal(detectContact(makeState({ position: { x: 0, y: 0, z: -0.1 }, velocity: { x: 0, y: 0, z: 1 } }), GROUND), null);
  assert.equal(detectContact(makeState({ position: below, velocity: { x: 0, y: 0, z: 0.5 } }), GROUND)?.cause, 'ground');
});

test('detectContact 纯函数：不改动入参状态', () => {
  const state = makeState({ position: { x: 0, y: 0, z: 1 }, velocity: { x: 0, y: 0, z: 2 } });
  const before: SimState = JSON.parse(JSON.stringify(state));
  detectContact(state, GROUND);
  assert.deepStrictEqual(state, before);
});

test('未注入 World 时不做检测（既有编排行为向后兼容）', () => {
  const sim = new Simulation({ model: freeFallModel(), initialState: makeState() });
  sim.setControl(OFF_CONTROL);
  for (let i = 0; i < 400; i++) sim.stepOnce();
  assert.equal(sim.crashed, false);
  assert.ok(sim.currentState.position.z > 0, '穿地继续下落属预期（无世界几何）');
});

test('reset：恢复初始状态、清炸机标志与历史、可再次推进', () => {
  const initial = makeState({ position: { x: 0, y: 0, z: -0.5 } });
  const sim = new Simulation({ model: freeFallModel(), initialState: initial, world: GROUND });
  sim.setControl(OFF_CONTROL);
  runUntilCrash(sim);
  assert.ok(sim.crashed);
  sim.reset();
  assert.equal(sim.crashed, false);
  assert.equal(sim.crashInfo, null);
  assert.equal(sim.currentState, initial);
  assert.equal(sim.getHistory().length, 1);
  assert.ok(Math.abs(sim.getHistory()[0]!.position.z + 0.5) < 1e-12);
  assert.equal(sim.advance(FIXED_TIMESTEP * 3), 3, '复位后可重新推进');
});

test('reset 不影响未炸机的常规复位（时间归零、控制保留）', () => {
  const sim = new Simulation({ model: freeFallModel(), initialState: makeHoverState(), world: GROUND });
  sim.setControl({ thrust: GRAVITY * 1.5, torque: ZERO_VEC3 });
  for (let i = 0; i < 20; i++) sim.stepOnce();
  sim.reset();
  assert.equal(sim.currentState.time, 0);
  assert.equal(sim.advance(FIXED_TIMESTEP), 1);
});

test('确定性：同 seed 含风撞墙两次运行的炸机详情逐位相同', () => {
  const run = (): unknown => {
    const model = createQuadrotorModel({
      windConfig: { ...DEFAULT_WIND_CONFIG, meanWind: { x: 4, y: 0, z: 0 } },
      prng: createPrng(77),
    });
    const w = hoverRotorSpeed();
    const sim = new Simulation({
      model,
      initialState: makeState({ rotorSpeeds: [w, w, w, w], velocity: { x: 6, y: 0, z: 0 } }),
      world: WALL,
    });
    sim.setControl({ thrust: MASS * GRAVITY, torque: ZERO_VEC3 });
    for (let i = 0; i < 4000 && !sim.crashed; i++) sim.stepOnce();
    return { crashed: sim.crashed, crashInfo: sim.crashInfo, state: sim.currentState };
  };
  const first = run();
  assert.equal((first as { crashInfo: { cause?: string } }).crashInfo?.cause, 'obstacle');
  assert.deepStrictEqual(first, run());
});
