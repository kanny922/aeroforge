/** 实时会话测试：ARM/DISARM/TAKEOFF/LAND/reset 与同 seed 确定性。 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { loadBuiltinLevel } from '@aeroforge/mission';
import type { SetPositionTargetLocalNedMessage } from '@aeroforge/protocol';
import { SimulationSession } from './session.js';

function session(): SimulationSession {
  return new SimulationSession(loadBuiltinLevel('hover-01'), 7);
}

test('ARM 前不推进物理；DISARM 后冻结', () => {
  const simulator = session();
  simulator.advance(1);
  assert.equal(simulator.state.time, 0);
  assert.equal(simulator.flightPhase, 'disarmed');
  assert.equal(simulator.lastControl.thrust, 0);

  assert.equal(simulator.arm(), true);
  simulator.advance(0.1);
  assert.ok(simulator.state.time > 0.09, `time=${simulator.state.time}`);
  assert.ok(simulator.lastControl.thrust > 0);

  simulator.disarm();
  const frozenTime = simulator.state.time;
  const frozenPosition = simulator.state.position;
  simulator.advance(1);
  assert.equal(simulator.state.time, frozenTime);
  assert.deepStrictEqual(simulator.state.position, frozenPosition);
});

test('TAKEOFF 自动 ARM 且目标 3m AGL；LAND 目标离地 0.15m', () => {
  const simulator = session();
  assert.equal(simulator.takeoff(), true);
  assert.equal(simulator.isArmed, true);
  assert.equal(simulator.flightPhase, 'takeoff');
  assert.equal(simulator.referenceState.position.z, -3);
  assert.equal(simulator.land(), true);
  assert.equal(simulator.flightPhase, 'landing');
  assert.equal(simulator.referenceState.position.z, -0.15);
});

test('SET_POSITION_TARGET 更新参考；reset 恢复初始状态', () => {
  const simulator = session();
  simulator.arm();
  const setpoint: SetPositionTargetLocalNedMessage = {
    name: 'SET_POSITION_TARGET_LOCAL_NED',
    timeBootMs: 0,
    targetSystem: 1,
    targetComponent: 1,
    coordinateFrame: 1,
    typeMask: 3576,
    x: 1,
    y: -2,
    z: -4,
    vx: 0,
    vy: 0,
    vz: 0,
    afx: 0,
    afy: 0,
    afz: 0,
    yaw: 0,
    yawRate: 0,
  };
  assert.equal(simulator.setReference(setpoint), true);
  assert.deepStrictEqual(simulator.referenceState.position, { x: 1, y: -2, z: -4 });
  simulator.advance(0.1);
  simulator.reset();
  assert.equal(simulator.state.time, 0);
  assert.equal(simulator.isArmed, false);
  assert.equal(simulator.crashed, false);
  assert.deepStrictEqual(simulator.referenceState.position, simulator.state.position);
});

test('同 seed 与相同 advance 调用序列逐位复现', () => {
  const first = session();
  const second = session();
  for (const simulator of [first, second]) {
    simulator.takeoff();
    simulator.advance(0.025);
    simulator.advance(0.025);
  }
  assert.deepStrictEqual(first.state, second.state);
  assert.deepStrictEqual(first.status(), second.status());
});