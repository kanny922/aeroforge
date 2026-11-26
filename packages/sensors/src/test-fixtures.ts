/** 测试共用状态夹具（仅测试使用，不从 index 导出）。 */

import { quat, vec3, type SimState } from '@aeroforge/sim-core';

export function makeState(overrides: Partial<SimState> = {}): SimState {
  const base: SimState = {
    time: 0,
    position: vec3.vec3(0, 0, -2),
    velocity: vec3.ZERO_VEC3,
    attitude: quat.IDENTITY_QUATERNION,
    angularVelocity: vec3.ZERO_VEC3,
    rotorSpeeds: [655.8869372416077, 655.8869372416077, 655.8869372416077, 655.8869372416077],
    battery: { stateOfCharge: 1, terminalVoltage: 16.8, current: 0, protection: 'none' },
    wind: { turbulence: vec3.ZERO_VEC3, gust: vec3.ZERO_VEC3 },
  };
  return { ...base, ...overrides };
}