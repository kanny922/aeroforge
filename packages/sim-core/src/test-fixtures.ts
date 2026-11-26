/** 测试共用状态夹具（仅测试使用，不从 index 导出）。 */

import { IDENTITY_QUATERNION } from './math/quat.js';
import { ZERO_VEC3 } from './math/vec3.js';
import { GRAVITY, MASS, THRUST_COEFFICIENT } from './constants.js';
import type { SimState } from './types.js';

/** 悬停转速 ω = √(mg/(4·k_T))，rad/s */
export function hoverRotorSpeed(): number {
  return Math.sqrt((MASS * GRAVITY) / (4 * THRUST_COEFFICIENT));
}

export function makeState(overrides: Partial<SimState> = {}): SimState {
  const base: SimState = {
    time: 0,
    position: { x: 0, y: 0, z: -2 },
    velocity: ZERO_VEC3,
    attitude: IDENTITY_QUATERNION,
    angularVelocity: ZERO_VEC3,
    rotorSpeeds: [0, 0, 0, 0],
    battery: { stateOfCharge: 1, terminalVoltage: 16.8, current: 0, protection: 'none' },
    wind: { turbulence: ZERO_VEC3, gust: ZERO_VEC3 },
  };
  return { ...base, ...overrides };
}

/** 悬停初始状态：四电机已处于悬停转速 */
export function makeHoverState(): SimState {
  const w = hoverRotorSpeed();
  return makeState({ rotorSpeeds: [w, w, w, w] });
}