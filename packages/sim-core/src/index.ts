// 仿真内核对外导出。零第三方依赖；确定性纯函数；NED / SI / 弧度。
// 详见 docs/spec.md 第 3–6 章与 .qoder/rules/aeroforge.md。

export * as vec3 from './math/vec3.js';
export * as mat3 from './math/mat3.js';
export * as quat from './math/quat.js';
export type { Vec3 } from './math/vec3.js';
export type { Mat3 } from './math/mat3.js';
export type { Quaternion } from './math/quat.js';
export * from './constants.js';
export * from './prng.js';
export * from './types.js';
export * from './integrator.js';
export * from './rigidbody.js';
export * from './battery.js';
export * from './quadrotor.js';
export * from './wind.js';
export * from './world.js';
export * from './contact.js';
export * from './sim.js';