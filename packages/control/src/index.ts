// 控制对外契约与实现导出。三套控制器共用 Controller 接口（热切换），
// 输入为估计状态（EkfEstimate 结构兼容），输出 ControlInput（期望推力/力矩）。
// 详见 docs/spec.md 第 9 章与 packages/control/README.md。

export * from './types.js';
export * from './params.js';
export * from './attitude-utils.js';
export * from './cascade-pid.js';
export * from './se3.js';
export * from './manual.js';
export * from './matrix.js';
export * from './lqr.js';
export * from './acceptance-harness.js';
