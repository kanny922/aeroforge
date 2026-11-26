import assert from 'node:assert/strict';
import { test } from 'node:test';
import { ZERO_VEC3 } from './math/vec3.js';
import { norm } from './math/quat.js';
import {
  FIXED_TIMESTEP,
  GRAVITY,
  MASS,
  MAX_ROTOR_SPEED,
  MOTOR_TIME_CONSTANT,
  THRUST_COEFFICIENT,
} from './constants.js';
import { step } from './integrator.js';
import { mechanicalEnergy } from './rigidbody.js';
import {
  advanceMotors,
  allocateThrusts,
  createQuadrotorModel,
  desaturate,
  INERTIA_MATRIX,
  mixThrusts,
  rotorSpeedCommands,
} from './quadrotor.js';
import { hoverRotorSpeed, makeHoverState, makeState } from './test-fixtures.js';
import type { ControlInput, SimState } from './types.js';

const HOVER_CONTROL: ControlInput = { thrust: MASS * GRAVITY, torque: ZERO_VEC3 };
const MAX_THRUST = THRUST_COEFFICIENT * MAX_ROTOR_SPEED * MAX_ROTOR_SPEED;

test('混控往返：A⁻¹ 后 A 还原 [T,τ]（误差 < 1e-12）', () => {
  const control: ControlInput = { thrust: 14.71, torque: { x: 0.1, y: -0.05, z: 0.02 } };
  const restored = mixThrusts(allocateThrusts(control));
  assert.ok(Math.abs(restored.thrust - control.thrust) < 1e-12);
  assert.ok(Math.abs(restored.torque.x - control.torque.x) < 1e-12);
  assert.ok(Math.abs(restored.torque.y - control.torque.y) < 1e-12);
  assert.ok(Math.abs(restored.torque.z - control.torque.z) < 1e-12);
});

test('去饱和：大幅偏航需求下优先保滚转/俯仰，推力不越界', () => {
  const control: ControlInput = { thrust: MASS * GRAVITY, torque: { x: 0.2, y: -0.1, z: 5 } };
  const thrusts = desaturate(control, MAX_THRUST);
  for (const t of thrusts) assert.ok(t >= 0 && t <= MAX_THRUST + 1e-12);
  const mixed = mixThrusts(thrusts);
  assert.ok(Math.abs(mixed.torque.x - 0.2) < 1e-6);
  assert.ok(Math.abs(mixed.torque.y + 0.1) < 1e-6);
  assert.ok(Math.abs(mixed.torque.z) < 5);
});

test('负推力裁剪：零总推力 + 偏航力矩不产生负电机推力', () => {
  const thrusts = desaturate({ thrust: 0, torque: { x: 0, y: 0, z: 1 } }, MAX_THRUST);
  for (const t of thrusts) assert.ok(t >= 0);
});

test('极端饱和：总推力远超物理上限时全部电机推力落在 [0, T_max]', () => {
  const commands = rotorSpeedCommands({ thrust: 1000, torque: { x: 3, y: -3, z: 3 } }, MAX_ROTOR_SPEED);
  for (const w of commands) assert.ok(w >= 0 && w <= MAX_ROTOR_SPEED + 1e-9);
});

test('去饱和回归：力矩饱和不得归零总推力（防"满油门自由落体"）', () => {
  // 串级在 δθ≈20° 时会同时钉住 maxTorque 与 maxRatio 推力；
  // 旧兜底分支取 thrust=0 保力矩，导致四桨停转、8s 掉高 111m 的正反馈炸机
  const control: ControlInput = { thrust: 2.8 * MASS * GRAVITY, torque: { x: 1.5, y: -1.5, z: 0 } };
  const thrusts = desaturate(control, MAX_THRUST);
  for (const t of thrusts) assert.ok(t >= 0 && t <= MAX_THRUST + 1e-12);
  const mixed = mixThrusts(thrusts);
  assert.ok(mixed.thrust > 0.5 * MASS * GRAVITY, `饱和后总推力仅剩 ${mixed.thrust.toFixed(2)} N`);
  assert.ok(mixed.torque.x > 0 && mixed.torque.y < 0, '力矩方向须保持');
});

test('电机一阶惯性：一个时间常数后达到指令的 63.2%', () => {
  const after = advanceMotors([0, 0, 0, 0], [1000, 1000, 1000, 1000], MOTOR_TIME_CONSTANT);
  for (const w of after) assert.ok(Math.abs(w - 1000 * (1 - Math.exp(-1))) < 1e-9);
  let speeds: readonly [number, number, number, number] = [0, 0, 0, 0];
  for (let i = 0; i < 20; i++) speeds = advanceMotors(speeds, [1000, 1000, 1000, 1000], FIXED_TIMESTEP);
  assert.ok(speeds[0] > 990);
});

test('验收：悬停 10s 高度漂移 < 0.05 m', () => {
  const model = createQuadrotorModel({ enableAerodynamicDrag: false });
  let state = makeHoverState();
  for (let i = 0; i < 2000; i++) state = step(state, HOVER_CONTROL, FIXED_TIMESTEP, model);
  const drift = Math.abs(state.position.z - -2);
  assert.ok(drift < 0.05, `drift=${drift}`);
  assert.ok(Math.abs(norm(state.attitude) - 1) < 1e-12);
});

test('验收：自由落体 1.0s 下落 4.90 ± 0.02 m（无阻力）', () => {
  const model = createQuadrotorModel({ enableAerodynamicDrag: false });
  let state = makeState();
  const off: ControlInput = { thrust: 0, torque: ZERO_VEC3 };
  for (let i = 0; i < 200; i++) state = step(state, off, FIXED_TIMESTEP, model);
  const fallen = state.position.z - -2;
  assert.ok(Math.abs(fallen - 4.9) < 0.02, `fallen=${fallen}`);
});

test('二次阻力使自由落体下落距离小于真空值', () => {
  const model = createQuadrotorModel();
  let state = makeState();
  const off: ControlInput = { thrust: 0, torque: ZERO_VEC3 };
  for (let i = 0; i < 200; i++) state = step(state, off, FIXED_TIMESTEP, model);
  const fallen = state.position.z - -2;
  assert.ok(fallen < 4.9 && fallen > 4.0, `fallen=${fallen}`);
});

test('验收：无阻力无风悬停 60s 机械能误差 < 0.5%', () => {
  const model = createQuadrotorModel({ enableAerodynamicDrag: false });
  let state = makeHoverState();
  const initialEnergy = mechanicalEnergy(state, MASS, INERTIA_MATRIX);
  for (let i = 0; i < 12000; i++) state = step(state, HOVER_CONTROL, FIXED_TIMESTEP, model);
  const finalEnergy = mechanicalEnergy(state, MASS, INERTIA_MATRIX);
  const relativeError = Math.abs(finalEnergy - initialEnergy) / initialEnergy;
  assert.ok(relativeError < 0.005, `relativeError=${relativeError}`);
});

test('确定性：相同初始状态与控制序列两次运行逐位相同', () => {
  const model = createQuadrotorModel();
  const control: ControlInput = { thrust: MASS * GRAVITY, torque: { x: 0.05, y: -0.03, z: 0.01 } };
  const run = (): unknown => {
    let state = makeHoverState();
    for (let i = 0; i < 2000; i++) state = step(state, control, FIXED_TIMESTEP, model);
    return state;
  };
  assert.deepStrictEqual(run(), run());
});

test('滚转力矩产生正向滚转角速率', () => {
  const model = createQuadrotorModel({ enableAerodynamicDrag: false });
  let state = makeHoverState();
  const control: ControlInput = { thrust: MASS * GRAVITY, torque: { x: 0.1, y: 0, z: 0 } };
  for (let i = 0; i < 100; i++) state = step(state, control, FIXED_TIMESTEP, model);
  assert.ok(state.angularVelocity.x > 0.1);
});

test('悬停转速公式自洽：ω_hover 产生的总推力等于 mg', () => {
  const w = hoverRotorSpeed();
  assert.ok(Math.abs(4 * THRUST_COEFFICIENT * w * w - MASS * GRAVITY) < 1e-12);
});

test('运行时风场热更新：setWindConfig 后顺风漂移，清空后漂移不再增长', () => {
  const model = createQuadrotorModel();
  assert.ok(model.setWindConfig, 'DynamicsModel 应暴露 setWindConfig');
  const run = (seconds: number, from: SimState): SimState => {
    let state = from;
    for (let i = 0; i < Math.round(seconds / FIXED_TIMESTEP); i++) {
      state = step(state, HOVER_CONTROL, FIXED_TIMESTEP, model);
    }
    return state;
  };
  // 阶段 1：构造期无风——悬停 2s 无水平漂移
  const baseline = run(2, makeHoverState());
  assert.ok(Math.abs(baseline.position.x) < 0.01, `无风漂移 x=${baseline.position.x}`);
  assert.ok(Math.abs(baseline.velocity.x) < 0.01, `无风 vx=${baseline.velocity.x}`);
  // 接口级：瞬时加速度随 patch 立即生效
  assert.ok(Math.abs(model.acceleration(baseline, HOVER_CONTROL).x) < 1e-9);
  model.setWindConfig({ meanWind: { x: 6, y: 0, z: 0 } });
  assert.ok(model.acceleration(baseline, HOVER_CONTROL).x > 0.1, '6 m/s 顺风应产生 +x 加速度');
  // 阶段 2：6 m/s +x 常值风 5s——顺风加速漂移
  const drifted = run(5, baseline);
  assert.ok(drifted.position.x > 0.5, `顺风漂移 x=${drifted.position.x}`);
  assert.ok(drifted.velocity.x > 1, `顺风速度 vx=${drifted.velocity.x}`);
  // 阶段 3：风清零——同一状态分叉对照：清风轨迹漂移量 < 保风轨迹，且转为减速
  const keptWind = run(3, drifted);
  const accWithWind = model.acceleration(drifted, HOVER_CONTROL).x;
  assert.ok(accWithWind > 0, `保风加速度应为顺风 ${accWithWind}`);
  model.setWindConfig({ meanWind: { x: 0, y: 0, z: 0 } });
  const accCleared = model.acceleration(drifted, HOVER_CONTROL).x;
  assert.ok(accCleared < 0, `清风后阻力减速 ${accCleared}（车辆自身速度相对空气为顺风）`);
  const clearedWind = run(3, drifted);
  assert.ok(clearedWind.position.x < keptWind.position.x, `清风 x=${clearedWind.position.x} 保风 x=${keptWind.position.x}`);
  assert.ok(clearedWind.velocity.x < drifted.velocity.x, `阻力阻尼 vx=${clearedWind.velocity.x} → ${drifted.velocity.x}`);
});