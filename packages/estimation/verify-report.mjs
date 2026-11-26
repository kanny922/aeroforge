/**
 * 独立查验脚本（非交付代码，仅用于验收演示）。
 * 输出真实测量数字，而不是测试的 pass/fail。
 * 运行：node packages/estimation/verify-report.mjs
 */
import {
  createPrng,
  createQuadrotorModel,
  step,
  integrateAttitude,
  quat,
  vec3,
  mechanicalEnergy,
  INERTIA_MATRIX,
  allocateThrusts,
  mixThrusts,
  rotorSpeedCommands,
  thrustsFromRotorSpeeds,
  advanceWind,
  DEFAULT_WIND_CONFIG,
  electricalPower,
  solveTerminalVoltage,
  cellOpenCircuitVoltage,
  internalResistance,
  GRAVITY,
  MASS,
  AIR_DENSITY_SEA_LEVEL,
  THRUST_COEFFICIENT,
  DISK_AREA,
  BODY_DRAG_COEFFICIENT,
  BODY_REFERENCE_AREA,
  DISK_DRAG_COEFFICIENT,
  FIXED_TIMESTEP,
  MAX_ROTOR_SPEED,
  BATTERY_CELL_COUNT,
  BATTERY_CAPACITY_COULOMB,
  BATTERY_INTERNAL_RESISTANCE,
} from '@aeroforge/sim-core';
import { Ekf } from './dist/ekf.js';
import {
  createSensorRig,
  figureEightTrajectory,
  runScenario,
  staticTrajectory,
} from './dist/test-fixtures.js';
import { createHash } from 'node:crypto';

const DEG = 180 / Math.PI;
const out = [];
const row = (t, e, a, tol, u) => out.push({ t, e, a, tol, u, ok: Math.abs(a - e) <= tol });

const hoverOmega = Math.sqrt((MASS * GRAVITY) / (4 * THRUST_COEFFICIENT));

function initState(over = {}) {
  return {
    time: 0,
    position: vec3.vec3(0, 0, 0),
    velocity: vec3.ZERO_VEC3,
    attitude: quat.IDENTITY_QUATERNION,
    angularVelocity: vec3.ZERO_VEC3,
    rotorSpeeds: [0, 0, 0, 0],
    battery: { stateOfCharge: 1, terminalVoltage: BATTERY_CELL_COUNT * 4.2, current: 0, protection: 'none' },
    wind: { turbulence: vec3.ZERO_VEC3, gust: vec3.ZERO_VEC3 },
    ...over,
  };
}
const ZERO_CTRL = { thrust: 0, torque: { x: 0, y: 0, z: 0 } };

// ─────────────────────────────────────────────────────────
// 1. 自由落体（无阻力）
// ─────────────────────────────────────────────────────────
{
  const model = createQuadrotorModel({ enableAerodynamicDrag: false, enableBattery: false });
  let s = initState();
  for (let i = 0; i < 200; i++) s = step(s, ZERO_CTRL, FIXED_TIMESTEP, model);
  row('自由落体 1.0s 位移（无阻力）', 0.5 * GRAVITY, s.position.z, 0.01, 'm');
}

// ─────────────────────────────────────────────────────────
// 2. 二次阻力全过程 + 终端速度
// ─────────────────────────────────────────────────────────
{
  const model = createQuadrotorModel({ enableAerodynamicDrag: true, enableBattery: false });
  let s = initState();
  for (let i = 0; i < 4000; i++) s = step(s, ZERO_CTRL, FIXED_TIMESTEP, model); // 20 s
  const cdA =
    BODY_DRAG_COEFFICIENT * BODY_REFERENCE_AREA + DISK_DRAG_COEFFICIENT * 4 * DISK_AREA;
  const vt = Math.sqrt((2 * MASS * GRAVITY) / (AIR_DENSITY_SEA_LEVEL * cdA));
  out.push({ t: '终端速度（20s 后 vs 解析 v_t）', e: vt, a: Math.abs(s.velocity.z), tol: vt * 0.01, u: 'm/s', ok: Math.abs(Math.abs(s.velocity.z) - vt) <= vt * 0.01 });
}

// ─────────────────────────────────────────────────────────
// 3. 悬停漂移 10s
// ─────────────────────────────────────────────────────────
{
  const model = createQuadrotorModel({ enableAerodynamicDrag: true, enableBattery: true });
  let s = initState({
    position: vec3.vec3(0, 0, -2),
    rotorSpeeds: [hoverOmega, hoverOmega, hoverOmega, hoverOmega],
  });
  const ctrl = { thrust: MASS * GRAVITY, torque: { x: 0, y: 0, z: 0 } };
  for (let i = 0; i < 2000; i++) s = step(s, ctrl, FIXED_TIMESTEP, model);
  row('悬停 10s 高度漂移', 0, Math.abs(s.position.z + 2), 0.05, 'm');
}

// ─────────────────────────────────────────────────────────
// 4. 机械能守恒 60s（无阻力、无风、定转速）
// ─────────────────────────────────────────────────────────
{
  const model = createQuadrotorModel({ enableAerodynamicDrag: false, enableBattery: false });
  let s = initState({
    position: vec3.vec3(0, 0, -2),
    rotorSpeeds: [hoverOmega, hoverOmega, hoverOmega, hoverOmega],
  });
  const ctrl = { thrust: MASS * GRAVITY, torque: { x: 0, y: 0, z: 0 } };
  const e0 = mechanicalEnergy(s, MASS, INERTIA_MATRIX);
  for (let i = 0; i < 12000; i++) s = step(s, ctrl, FIXED_TIMESTEP, model);
  const e1 = mechanicalEnergy(s, MASS, INERTIA_MATRIX);
  row('机械能相对漂移 60s', 0, Math.abs((e1 - e0) / e0), 0.005, '-');
}

// ─────────────────────────────────────────────────────────
// 5. 确定性（含风 + 全模型），输出哈希
// ─────────────────────────────────────────────────────────
{
  const run = () => {
    const prng = createPrng(42);
    const model = createQuadrotorModel({
      windConfig: { ...DEFAULT_WIND_CONFIG, meanWind: vec3.vec3(2, 1, 0), turbulenceIntensity: 1.5 },
      prng,
    });
    let s = initState({
      position: vec3.vec3(0, 0, -2),
      rotorSpeeds: [hoverOmega, hoverOmega, hoverOmega, hoverOmega],
    });
    const trace = [];
    for (let i = 0; i < 2000; i++) {
      s = step(s, { thrust: MASS * GRAVITY, torque: { x: 0.01, y: -0.01, z: 0 } }, FIXED_TIMESTEP, model);
      if (i % 100 === 0) trace.push(`${s.position.x},${s.position.y},${s.position.z},${s.attitude.w}`);
    }
    return { trace, hash: createHash('sha256').update(trace.join('|')).digest('hex').slice(0, 16) };
  };
  const a = run();
  const b = run();
  out.push({ t: '确定性（同 seed 两次轨迹哈希）', e: a.hash, a: b.hash, tol: 0, u: '', ok: a.hash === b.hash });
}

// ─────────────────────────────────────────────────────────
// 6. 收敛阶：平动（含二次阻力）
// ─────────────────────────────────────────────────────────
{
  const integrateTo = (dt, T) => {
    const model = createQuadrotorModel({ enableAerodynamicDrag: true, enableBattery: false });
    let s = initState({ position: vec3.vec3(0, 0, -5) });
    const n = Math.round(T / dt);
    for (let i = 0; i < n; i++) s = step(s, ZERO_CTRL, dt, model);
    return s.position.z;
  };
  const ref = integrateTo(0.00025, 2);
  const dts = [0.02, 0.01, 0.005, 0.0025];
  const errs = dts.map((dt) => Math.abs(integrateTo(dt, 2) - ref));
  const slopes = [];
  for (let i = 1; i < errs.length; i++) slopes.push(Math.log2(errs[i - 1] / errs[i]));
  out.push({ t: '平动收敛阶（末两次减半，理论 4）', e: 4, a: slopes.at(-1), tol: 0.2, u: '阶', ok: Math.abs(slopes.at(-1) - 4) <= 0.2 });
  out.push({ t: '  └ 各 dt 误差', e: 0, a: errs.map((e) => e.toExponential(2)).join(' / '), tol: 0, u: 'm', ok: true });
}

// ─────────────────────────────────────────────────────────
// 7. 收敛阶：姿态（子步中点法，理论 2 阶）
// ─────────────────────────────────────────────────────────
{
  const omega = vec3.vec3(10, 3, 1);
  const T = 2;
  const exact = quat.multiply(
    quat.IDENTITY_QUATERNION,
    quat.fromAxisAngle(vec3.scale(omega, 1 / vec3.length(omega)), vec3.length(omega) * T),
  );
  const drift = (dt) => {
    let q = quat.IDENTITY_QUATERNION;
    let w = omega;
    const n = Math.round(T / dt);
    for (let i = 0; i < n; i++) {
      const r = integrateAttitude(q, w, () => vec3.ZERO_VEC3, dt, i * dt);
      q = r.attitude;
      w = r.angularVelocity;
    }
    const dot = Math.abs(q.w * exact.w + q.x * exact.x + q.y * exact.y + q.z * exact.z);
    return 2 * Math.acos(Math.min(1, dot));
  };
  const dts = [0.02, 0.01, 0.005, 0.0025];
  const errs = dts.map(drift);
  const slopes = [];
  for (let i = 1; i < errs.length; i++) slopes.push(Math.log2(errs[i - 1] / errs[i]));
  out.push({ t: '姿态收敛阶（恒角速率，子步中点法理论 2）', e: 2, a: slopes.at(-1), tol: 0.25, u: '阶', ok: Math.abs(slopes.at(-1) - 2) <= 0.25 });
}

// ─────────────────────────────────────────────────────────
// 8. 混控往返一致性
// ─────────────────────────────────────────────────────────
{
  const thrusts = [3.0, 4.5, 2.2, 5.1];
  const mixed = mixThrusts(thrusts);
  const back = allocateThrusts(mixed);
  const err = Math.max(...thrusts.map((t, i) => Math.abs(t - back[i])));
  row('混控 A⁻¹·A 往返最大误差', 0, err, 1e-12, 'N');
}

// ─────────────────────────────────────────────────────────
// 9. 参数自洽：悬停功率 / 电流 / 续航
// ─────────────────────────────────────────────────────────
{
  const T = MASS * GRAVITY;
  const p = electricalPower(T, AIR_DENSITY_SEA_LEVEL);
  const ocv = cellOpenCircuitVoltage(1) * BATTERY_CELL_COUNT;
  const v = solveTerminalVoltage(ocv, p, internalResistance(1));
  const i = p / v;
  const minutes = (BATTERY_CAPACITY_COULOMB / i) / 60;
  out.push({ t: '悬停电功率（动量理论/FM=0.55·η=0.8）', e: 0, a: p.toFixed(1), tol: 0, u: 'W', ok: true });
  out.push({ t: '悬停电流（真实 F450 级约 11–15A）', e: 13, a: i.toFixed(2), tol: 2.5, u: 'A', ok: Math.abs(i - 13) <= 2.5 });
  out.push({ t: '理论续航（真实约 20–25 min）', e: 22, a: minutes.toFixed(1), tol: 8, u: 'min', ok: Math.abs(minutes - 22) <= 8 });
  const cdA = BODY_DRAG_COEFFICIENT * BODY_REFERENCE_AREA + DISK_DRAG_COEFFICIENT * 4 * DISK_AREA;
  out.push({ t: '总阻力面积 CdA', e: 0, a: cdA.toFixed(4), tol: 0, u: 'm²', ok: true });
}

// ─────────────────────────────────────────────────────────
// 10. Dryden 湍流平稳统计
// ─────────────────────────────────────────────────────────
{
  const prng = createPrng(7);
  const cfg = { ...DEFAULT_WIND_CONFIG, meanWind: vec3.ZERO_VEC3, turbulenceIntensity: 1.5, turbulenceScaleLength: 50 };
  let w = { turbulence: vec3.ZERO_VEC3, gust: vec3.ZERO_VEC3 };
  const samples = [];
  for (let i = 0; i < 200000; i++) {
    w = advanceWind(w, cfg, prng, 10, i * 0.005, 0.005);
    if (i > 2000) samples.push(w.turbulence.x);
  }
  const mean = samples.reduce((a, b) => a + b, 0) / samples.length;
  const std = Math.sqrt(samples.reduce((a, b) => a + (b - mean) ** 2, 0) / samples.length);
  row('Dryden σ_u（目标 1.5）', 1.5, std, 0.1, 'm/s');
  row('Dryden 均值（目标 0）', 0, Math.abs(mean), 0.05, 'm/s');
}

// ─────────────────────────────────────────────────────────
// 11. 性能：单步耗时（10 架全模型）
// ─────────────────────────────────────────────────────────
{
  const model = createQuadrotorModel({
    windConfig: DEFAULT_WIND_CONFIG,
    prng: createPrng(1),
  });
  let states = Array.from({ length: 10 }, (_, k) =>
    initState({ position: vec3.vec3(k, 0, -2), rotorSpeeds: [hoverOmega, hoverOmega, hoverOmega, hoverOmega] }),
  );
  const ctrl = { thrust: MASS * GRAVITY, torque: { x: 0.001, y: 0.001, z: 0 } };
  for (let i = 0; i < 200; i++) states = states.map((s) => step(s, ctrl, FIXED_TIMESTEP, model)); // warmup
  const N = 2000;
  const t0 = process.hrtime.bigint();
  for (let i = 0; i < N; i++) states = states.map((s) => step(s, ctrl, FIXED_TIMESTEP, model));
  const us = Number(process.hrtime.bigint() - t0) / 1000 / (N * 10);
  row('单步耗时（10 架，每架每步）', 0, us, 50, 'µs');
  out.push({ t: '  └ 10 架实时倍率（5ms 步长）', e: 0, a: (5000 / us / 10).toFixed(1), tol: 0, u: 'x', ok: true });
}

// ─────────────────────────────────────────────────────────
// 12. EKF 验收：输出实测数值（不只看 pass/fail）
// ─────────────────────────────────────────────────────────
{
  const rms = (samples, from, key) => {
    const v = samples.filter((s) => s.time >= from).map((s) => s[key]);
    return Math.sqrt(v.reduce((a, b) => a + b * b, 0) / v.length);
  };
  {
    const tr = staticTrajectory();
    const rig = createSensorRig(100, tr);
    const ekf = new Ekf({ initialPosition: vec3.vec3(0, 0, -2) });
    const s = runScenario(ekf, rig, 60);
    row('静态 60s 姿态 RMS（<0.5°）', 0, rms(s, 10, 'attitudeErrorDeg'), 0.5, '°');
    row('静态 60s 位置 RMS（<0.3m）', 0, rms(s, 10, 'positionError'), 0.3, 'm');
    out.push({ t: '  └ 静态位置 max', e: 0, a: Math.max(...s.filter((x) => x.time >= 10).map((x) => x.positionError)).toFixed(3), tol: 0, u: 'm', ok: true });
  }
  {
    const tr = figureEightTrajectory();
    const rig = createSensorRig(200, tr);
    const ekf = new Ekf({ initialPosition: tr.stateAt(0).position });
    const s = runScenario(ekf, rig, 40);
    row('8 字位置 RMSE（<0.8m）', 0, rms(s, 5, 'positionError'), 0.8, 'm');
    row('8 字姿态 RMSE（<2°）', 0, rms(s, 5, 'attitudeErrorDeg'), 2, '°');
  }
  {
    const tr = staticTrajectory();
    const rig = createSensorRig(300, tr);
    const ekf = new Ekf({ initialPosition: vec3.vec3(0, 0, -2) });
    const s = runScenario(ekf, rig, 42, { gpsOutage: { start: 30, end: 40 } });
    const atEnd = s.find((x) => Math.abs(x.time - 39.9) < 0.05);
    const atRec = s.find((x) => Math.abs(x.time - 42) < 0.11);
    row('GPS 中断 10s 漂移（<3m）', 0, atEnd.positionError, 3, 'm');
    row('恢复 2s 后误差（<0.3m）', 0, atRec.positionError, 0.3, 'm');
  }
}

// ─────────────────────────────────────────────────────────
// 输出
// ─────────────────────────────────────────────────────────
console.log('\n| 查验项 | 期望 | 实测 | 容差 | 结果 |');
console.log('|---|---|---|---|---|');
for (const r of out) {
  const fmt = (x) => (typeof x === 'number' ? (Math.abs(x) < 1e-3 && x !== 0 ? x.toExponential(3) : x.toFixed(4)) : x);
  console.log(`| ${r.t} | ${fmt(r.e)}${r.u} | ${fmt(r.a)}${r.u} | ${r.tol} | ${r.ok ? '✅' : '❌'} |`);
}
const fails = out.filter((r) => !r.ok);
console.log(`\n通过 ${out.length - fails.length}/${out.length}`);
process.exitCode = fails.length ? 1 : 0;
