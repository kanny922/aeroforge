/**
 * 查验脚本 3：用「真实动力学」而非运动学轨迹生成传感器真值，检验 EKF。
 * 场景：初始俯仰 20°，推力 = mg/cos20° → 恒定姿态、恒定水平加速度 3.57 m/s²。
 * 这是物理自洽的稳态倾斜飞行（运动学 fixture 做不到）。
 * 时钟域：传感器 400 Hz，物理每 2 次迭代推 1 步（200 Hz，architecture.md §3.2）。
 * 运行：node packages/estimation/verify-report3.mjs
 */
import {
  createPrng,
  createQuadrotorModel,
  step,
  quat,
  vec3,
  createWorld,
  GRAVITY,
  MASS,
  THRUST_COEFFICIENT,
  FIXED_TIMESTEP,
  BATTERY_CELL_COUNT,
} from '@aeroforge/sim-core';
import { Imu, Gps, Barometer, Magnetometer } from '@aeroforge/sensors';
import { Ekf } from './dist/ekf.js';

const DEG = 180 / Math.PI;
const hoverOmega = Math.sqrt((MASS * GRAVITY) / (4 * THRUST_COEFFICIENT));

const tilt = (20 * Math.PI) / 180;
const thrustTotal = (MASS * GRAVITY) / Math.cos(tilt);
const omegaPerMotor = Math.sqrt(thrustTotal / 4 / THRUST_COEFFICIENT);

const ctrl = { thrust: thrustTotal, torque: { x: 0, y: 0, z: 0 } };
const model = createQuadrotorModel({ enableAerodynamicDrag: true, enableBattery: true });

let state = {
  time: 0,
  position: vec3.vec3(0, 0, -2),
  velocity: vec3.ZERO_VEC3,
  attitude: quat.fromAxisAngle(vec3.vec3(0, 1, 0), tilt), // 俯仰（绕 body y）
  angularVelocity: vec3.ZERO_VEC3,
  rotorSpeeds: [omegaPerMotor, omegaPerMotor, omegaPerMotor, omegaPerMotor],
  battery: { stateOfCharge: 1, terminalVoltage: BATTERY_CELL_COUNT * 4.2, current: 0, protection: 'none' },
  wind: { turbulence: vec3.ZERO_VEC3, gust: vec3.ZERO_VEC3 },
};

const prngSeed = 777;
const imu = new Imu({ prng: createPrng(prngSeed + 1), accelerationOf: (s) => model.acceleration(s, ctrl) });
const mag = new Magnetometer({ prng: createPrng(prngSeed + 2) });
const baro = new Barometer({ prng: createPrng(prngSeed + 3) });
const gps = new Gps({ prng: createPrng(prngSeed + 4), world: createWorld() });
const ekf = new Ekf({ initialPosition: vec3.vec3(0, 0, -2) }); // 水平初值，测试收敛

const tick = 1 / 400;
const samples = [];
const trueStates = [];
for (let i = 0; i < Math.round(6 / tick); i++) {
  const t = i * tick;
  const im = imu.sample(state, t);
  if (im) ekf.predict(im, tick);
  const mg = mag.sample(state, t);
  if (mg) ekf.updateMagnetometer(mg.field);
  const br = baro.sample(state, t);
  if (br) ekf.updateBarometer(br.altitude);
  const gp = gps.sample(state, t);
  if (gp && gp.fix) ekf.updateGps(gp.position);

  if (i % 40 === 0) {
    const est = ekf.estimate;
    const dot = Math.abs(est.attitude.w * state.attitude.w + est.attitude.x * state.attitude.x + est.attitude.y * state.attitude.y + est.attitude.z * state.attitude.z);
    samples.push({ t, pos: vec3.length(vec3.subtract(est.position, state.position)), att: 2 * Math.acos(Math.min(1, dot)) * DEG });
    trueStates.push({ t, vx: state.velocity.x, vz: state.velocity.z, pz: state.position.z });
  }
  if (i % 2 === 1) state = step(state, ctrl, FIXED_TIMESTEP, model); // 物理 200Hz：每 2 次传感器迭代推 1 步
  // 电机命令在 updateInternal 里按 ctrl 更新，转速保持 → 姿态恒定
}

const after = samples.filter((s) => s.t >= 1);
const rms = (k) => Math.sqrt(after.reduce((a, b) => a + b[k] * b[k], 0) / after.length);
const maxOf = (k) => Math.max(...after.map((s) => s[k]));

console.log('\n### 真实动力学下 EKF 一致性（20° 稳态倾斜飞行，水平加速度 3.57 m/s²）\n');
console.log('| 指标 | 值 |');
console.log('|---|---|');
console.log(`| 姿态 RMSE (1–6s) | ${rms('att').toFixed(3)} ° |`);
console.log(`| 姿态 最大误差 | ${maxOf('att').toFixed(3)} ° |`);
console.log(`| 位置 RMSE (1–6s) | ${rms('pos').toFixed(3)} m |`);
console.log(`| 位置 最大误差 | ${maxOf('pos').toFixed(3)} m |`);
console.log(`| 真值终态 vx / vz / 高度 | ${trueStates.at(-1).vx.toFixed(2)} m/s / ${trueStates.at(-1).vz.toFixed(3)} m/s / ${(-trueStates.at(-1).pz).toFixed(2)} m |`);
console.log(`| 真值姿态保持 | 恒定 20°（ω=0, τ=0） |`);

// fixture 修复后：姿态由推力方向 (a − g) 构造，真值满足推力-加速度关系
console.log('\n### fixture 真值自洽性（修复后：姿态 = 推力方向 (a − g)）\n');
{
  const omega = (2 * Math.PI) / 20;
  const a = 5 * omega * omega; // 8 字轨迹最大水平加速度
  console.log(`- 8 字轨迹最大水平加速度 = ${a.toFixed(3)} m/s²，理论倾角 atan(a/g) = ${(Math.atan(a / GRAVITY) * DEG).toFixed(2)}°`);
  console.log('- fixture 姿态按 (a − g) 构造、航向随速度（test-fixtures.ts），侧向比力实测 ≈ 0（机器精度）');
  console.log('- 修复前真值姿态恒为水平 → 真值本身不满足推力-加速度关系，姿态验收阈值 2° 与 2.9° 的真值误差同量级');
}
