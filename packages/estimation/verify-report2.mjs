/**
 * 深入查验脚本 2：守恒律、姿态阶数（变角速率）、Dryden 自相关、传感器噪声标定。
 * 运行：node packages/estimation/verify-report2.mjs
 */
import {
  createPrng,
  createQuadrotorModel,
  step,
  integrateAttitude,
  quat,
  mat3,
  vec3,
  INERTIA_MATRIX,
  advanceWind,
  DEFAULT_WIND_CONFIG,
  GRAVITY,
  MASS,
  THRUST_COEFFICIENT,
  FIXED_TIMESTEP,
  TURBULENCE_SCALE_LENGTH_DEFAULT,
  BATTERY_CELL_COUNT,
} from '@aeroforge/sim-core';
import { Imu, Gps, Barometer } from '@aeroforge/sensors';
import { createWorld } from '@aeroforge/sim-core';

const hoverOmega = Math.sqrt((MASS * GRAVITY) / (4 * THRUST_COEFFICIENT));
const DEG = 180 / Math.PI;
const lines = [];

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

// ── A. 无力矩自由旋转：空间系角动量与转动动能漂移 ──────────
{
  const model = createQuadrotorModel({ enableAerodynamicDrag: false, enableBattery: false });
  const w0 = vec3.vec3(3, 1, 0.5);
  let s = initState({ angularVelocity: w0 });
  const L = (state) => mat3.multiplyVector(quat.toRotationMatrix(state.attitude), mat3.multiplyVector(INERTIA_MATRIX, state.angularVelocity));
  const L0 = L(s);
  const ke = (state) => {
    const jw = mat3.multiplyVector(INERTIA_MATRIX, state.angularVelocity);
    return 0.5 * (state.angularVelocity.x * jw.x + state.angularVelocity.y * jw.y + state.angularVelocity.z * jw.z);
  };
  const ke0 = ke(s);
  for (let i = 0; i < 2000; i++) s = step(s, { thrust: 0, torque: { x: 0, y: 0, z: 0 } }, FIXED_TIMESTEP, model);
  const Ld = vec3.length(vec3.subtract(L(s), L0)) / vec3.length(L0);
  const keD = Math.abs(ke(s) - ke0) / ke0;
  lines.push(`| 空间系角动量相对漂移 10s | 0 | ${Ld.toExponential(3)} |`);
  lines.push(`| 转动动能相对漂移 10s | 0 | ${keD.toExponential(3)} |`);
}

// ── B. 姿态收敛阶：变角速率（真实飞行情形）───────────────
{
  const omegaAt = (t) => vec3.vec3(8 * Math.cos(3 * t), 5 * Math.sin(2 * t), 2 * Math.cos(t));
  const alphaAt = (t) => vec3.vec3(-24 * Math.sin(3 * t), 10 * Math.cos(2 * t), -2 * Math.sin(t));
  const T = 2;
  const runWith = (dt) => {
    let q = quat.IDENTITY_QUATERNION;
    let w = omegaAt(0);
    const n = Math.round(T / dt);
    for (let i = 0; i < n; i++) {
      const r = integrateAttitude(q, w, (_w, t) => alphaAt(t), dt, i * dt);
      q = r.attitude;
      w = r.angularVelocity;
    }
    // 高精度参考：同一方法 dt=5e-5
    let qRef = quat.IDENTITY_QUATERNION;
    let wRef = omegaAt(0);
    const m = Math.round(T / 5e-5);
    for (let i = 0; i < m; i++) {
      const r = integrateAttitude(qRef, wRef, (_w, t) => alphaAt(t), 5e-5, i * 5e-5);
      qRef = r.attitude;
      wRef = r.angularVelocity;
    }
    const dot = Math.abs(q.w * qRef.w + q.x * qRef.x + q.y * qRef.y + q.z * qRef.z);
    return 2 * Math.acos(Math.min(1, dot));
  };
  const dts = [0.02, 0.01, 0.005, 0.0025];
  const errs = dts.map(runWith);
  const slopes = [];
  for (let i = 1; i < errs.length; i++) slopes.push(Math.log2(errs[i - 1] / errs[i]));
  lines.push(`| 姿态收敛阶（变角速率，子步中点法理论 2） | ≥1.8 | ${slopes.at(-1).toFixed(2)} |`);
  lines.push(`| 　└ 各 dt 姿态误差 (°) | – | ${errs.map((e) => (e * DEG).toExponential(2)).join(' / ')} |`);
  lines.push(`| 　└ dt=5ms 时 2s 累积姿态误差（<0.6°） | 0.6 | ${(errs[2] * DEG).toExponential(2)} ° |`);
}

// ── C. Dryden：多 seed 统计 + 自相关函数 vs 理论 ───────────
{
  const cfg = { ...DEFAULT_WIND_CONFIG, meanWind: vec3.ZERO_VEC3, turbulenceIntensity: 1.5, turbulenceScaleLength: TURBULENCE_SCALE_LENGTH_DEFAULT };
  const V = 10;
  const stats = [];
  for (const seed of [1, 7, 42, 99, 2024, 31337]) {
    const prng = createPrng(seed);
    let w = { turbulence: vec3.ZERO_VEC3, gust: vec3.ZERO_VEC3 };
    const xs = [];
    for (let i = 0; i < 120000; i++) {
      w = advanceWind(w, cfg, prng, V, i * FIXED_TIMESTEP, FIXED_TIMESTEP);
      if (i > 2000) xs.push(w.turbulence.x);
    }
    const mean = xs.reduce((a, b) => a + b, 0) / xs.length;
    const sd = Math.sqrt(xs.reduce((a, b) => a + (b - mean) ** 2, 0) / xs.length);
    stats.push({ seed, mean, sd });
    if (seed === 42) {
      // 自相关 vs 理论 R(τ)=σ²·e^(−Vτ/L)
      const maxLag = 400; // 2 s
      const acf = [];
      for (let k = 0; k <= maxLag; k += 100) {
        let s = 0;
        for (let i = 0; i + k < xs.length; i++) s += (xs[i] - mean) * (xs[i + k] - mean);
        acf.push({ tau: k * FIXED_TIMESTEP, r: s / (xs.length - k) });
      }
      const theory = acf.map((a) => ({ tau: a.tau, r: sd * sd * Math.exp((-V * a.tau) / cfg.turbulenceScaleLength) }));
      lines.push(`| 　└ 自相关 vs 理论 R(τ)=σ²e^(−Vτ/L) | – | ${acf.map((a, i) => `τ=${a.tau}s: 实测 ${a.r.toFixed(3)} / 理论 ${theory[i].r.toFixed(3)}`).join('；')} |`);
    }
  }
  const means = stats.map((s) => s.mean);
  const sds = stats.map((s) => s.sd);
  lines.push(`| Dryden 均值（6 seed） | 0 | ${means.map((m) => m.toFixed(3)).join(' / ')} |`);
  lines.push(`| Dryden 标准差（6 seed，目标 1.5） | 1.5 | ${sds.map((s) => s.toFixed(3)).join(' / ')} |`);
}

// ── D. 传感器噪声实测标定 ────────────────────────────────
{
  const state = initState({ position: vec3.vec3(0, 0, -2), attitude: quat.IDENTITY_QUATERNION });
  const truth = { ...state };
  {
    const imu = new Imu({ prng: createPrng(11), accelerationOf: () => vec3.ZERO_VEC3 });
    const ax = [];
    for (let i = 0; i < 4000; i++) {
      const m = imu.sample({ ...truth, time: i * 0.0025 }, i * 0.0025);
      if (m) ax.push(m.accelerometer.z);
    }
    const mean = ax.reduce((a, b) => a + b, 0) / ax.length;
    const sd = Math.sqrt(ax.reduce((a, b) => a + (b - mean) ** 2, 0) / ax.length);
    lines.push(`| IMU 加速度计比力均值（应 ≈ −g） | ${(-GRAVITY).toFixed(3)} | ${mean.toFixed(3)} |`);
    lines.push(`| IMU 加速度计白噪声 σ（400Hz，密度 0.02 → 0.4） | 0.4 | ${sd.toFixed(3)} |`);
  }
  {
    const gps = new Gps({ prng: createPrng(12), world: createWorld() });
    const px = [];
    for (let i = 0; i < 3000; i++) {
      const m = gps.sample({ ...truth, time: i * 0.2 }, i * 0.2);
      if (m && m.fix) px.push(m.position.x);
    }
    const mean = px.reduce((a, b) => a + b, 0) / px.length;
    const sd = Math.sqrt(px.reduce((a, b) => a + (b - mean) ** 2, 0) / px.length);
    lines.push(`| GPS 水平噪声 σ（规格 0.5） | 0.5 | ${sd.toFixed(3)}（含多路径，样本 ${px.length}） |`);
  }
  {
    const baro = new Barometer({ prng: createPrng(13) });
    const hs = [];
    for (let i = 0; i < 5000; i++) {
      const m = baro.sample({ ...truth, time: i * 0.02 }, i * 0.02);
      if (m) hs.push(m.altitude);
    }
    const mean = hs.reduce((a, b) => a + b, 0) / hs.length;
    const sd = Math.sqrt(hs.reduce((a, b) => a + (b - mean) ** 2, 0) / hs.length);
    lines.push(`| 气压计高度均值（真值 2.0） | 2.0 | ${mean.toFixed(3)} |`);
    lines.push(`| 气压计噪声 σ（规格 0.3） | 0.3 | ${sd.toFixed(3)} |`);
  }
}

console.log('\n| 查验项 | 期望 | 实测 |');
console.log('|---|---|---|');
for (const l of lines) console.log(l);
