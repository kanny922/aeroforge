/**
 * 风场模型：稳态风 + Dryden 湍流 + 1−cos 阵风叠加（NED，m/s）。
 * 物理含义：Dryden 功率谱 Φ_u(ω) = σ_u²·(2L_u/πV) / (1+(L_u·ω/V)²)
 * 用一阶成形滤波器（OU 过程）实现，精确离散化：
 *   a = e^(−dt·V/L)，b = σ·√(1−a²)，x_{k+1} = a·x_k + b·ξ_k，ξ~N(0,1)
 * 该离散化平稳方差恰为 σ²、自相关时间 L/V，与目标谱一致（单边角频率约定）。
 * 三轴独立同强度（MVP 各向同性简化；MIL-F-8785C 低空 σw 差异留待标定）。
 * 状态量：WindState（湍流滤波器状态 + 阵风）；随机性全部来自注入 Prng（宪法第 3 条）。
 * 参考：MIL-F-8785C；docs/spec.md 第 6 章。
 */

import type { Vec3 } from './math/vec3.js';
import { ZERO_VEC3 } from './math/vec3.js';
import {
  DRYDEN_MIN_AIRSPEED,
  TURBULENCE_INTENSITY_DEFAULT,
  TURBULENCE_SCALE_LENGTH_DEFAULT,
} from './constants.js';
import type { Prng } from './prng.js';
import type { WindState, WindConfig } from './types.js';

// WindConfig 定义已移至 types.ts（避免 types ⇄ wind 循环导入），此处重导出保持模块对外面不变
export type { WindConfig } from './types.js';

export const DEFAULT_WIND_CONFIG: WindConfig = {
  meanWind: ZERO_VEC3,
  turbulenceIntensity: TURBULENCE_INTENSITY_DEFAULT,
  turbulenceScaleLength: TURBULENCE_SCALE_LENGTH_DEFAULT,
  gustAmplitude: 0,
  gustDuration: 2,
  gustStartTime: 0,
  gustDirection: { x: 1, y: 0, z: 0 },
};

/** 1−cos 阵风：g(t) = A/2·(1−cos(2π(t−t0)/T))，窗口外为零 */
export function gustAt(config: WindConfig, time: number): Vec3 {
  const elapsed = time - config.gustStartTime;
  if (config.gustAmplitude === 0 || elapsed < 0 || elapsed > config.gustDuration) {
    return ZERO_VEC3;
  }
  const magnitude =
    (config.gustAmplitude / 2) * (1 - Math.cos((2 * Math.PI * elapsed) / config.gustDuration));
  return {
    x: magnitude * config.gustDirection.x,
    y: magnitude * config.gustDirection.y,
    z: magnitude * config.gustDirection.z,
  };
}

/**
 * 推进风场一步（纯函数，Prng 注入）。
 * airspeed 为空速估计 m/s；悬停时钳到 DRYDEN_MIN_AIRSPEED 避免滤波器冻结。
 * time 为步末仿真时刻（阵风按绝对时间求值，保证与步长序列无关）。
 */
export function advanceWind(
  wind: WindState,
  config: WindConfig,
  prng: Prng,
  airspeed: number,
  time: number,
  dt: number,
): WindState {
  const effectiveAirspeed = Math.max(airspeed, DRYDEN_MIN_AIRSPEED);
  const decay = Math.exp((-dt * effectiveAirspeed) / config.turbulenceScaleLength);
  const drive = config.turbulenceIntensity * Math.sqrt(1 - decay * decay);
  return {
    turbulence: {
      x: decay * wind.turbulence.x + drive * prng.gaussian(),
      y: decay * wind.turbulence.y + drive * prng.gaussian(),
      z: decay * wind.turbulence.z + drive * prng.gaussian(),
    },
    gust: gustAt(config, time),
  };
}

/** 某时刻的总风速（稳态 + 湍流 + 阵风），NED，m/s */
export function totalWind(wind: WindState, config: WindConfig): Vec3 {
  return {
    x: config.meanWind.x + wind.turbulence.x + wind.gust.x,
    y: config.meanWind.y + wind.turbulence.y + wind.gust.y,
    z: config.meanWind.z + wind.turbulence.z + wind.gust.z,
  };
}