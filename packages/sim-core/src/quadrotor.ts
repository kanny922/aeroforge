/**
 * X 型四旋翼模型（PX4 Quad-X 编号）。
 * 物理含义：M1 前右 CCW、M2 后左 CCW、M3 前左 CW、M4 后右 CW（俯视）。
 * 状态量：四个电机转速 ω_i；控制量：[T, τx, τy, τz]。
 * 关键公式（完整推导见 docs/spec.md §5.4–5.6）：
 *   T_i = k_T·ω_i²，Q_i = k_Q·ω_i²（符号随旋向）
 *   [T,τ] = A·[T_i]，A⁻¹ 显式给出；饱和按 滚转/俯仰 > 偏航 > 总推力 去饱和
 *   dω/dt = (ω_cmd − ω)/τ_m（精确离散化）
 *   阻力（本轮任务指定的二次公式，机身+桨盘分开）：
 *     F_body = −½ρ·Cd_body·A_body·|v_b|·v_b（各向同性参考面积简化）
 *     F_disk = −½ρ·Cd_disk·4A_disk·|v_bz|·v_bz·e_z（桨盘轴向）
 * 参考：Mahony 2012；Cd 取值见 constants.ts（White/Munson 教科书量级，M1 标定）。
 */

import type { Vec3 } from './math/vec3.js';
import { length, ZERO_VEC3 } from './math/vec3.js';
import { fromDiagonal } from './math/mat3.js';
import { conjugate, rotateVector } from './math/quat.js';
import {
  AIR_DENSITY_SEA_LEVEL,
  BODY_DRAG_COEFFICIENT,
  BODY_REFERENCE_AREA,
  DISK_AREA,
  DISK_DRAG_COEFFICIENT,
  INERTIA_XX,
  INERTIA_YY,
  INERTIA_ZZ,
  MASS,
  MAX_ROTOR_SPEED,
  MOTOR_OFFSET,
  MOTOR_TIME_CONSTANT,
  THRUST_COEFFICIENT,
  TORQUE_COEFFICIENT,
} from './constants.js';
import { advanceBattery, maxRotorSpeedAtVoltage } from './battery.js';
import { rotationalAcceleration, translationalAcceleration } from './rigidbody.js';
import { advanceWind, DEFAULT_WIND_CONFIG, type WindConfig } from './wind.js';
import type { Prng } from './prng.js';
import type { ControlInput, DynamicsModel, SimState } from './types.js';

export const INERTIA_MATRIX = fromDiagonal({ x: INERTIA_XX, y: INERTIA_YY, z: INERTIA_ZZ });

/** 电机位置（body，m），PX4 Quad-X 编号 */
export const MOTOR_POSITIONS: readonly Vec3[] = [
  { x: MOTOR_OFFSET, y: MOTOR_OFFSET, z: 0 },
  { x: -MOTOR_OFFSET, y: -MOTOR_OFFSET, z: 0 },
  { x: MOTOR_OFFSET, y: -MOTOR_OFFSET, z: 0 },
  { x: -MOTOR_OFFSET, y: MOTOR_OFFSET, z: 0 },
];

/** 旋向符号：+1 = CCW（产生 +τz），−1 = CW */
export const MOTOR_SPIN_DIRECTION: readonly [number, number, number, number] = [1, 1, -1, -1];

export type RotorTuple = readonly [number, number, number, number];

/** A⁻¹：从 [T,τx,τy,τz] 求四个电机推力（未裁剪） */
export function allocateThrusts(control: ControlInput): RotorTuple {
  const thrust = Math.max(0, control.thrust);
  const invD = 1 / MOTOR_OFFSET;
  const invC = THRUST_COEFFICIENT / TORQUE_COEFFICIENT;
  const rollTerm = control.torque.x * invD;
  const pitchTerm = control.torque.y * invD;
  const yawTerm = control.torque.z * invC;
  return [
    0.25 * (thrust - rollTerm + pitchTerm + yawTerm),
    0.25 * (thrust + rollTerm - pitchTerm + yawTerm),
    0.25 * (thrust + rollTerm + pitchTerm - yawTerm),
    0.25 * (thrust - rollTerm - pitchTerm - yawTerm),
  ];
}

/** A：从四个电机推力合成 [T,τx,τy,τz]（混控往返测试用） */
export function mixThrusts(thrusts: RotorTuple): ControlInput {
  const [t1, t2, t3, t4] = thrusts;
  return {
    thrust: t1 + t2 + t3 + t4,
    torque: {
      x: MOTOR_OFFSET * (-t1 + t2 + t3 - t4),
      y: MOTOR_OFFSET * (t1 - t2 + t3 - t4),
      z: (TORQUE_COEFFICIENT / THRUST_COEFFICIENT) * (t1 + t2 - t3 - t4),
    },
  };
}

function fits(thrusts: RotorTuple, maxThrust: number): boolean {
  return thrusts.every((t) => t >= 0 && t <= maxThrust);
}

/** 二分求最大可行缩放（前提：s=0 可行，可行集为含 0 的区间） */
function maxFeasibleScale(
  makeControl: (scale: number) => ControlInput,
  maxThrust: number,
): number {
  let lo = 0;
  let hi = 1;
  for (let i = 0; i < 24; i++) {
    const mid = (lo + hi) / 2;
    if (fits(allocateThrusts(makeControl(mid)), maxThrust)) lo = mid;
    else hi = mid;
  }
  return lo;
}

/** 去饱和：优先保滚转/俯仰，其次偏航，最后总推力（PX4 mixer 语义） */
export function desaturate(control: ControlInput, maxThrust: number): RotorTuple {
  const direct = allocateThrusts(control);
  if (fits(direct, maxThrust)) return direct;
  const { x: roll, y: pitch } = control.torque;
  const noYaw: ControlInput = { thrust: control.thrust, torque: { x: roll, y: pitch, z: 0 } };
  if (fits(allocateThrusts(noYaw), maxThrust)) {
    const scale = maxFeasibleScale(
      (s) => ({ thrust: control.thrust, torque: { x: roll, y: pitch, z: control.torque.z * s } }),
      maxThrust,
    );
    return allocateThrusts({ thrust: control.thrust, torque: { x: roll, y: pitch, z: control.torque.z * scale } });
  }
  /**
   * 力矩与总推力一起等比缩放到可行域（PX4 mixer 的全局 scale 语义）。
   * 不可改为"保力矩、弃推力"：零推力纯力矩指令对四旋翼恒不可行
   * （0.25·(0 ∓ τ/d) 必有负电机推力），二分只能收敛到 s≈0，
   * 结果是满油门指令下四桨全停转、机体自由落体（实测串级在 δθ≈20°
   * 力矩饱和时 8s 内掉高 −111m），姿态误差越大反而越推不动，正反馈炸机。
   * 等比缩放保持指令方向，且满足 T ≥ (|τx|+|τy|)/d 的可行性下界。
   */
  const scale = maxFeasibleScale(
    (s) => ({
      thrust: Math.max(0, control.thrust) * s,
      torque: { x: roll * s, y: pitch * s, z: 0 },
    }),
    maxThrust,
  );
  return allocateThrusts({
    thrust: Math.max(0, control.thrust) * scale,
    torque: { x: roll * scale, y: pitch * scale, z: 0 },
  });
}

/** 反解 ω_cmd = √(T_i/k_T)，含饱和与负值裁剪 */
export function rotorSpeedCommands(control: ControlInput, maxRotorSpeed: number): RotorTuple {
  const maxThrust = THRUST_COEFFICIENT * maxRotorSpeed * maxRotorSpeed;
  const thrusts = desaturate(control, maxThrust);
  return [
    Math.sqrt(thrusts[0] / THRUST_COEFFICIENT),
    Math.sqrt(thrusts[1] / THRUST_COEFFICIENT),
    Math.sqrt(thrusts[2] / THRUST_COEFFICIENT),
    Math.sqrt(thrusts[3] / THRUST_COEFFICIENT),
  ];
}

/** 电机一阶惯性精确离散化：ω' = ω_cmd + (ω − ω_cmd)·e^(−dt/τ_m) */
export function advanceMotors(speeds: RotorTuple, commands: RotorTuple, dt: number): RotorTuple {
  const decay = Math.exp(-dt / MOTOR_TIME_CONSTANT);
  const stepOne = (i: number): number => commands[i]! + (speeds[i]! - commands[i]!) * decay;
  return [stepOne(0), stepOne(1), stepOne(2), stepOne(3)];
}

export function thrustsFromRotorSpeeds(speeds: RotorTuple): RotorTuple {
  return [
    THRUST_COEFFICIENT * speeds[0] * speeds[0],
    THRUST_COEFFICIENT * speeds[1] * speeds[1],
    THRUST_COEFFICIENT * speeds[2] * speeds[2],
    THRUST_COEFFICIENT * speeds[3] * speeds[3],
  ];
}

/** 二次气动阻力：机身各向同性 + 桨盘轴向，返回机体系力 */
export function aerodynamicDrag(
  state: SimState,
  meanWind: Vec3,
  airDensity: number,
): Vec3 {
  const windTotal = {
    x: meanWind.x + state.wind.turbulence.x + state.wind.gust.x,
    y: meanWind.y + state.wind.turbulence.y + state.wind.gust.y,
    z: meanWind.z + state.wind.turbulence.z + state.wind.gust.z,
  };
  const airVelocityNed = {
    x: state.velocity.x - windTotal.x,
    y: state.velocity.y - windTotal.y,
    z: state.velocity.z - windTotal.z,
  };
  const vBody = rotateVector(conjugate(state.attitude), airVelocityNed);
  const speed = length(vBody);
  const bodyFactor = -0.5 * airDensity * BODY_DRAG_COEFFICIENT * BODY_REFERENCE_AREA * speed;
  const diskFactor = -0.5 * airDensity * DISK_DRAG_COEFFICIENT * 4 * DISK_AREA * Math.abs(vBody.z);
  return {
    x: bodyFactor * vBody.x,
    y: bodyFactor * vBody.y,
    z: bodyFactor * vBody.z + diskFactor * vBody.z,
  };
}

export interface QuadrotorOptions {
  readonly enableAerodynamicDrag?: boolean;
  readonly enableBattery?: boolean;
  readonly airDensity?: number;
  /** 风场配置（任务注入）；缺省无风 */
  readonly windConfig?: WindConfig;
  /** 湍流随机源（宪法第 3 条：注入，禁用 Math.random） */
  readonly prng?: Prng;
}

/** 装配四旋翼 DynamicsModel（供 integrator.step 使用） */
export function createQuadrotorModel(options: QuadrotorOptions = {}): DynamicsModel {
  const dragEnabled = options.enableAerodynamicDrag ?? true;
  const batteryEnabled = options.enableBattery ?? true;
  const airDensity = options.airDensity ?? AIR_DENSITY_SEA_LEVEL;
  const prng = options.prng;
  // 运行时热更新风场：holder 可变，config 按 patch 合并（前端风滑块入口）。
  // enabled 保持构造期语义：未注入 windConfig 时 updateInternal 不推进湍流滤波器
  // （即使有 prng，与改前行为逐位一致）；setWindConfig 后启用。
  const wind = {
    config: { ...DEFAULT_WIND_CONFIG, ...(options.windConfig ?? {}) },
    enabled: options.windConfig !== undefined,
  };
  return {
    setWindConfig(patch) {
      wind.config = { ...wind.config, ...patch };
      wind.enabled = true;
    },
    acceleration(state) {
      const thrusts = thrustsFromRotorSpeeds(state.rotorSpeeds);
      const totalThrust = thrusts[0] + thrusts[1] + thrusts[2] + thrusts[3];
      const drag = dragEnabled ? aerodynamicDrag(state, wind.config.meanWind, airDensity) : ZERO_VEC3;
      const bodyForce: Vec3 = { x: drag.x, y: drag.y, z: -totalThrust + drag.z };
      return translationalAcceleration(MASS, state.attitude, bodyForce);
    },
    angularAcceleration(state) {
      const torque = mixThrusts(thrustsFromRotorSpeeds(state.rotorSpeeds)).torque;
      return rotationalAcceleration(INERTIA_MATRIX, state.angularVelocity, torque);
    },
    updateInternal(state, control, dt) {
      const maxSpeed = maxRotorSpeedAtVoltage(state.battery.terminalVoltage, MAX_ROTOR_SPEED);
      const commands = rotorSpeedCommands(control, maxSpeed);
      const rotorSpeeds = advanceMotors(state.rotorSpeeds, commands, dt);
      const thrusts = thrustsFromRotorSpeeds(rotorSpeeds);
      const totalThrust = thrusts[0] + thrusts[1] + thrusts[2] + thrusts[3];
      const battery = batteryEnabled
        ? advanceBattery(state.battery, totalThrust, dt, airDensity)
        : state.battery;
      const windState =
        wind.enabled && prng
          ? advanceWind(state.wind, wind.config, prng, length(state.velocity), state.time, dt)
          : state.wind;
      return { rotorSpeeds, battery, wind: windState };
    },
  };
}