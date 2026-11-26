/**
 * LQR 控制器（悬停点线性化 + 离散 Riccati，对比用）。
 * 物理含义：状态 x = [δp, δv, δθ, δω, ∫δp]（15 维，δθ 为姿态误差旋转向量），
 * 输入 u = [δT, τx, τy, τz]（δT = T − mg），线性化平衡点 = 悬停。
 * 关键公式（连续）：δṗ = δv；δv̇x = −g·δθy，δv̇y = +g·δθx，δv̇z = −δT/m（b3 ≈ (θ,−φ,1)）；
 *   δθ̇ = δω；δω̇ = J⁻¹τ。离散化 A_d = e^{A·dt}（级数），B_d = Σ Aᵏdtᵏ⁺¹/(k+1)!·B；
 *   离散代数 Riccati 迭代 P ← Q + AᵀPA − AᵀPB(R+BᵀPB)⁻¹BᵀPA 至收敛；
 *   K = (R+BᵀPB)⁻¹BᵀPA，u = −K·x + 平衡前馈（T_ff = m(|g−a_ref|−g)）。
 * 数值细节：A_d 特征值在单位圆上（纯积分器），整矩阵值迭代收敛速率 ≈0.999
 * （~10⁵ 次才到 1e-11）；但 A/B/Q/R 按轴块对角（见 RICCATI_BLOCKS），
 * DARE 等价于 4 个 ≤5×5 独立小块求解，每块 ~2×10⁴ 次迭代仅毫秒级。
 * 局限（文档如实说明）：线性化仅在小角度有效，大角度机动性能低于 cascade/SE3；
 * 位置积分项补偿常值扰（风），消除稳态误差。
 * 闭环实测（EKF + GPS 5Hz σ_xy=0.5m）：悬停线性化 LQR 发散（8s 坠 100m+）。
 * 机理链：位置误差→力矩直接耦合（k_p_τ≈2.8 N·m/m）把 GPS 位置噪声变成力矩踢
 * （0.85 N·m×0.2s÷J=5.9 rad/s/次），5Hz 踢泵浦姿态环致速率环饱和→翻滚；软权重
 * （k_p_τ 降至 0.076）下机体改为追逐估计噪声（估计每 0.2s 挪 ±0.3m，车辆朝幻影误差
 * 加速，2s 横飞 2 m/s）仍翻滚。输出低通/误差低通/误差限幅均无效（滞后或削弱阻尼）。
 * cascade/SE3 以层级带宽分离 + 中间限幅存活。真值旁路下本控制器悬停完美（T=mg 恒定）。
 * 参考：Kwakernaak & Sivan《Linear Optimal Control Systems》；Sola 2017（旋转向量误差）。
 */

import type { ControlInput, Vec3 } from '@aeroforge/sim-core';
import { quat, vec3 } from '@aeroforge/sim-core';
import { attitudeErrorVector, clampComponents, desiredAttitude, GRAVITY_NED } from './attitude-utils.js';
import {
  add,
  frobeniusNorm,
  get,
  identity,
  inverse,
  matrix,
  multiply,
  set,
  subtract,
  transpose,
  type Matrix,
} from './matrix.js';
import { DEFAULT_LQR_WEIGHTS, type LqrWeights } from './params.js';
import type { Controller, ReferenceState, VehicleState } from './types.js';

const STATE_SIZE = 15;
const INPUT_SIZE = 4;
/** EKF 外部加速度补偿限幅，m/s²（净加速度，不含重力；与力矩链可实现倾角一致） */
const MAX_EXPECTED_ACCELERATION = 5;

/** 悬停点线性化连续系统 (A, B) */
export function buildLinearizedSystem(mass: number, inertia: Vec3): { a: Matrix; b: Matrix } {
  const a = matrix(STATE_SIZE, STATE_SIZE);
  const b = matrix(STATE_SIZE, INPUT_SIZE);
  const g = GRAVITY_NED.z;
  for (let axis = 0; axis < 3; axis++) {
    set(a, axis, 3 + axis, 1); // δṗ = δv
    set(a, 6 + axis, 9 + axis, 1); // δθ̇ = δω
    set(a, 12 + axis, axis, 1); // (∫δp)' = δp
  }
  set(a, 3, 7, -g); // δv̇x = −g·δθy
  set(a, 4, 6, g); // δv̇y = +g·δθx
  set(b, 5, 0, -1 / mass); // δv̇z = −δT/m
  set(b, 9, 1, 1 / inertia.x);
  set(b, 10, 2, 1 / inertia.y);
  set(b, 11, 3, 1 / inertia.z);
  return { a, b };
}

/** 矩阵指数级数离散化（A·dt 谱半径小，25 项收敛到机器精度） */
export function discretize(a: Matrix, b: Matrix, dt: number): { discreteA: Matrix; discreteB: Matrix } {
  const identityMatrix = identity(STATE_SIZE);
  const scaledA = a;
  let power = identityMatrix;
  let series = identityMatrix;
  let integral = identityMatrix;
  let factorial = 1;
  for (let k = 1; k <= 25; k++) {
    factorial *= k;
    power = multiply(power, scaledA);
    const term = { rows: power.rows, cols: power.cols, data: new Float64Array(power.data.map((v) => v * (dt ** k) / factorial)) };
    series = add(series, term);
    const integralTerm = { rows: power.rows, cols: power.cols, data: new Float64Array(power.data.map((v) => v * (dt ** (k + 1)) / (factorial * (k + 1)))) };
    integral = add(integral, integralTerm);
  }
  const discreteB = multiply({ rows: integral.rows, cols: integral.cols, data: new Float64Array(integral.data.map((v) => v * dt)) }, b);
  return { discreteA: series, discreteB };
}

/**
 * 状态块划分：线性化系统按轴完全解耦（δv̇x↔θy、δv̇y↔θx 仅同轴耦合，Q/R 对角），
 * DARE 因此分解为 4 个独立小块求解（整矩阵值迭代在单位圆特征值下收敛过慢）。
 * 块 = 状态下标 + 输入下标：
 *   x 轴 {px,vx,θy,ωy,∫px} ← τy；y 轴 {py,vy,θx,ωx,∫py} ← τx；
 *   z 轴 {pz,vz,∫pz} ← δT；偏航 {ψ,ωz} ← τz。
 */
const RICCATI_BLOCKS: readonly { stateIndices: readonly number[]; inputIndices: readonly number[] }[] = [
  { stateIndices: [0, 3, 7, 10, 12], inputIndices: [2] },
  { stateIndices: [1, 4, 6, 9, 13], inputIndices: [1] },
  { stateIndices: [2, 5, 14], inputIndices: [0] },
  { stateIndices: [8, 11], inputIndices: [3] },
];

function extractSubmatrix(source: Matrix, rows: readonly number[], cols: readonly number[]): Matrix {
  const result = matrix(rows.length, cols.length);
  rows.forEach((row, i) => cols.forEach((col, j) => set(result, i, j, get(source, row, col))));
  return result;
}

/** 小块 DARE 值迭代（单输入块 R+BᵀPB 退化为标量）；50k 次上限为数值保护 */
function solveSmallRiccati(discreteA: Matrix, discreteB: Matrix, q: Matrix, r: Matrix): Matrix {
  const aTranspose = transpose(discreteA);
  const bTranspose = transpose(discreteB);
  let p = q;
  for (let iteration = 0; iteration < 50000; iteration++) {
    const pB = multiply(p, discreteB);
    const gainCore = inverse(add(r, multiply(bTranspose, pB)));
    const correction = multiply(multiply(multiply(aTranspose, pB), gainCore), multiply(bTranspose, multiply(p, discreteA)));
    const next = add(add(q, multiply(aTranspose, multiply(p, discreteA))), { rows: correction.rows, cols: correction.cols, data: new Float64Array(correction.data.map((v) => -v)) });
    if (frobeniusNorm(subtract(next, p)) < 1e-11) return next;
    p = next;
  }
  throw new Error('solveSmallRiccati：迭代未收敛');
}

/** 离散代数 Riccati：按轴块分解为独立小块求解后拼装（A/B/Q/R 块对角） */
export function solveDiscreteRiccati(discreteA: Matrix, discreteB: Matrix, q: Matrix, r: Matrix): Matrix {
  const p = matrix(STATE_SIZE, STATE_SIZE);
  for (const block of RICCATI_BLOCKS) {
    const small = solveSmallRiccati(
      extractSubmatrix(discreteA, block.stateIndices, block.stateIndices),
      extractSubmatrix(discreteB, block.stateIndices, block.inputIndices),
      extractSubmatrix(q, block.stateIndices, block.stateIndices),
      extractSubmatrix(r, block.inputIndices, block.inputIndices),
    );
    block.stateIndices.forEach((row, i) =>
      block.stateIndices.forEach((col, j) => set(p, row, col, get(small, i, j))),
    );
  }
  return p;
}

/** 由权重构造 Q / R 对角矩阵 */
export function buildCostMatrices(weights: LqrWeights): { q: Matrix; r: Matrix } {
  const q = matrix(STATE_SIZE, STATE_SIZE);
  const r = matrix(INPUT_SIZE, INPUT_SIZE);
  const qDiagonal = [
    weights.position, weights.position, weights.position,
    weights.velocity, weights.velocity, weights.velocity,
    weights.attitude, weights.attitude, weights.attitude,
    weights.rate, weights.rate, weights.rate,
    weights.positionIntegral, weights.positionIntegral, weights.positionIntegral,
  ];
  qDiagonal.forEach((value, i) => set(q, i, i, value));
  set(r, 0, 0, weights.thrust);
  set(r, 1, 1, weights.torque);
  set(r, 2, 2, weights.torque);
  set(r, 3, 3, weights.torque);
  return { q, r };
}

export class LqrController implements Controller {
  private readonly feedbackGain: Matrix;
  private readonly mass: number;
  private positionIntegral: Vec3 = vec3.ZERO_VEC3;
  private readonly maxTorque: number;
  private readonly thrustMin: number;
  private readonly thrustMax: number;
  private commandedAcceleration: Vec3 = vec3.ZERO_VEC3;

  constructor(
    options: { weights?: LqrWeights; dt?: number; mass?: number; inertia?: Vec3; maxTorque?: number } = {},
  ) {
    const weights = options.weights ?? DEFAULT_LQR_WEIGHTS;
    const dt = options.dt ?? 0.005;
    this.mass = options.mass ?? 1.5;
    const inertia = options.inertia ?? { x: 0.029125, y: 0.029125, z: 0.055225 };
    this.maxTorque = options.maxTorque ?? 1.5;
    const hover = this.mass * GRAVITY_NED.z;
    this.thrustMin = 0.2 * hover;
    this.thrustMax = 2.8 * hover;
    const { a, b } = buildLinearizedSystem(this.mass, inertia);
    const { discreteA, discreteB } = discretize(a, b, dt);
    const { q, r } = buildCostMatrices(weights);
    const p = solveDiscreteRiccati(discreteA, discreteB, q, r);
    this.feedbackGain = multiply(inverse(add(r, multiply(multiply(transpose(discreteB), p), discreteB))), multiply(multiply(transpose(discreteB), p), discreteA));
  }

  update(vehicle: VehicleState, reference: ReferenceState, dt: number): ControlInput {
    const positionError = vec3.subtract(vehicle.position, reference.position);
    const velocityError = vec3.subtract(vehicle.velocity, reference.velocity);
    const referenceAttitude = desiredAttitude(reference.acceleration, reference.yaw);
    const attitudeError = attitudeErrorVector(referenceAttitude, vehicle.attitude);
    // 参考角速率：仅偏航角速率前馈（body 系）
    const referenceRate = quat.rotateVector(quat.conjugate(vehicle.attitude), vec3.vec3(0, 0, reference.yawRate));
    const rateError = vec3.subtract(vehicle.angularVelocity, referenceRate);
    this.positionIntegral = clampComponents(vec3.add(this.positionIntegral, vec3.scale(positionError, dt)), 2);
    const state = [
      positionError.x, positionError.y, positionError.z,
      velocityError.x, velocityError.y, velocityError.z,
      attitudeError.x, attitudeError.y, attitudeError.z,
      rateError.x, rateError.y, rateError.z,
      this.positionIntegral.x, this.positionIntegral.y, this.positionIntegral.z,
    ];
    let thrustDelta = 0;
    let torqueX = 0;
    let torqueY = 0;
    let torqueZ = 0;
    for (let row = 0; row < INPUT_SIZE; row++) {
      let sum = 0;
      for (let col = 0; col < STATE_SIZE; col++) sum += get(this.feedbackGain, row, col) * state[col]!;
      if (row === 0) thrustDelta = -sum;
      else if (row === 1) torqueX = -sum;
      else if (row === 2) torqueY = -sum;
      else torqueZ = -sum;
    }
    // 平衡前馈：跟随参考加速度所需的推力增量（m(|g−a_ref|−g)）
    const required = vec3.subtract(GRAVITY_NED, reference.acceleration);
    const feedforwardThrust = this.mass * (vec3.length(required) - GRAVITY_NED.z);
    const hover = this.mass * GRAVITY_NED.z;
    const thrust = Math.max(this.thrustMin, Math.min(this.thrustMax, hover + thrustDelta + feedforwardThrust));
    // EKF 外部加速度补偿必须反映实际施加（已限幅）的推力：线性化模型期望净加速度
    // δv̇ = [−g·δθy, +g·δθx, −δT/m]。若用未限幅 thrustDelta（发散时可达数百 N），
    // 期望加速度可达 ±485 m/s²，EKF 速度传播被灌爆、innovation gate 拒收 GPS，
    // 估计器随之发散形成正反馈（实测：T 钉在 2.8×悬停、z 8s 冲 104m 的根因）。
    this.commandedAcceleration = clampComponents(
      vec3.vec3(
        reference.acceleration.x - GRAVITY_NED.z * attitudeError.y,
        reference.acceleration.y + GRAVITY_NED.z * attitudeError.x,
        reference.acceleration.z - (thrust - hover) / this.mass,
      ),
      MAX_EXPECTED_ACCELERATION,
    );
    const torque = clampComponents(vec3.vec3(torqueX, torqueY, torqueZ), this.maxTorque);
    return { thrust, torque };
  }

  get lastCommandedAcceleration(): Vec3 {
    return this.commandedAcceleration;
  }

  reset(): void {
    this.positionIntegral = vec3.ZERO_VEC3;
  }
}
