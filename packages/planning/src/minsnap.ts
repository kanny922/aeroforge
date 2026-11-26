/**
 * Minimum-snap 多项式轨迹（7 阶分段，段间 C0–C4 连续）。
 * 物理含义：给定 NED 航点序列与速度/加速度上限，求分段多项式位置轨迹 p(t)
 * 使 ∫(p⁗)² dt 最小（snap 能量最小 → 推力变化最平滑），每段 8 个单基系数
 * (t/T)⁰..(t/T)⁷；内部航点处位置/速度/加速度/jerk/snap 连续，端点 v=a=0。
 * 等式约束 A·c = b 在 Knot 时刻逐阶求导形成。P 为 snap 的 Gram 矩阵：
 *   ∫₀^T (p⁗)² dt 的 (i,j) 元 = fall(i,4)·fall(j,4)·T^{i+j−7}/(i+j−7) ÷ T^{i+j}
 *   = fall(i,4)·fall(j,4)/((i+j−7)·T⁷)（i,j≥4，否则 0）。
 * 求解：A 满秩（6M 行），ker A 维数 2M。KKT 直接 LU 条件数 ≈ 2.5e13（P/A 块
 * 混合标度），实测对称航点解镜像差达 2e-2；改用零空间消元：增广矩阵 RREF 求
 * 特解 xp 与 ker A 基 N，约化 H = NᵀPN（2M×2M 正定，P 在 ker A 上正定已证：
 * ker A ∩ ker P = {0}，ker P 为 ≤3 次多项式空间），解 Hz = −NᵀP·xp，c = xp + Nz。
 * 实测对称航点镜像差 < 1e-12，约束残差 < 1e-12。三轴共用 A/P，各轴独立消元。
 * 时间分配：梯形速度启发式 T = d/vMax + vMax/aMax（短段 T = 2√(d/aMax)）。
 * 参考：Mellinger & Kumar 2011；Richter, Bry & Roy 2016。
 */

import { vec3, type Vec3 } from '@aeroforge/sim-core';
import { luFactor, luSolve } from './linear-solve.js';

const ORDER = 7;
const COEFFICIENTS = ORDER + 1;

export interface MinSnapOptions {
  /** 梯形速度启发式巡航速度，m/s，默认 2 */
  readonly velocityMax?: number;
  /** 加速/减速段加速度，m/s²，默认 3 */
  readonly accelerationMax?: number;
  /** 单段最短时长，s，默认 0.5 */
  readonly minSegmentTime?: number;
}

export interface TrajectoryEvaluation {
  readonly position: Vec3;
  readonly velocity: Vec3;
  readonly acceleration: Vec3;
  readonly jerk: Vec3;
}

export interface MinSnapTrajectory {
  /** 总时长，s */
  readonly duration: number;
  readonly segmentTimes: readonly number[];
  evaluate(time: number): TrajectoryEvaluation;
}

/** 下降阶乘 k(k−1)⋯(k−d+1)，k<d 时 0 */
function fallingFactorial(k: number, d: number): number {
  if (k < d) return 0;
  let value = 1;
  for (let i = 0; i < d; i++) value *= k - i;
  return value;
}

/** 梯形速度启发式时间分配 */
function allocateSegmentTimes(waypoints: readonly Vec3[], velocityMax: number, accelerationMax: number, minSegmentTime: number): number[] {
  const times: number[] = [];
  for (let i = 0; i + 1 < waypoints.length; i++) {
    const distance = vec3.length(vec3.subtract(waypoints[i + 1]!, waypoints[i]!));
    const critical = (velocityMax * velocityMax) / accelerationMax;
    const time = distance <= critical ? 2 * Math.sqrt(Math.max(0, distance) / accelerationMax) : distance / velocityMax + velocityMax / accelerationMax;
    times.push(Math.max(minSegmentTime, time));
  }
  return times;
}

/** 在约束行上填入某段某时刻的 d 阶导数系数（乘 sign）；k<d 项为 0 */
function fillDerivativeRow(row: Float64Array, segment: number, time: number, duration: number, derivative: number, sign: number): void {
  const base = segment * COEFFICIENTS;
  for (let k = derivative; k <= ORDER; k++) {
    row[base + k] = sign * (fallingFactorial(k, derivative) * Math.pow(time, k - derivative)) / Math.pow(duration, k);
  }
}

/** 等式约束矩阵 A（6M 行 × 8M 列；结构与航点值无关，三轴共用） */
function buildConstraintMatrix(segmentCount: number, segmentTimes: readonly number[]): Float64Array {
  const rows = 6 * segmentCount;
  const columns = COEFFICIENTS * segmentCount;
  const a = new Float64Array(rows * columns);
  let row = 0;
  const putRow = (write: (r: Float64Array) => void): void => {
    const r = new Float64Array(columns);
    write(r);
    a.set(r, row * columns);
    row++;
  };
  const endTime = (segment: number): number => segmentTimes[segment]!;
  putRow((r) => fillDerivativeRow(r, 0, 0, endTime(0), 0, 1)); // 起点位置
  putRow((r) => fillDerivativeRow(r, 0, 0, endTime(0), 1, 1)); // 起点速度
  putRow((r) => fillDerivativeRow(r, 0, 0, endTime(0), 2, 1)); // 起点加速度
  for (let knot = 1; knot < segmentCount; knot++) {
    const previous = knot - 1;
    putRow((r) => fillDerivativeRow(r, previous, endTime(previous), endTime(previous), 0, 1)); // 航点位置
    for (let derivative = 0; derivative <= 4; derivative++) {
      putRow((r) => {
        fillDerivativeRow(r, previous, endTime(previous), endTime(previous), derivative, 1);
        fillDerivativeRow(r, knot, 0, endTime(knot), derivative, -1);
      }); // C0–C4 连续
    }
  }
  const last = segmentCount - 1;
  putRow((r) => fillDerivativeRow(r, last, endTime(last), endTime(last), 0, 1)); // 终点位置
  putRow((r) => fillDerivativeRow(r, last, endTime(last), endTime(last), 1, 1)); // 终点速度
  putRow((r) => fillDerivativeRow(r, last, endTime(last), endTime(last), 2, 1)); // 终点加速度
  return a;
}

/** snap 能量 Gram 矩阵 P（块对角，每段 8×8；T⁻⁷ 因子，见文件头推导） */
function buildGramMatrix(segmentCount: number, segmentTimes: readonly number[]): Float64Array {
  const size = COEFFICIENTS * segmentCount;
  const p = new Float64Array(size * size);
  for (let segment = 0; segment < segmentCount; segment++) {
    const duration = segmentTimes[segment]!;
    const base = segment * COEFFICIENTS;
    for (let i = 4; i <= ORDER; i++) {
      for (let j = 4; j <= ORDER; j++) {
        const row = base + i;
        const col = base + j;
        p[row * size + col] =
          (fallingFactorial(i, 4) * fallingFactorial(j, 4)) / ((i + j - 7) * Math.pow(duration, 7));
      }
    }
  }
  return p;
}

/**
 * 增广矩阵 [A|b] 的部分主元消元（RREF，右端项同步变换）。
 * 返回主元列（= rank）与自由列；主元绝对值 < 1e-12 视为秩亏。
 */
function rrefAugmented(augmented: Float64Array, rows: number, columns: number): { pivotCols: number[]; freeCols: number[] } {
  const pivotCols: number[] = [];
  let pivotRow = 0;
  for (let column = 0; column < columns - 1 && pivotRow < rows; column++) {
    let best = pivotRow;
    for (let r = pivotRow + 1; r < rows; r++) {
      if (Math.abs(augmented[r * columns + column]!) > Math.abs(augmented[best * columns + column]!)) best = r;
    }
    if (Math.abs(augmented[best * columns + column]!) < 1e-12) continue;
    if (best !== pivotRow) {
      for (let c = column; c < columns; c++) {
        const swap = augmented[pivotRow * columns + c]!;
        augmented[pivotRow * columns + c] = augmented[best * columns + c]!;
        augmented[best * columns + c] = swap;
      }
    }
    const pivot = augmented[pivotRow * columns + column]!;
    for (let c = column; c < columns; c++) augmented[pivotRow * columns + c] = augmented[pivotRow * columns + c]! / pivot;
    for (let r = 0; r < rows; r++) {
      if (r === pivotRow) continue;
      const factor = augmented[r * columns + column]!;
      if (factor === 0) continue;
      for (let c = column; c < columns; c++) {
        augmented[r * columns + c] = augmented[r * columns + c]! - factor * augmented[pivotRow * columns + c]!;
      }
    }
    pivotCols.push(column);
    pivotRow++;
  }
  const pivotSet = new Set(pivotCols);
  const freeCols: number[] = [];
  for (let c = 0; c < columns - 1; c++) if (!pivotSet.has(c)) freeCols.push(c);
  return { pivotCols, freeCols };
}

/**
 * 零空间法解 QP：min cᵀPc s.t. A·c = b（P 在 ker A 上正定）。
 * 特解 xp（自由变量取 0）+ 零空间基 N → 约化 2M×2M 系统 H·z = −NᵀP·xp。
 */
function solveNullspace(
  gram: Float64Array,
  constraints: Float64Array,
  rhs: Float64Array,
  variableCount: number,
  constraintCount: number,
): Float64Array {
  const augmented = new Float64Array(constraintCount * (variableCount + 1));
  for (let r = 0; r < constraintCount; r++) {
    for (let c = 0; c < variableCount; c++) augmented[r * (variableCount + 1) + c] = constraints[r * variableCount + c]!;
    augmented[r * (variableCount + 1) + variableCount] = rhs[r]!;
  }
  const { pivotCols, freeCols } = rrefAugmented(augmented, constraintCount, variableCount + 1);
  if (pivotCols.length < constraintCount) {
    throw new Error(`planMinSnap：约束矩阵数值秩不足（rank=${pivotCols.length} < ${constraintCount}）`);
  }
  const particular = new Float64Array(variableCount);
  pivotCols.forEach((column, i) => {
    particular[column] = augmented[i * (variableCount + 1) + variableCount]!;
  });
  const freeCount = freeCols.length;
  const nullspace = new Float64Array(variableCount * freeCount);
  freeCols.forEach((freeColumn, j) => {
    nullspace[freeColumn * freeCount + j] = 1;
    pivotCols.forEach((pivotColumn, i) => {
      nullspace[pivotColumn * freeCount + j] = -augmented[i * (variableCount + 1) + freeColumn]!;
    });
  });
  const pParticular = new Float64Array(variableCount);
  for (let i = 0; i < variableCount; i++) {
    let sum = 0;
    for (let t = 0; t < variableCount; t++) sum += gram[i * variableCount + t]! * particular[t]!;
    pParticular[i] = sum;
  }
  const pNullspace = new Float64Array(variableCount * freeCount);
  for (let i = 0; i < variableCount; i++) {
    for (let j = 0; j < freeCount; j++) {
      let sum = 0;
      for (let t = 0; t < variableCount; t++) sum += gram[i * variableCount + t]! * nullspace[t * freeCount + j]!;
      pNullspace[i * freeCount + j] = sum;
    }
  }
  const reducedHessian = new Float64Array(freeCount * freeCount);
  const reducedGradient = new Float64Array(freeCount);
  for (let i = 0; i < freeCount; i++) {
    for (let j = 0; j < freeCount; j++) {
      let sum = 0;
      for (let t = 0; t < variableCount; t++) sum += nullspace[t * freeCount + i]! * pNullspace[t * freeCount + j]!;
      reducedHessian[i * freeCount + j] = sum;
    }
    let sum = 0;
    for (let t = 0; t < variableCount; t++) sum += nullspace[t * freeCount + i]! * pParticular[t]!;
    reducedGradient[i] = -sum;
  }
  const z = luSolve(luFactor(reducedHessian, freeCount), reducedGradient);
  const coefficients = new Float64Array(variableCount);
  for (let i = 0; i < variableCount; i++) {
    let sum = particular[i]!;
    for (let j = 0; j < freeCount; j++) sum += nullspace[i * freeCount + j]! * z[j]!;
    coefficients[i] = sum;
  }
  return coefficients;
}

/** 由航点构造单轴约束右端项 b */
function buildConstraintVector(waypointAxis: readonly number[], segmentCount: number): Float64Array {
  const b = new Float64Array(6 * segmentCount);
  b[0] = waypointAxis[0]!;
  let row = 3;
  for (let knot = 1; knot < segmentCount; knot++) {
    b[row] = waypointAxis[knot]!;
    row += 6;
  }
  b[row] = waypointAxis[segmentCount]!;
  return b;
}

export function planMinSnap(waypoints: readonly Vec3[], options: MinSnapOptions = {}): MinSnapTrajectory {
  if (waypoints.length < 2) throw new Error('planMinSnap：航点至少 2 个');
  const velocityMax = options.velocityMax ?? 2;
  const accelerationMax = options.accelerationMax ?? 3;
  const minSegmentTime = options.minSegmentTime ?? 0.5;
  const segmentCount = waypoints.length - 1;
  const segmentTimes = allocateSegmentTimes(waypoints, velocityMax, accelerationMax, minSegmentTime);
  const constraints = buildConstraintMatrix(segmentCount, segmentTimes);
  const gram = buildGramMatrix(segmentCount, segmentTimes);
  const variableCount = COEFFICIENTS * segmentCount;
  const constraintCount = 6 * segmentCount;
  const coefficients = { x: new Float64Array(variableCount), y: new Float64Array(variableCount), z: new Float64Array(variableCount) } as const;
  const axes = [0, 1, 2] as const;
  for (const axis of axes) {
    const rhs = buildConstraintVector(waypoints.map((w) => (axis === 0 ? w.x : axis === 1 ? w.y : w.z)), segmentCount);
    const solution = solveNullspace(gram, constraints, rhs, variableCount, constraintCount);
    coefficients[axis === 0 ? 'x' : axis === 1 ? 'y' : 'z'].set(solution);
  }
  const duration = segmentTimes.reduce((sum, t) => sum + t, 0);
  return { duration, segmentTimes, evaluate: createEvaluator(segmentTimes, coefficients) };
}

/** 轨迹求值：定位段 → 单基幂次求 p/v/a/j（各轴点积） */
function createEvaluator(
  segmentTimes: readonly number[],
  coefficients: { readonly x: Float64Array; readonly y: Float64Array; readonly z: Float64Array },
): (time: number) => TrajectoryEvaluation {
  const duration = segmentTimes.reduce((sum, t) => sum + t, 0);
  return (time: number): TrajectoryEvaluation => {
    const clamped = Math.max(0, Math.min(duration, time));
    let segment = 0;
    let segmentStart = 0;
    while (segment < segmentTimes.length - 1 && clamped > segmentStart + segmentTimes[segment]! + 1e-12) {
      segmentStart += segmentTimes[segment]!;
      segment++;
    }
    const durationOfSegment = segmentTimes[segment]!;
    const s = (clamped - segmentStart) / durationOfSegment;
    const powers = new Float64Array(COEFFICIENTS);
    powers[0] = 1;
    for (let k = 1; k < COEFFICIENTS; k++) powers[k] = powers[k - 1]! * s;
    const base = segment * COEFFICIENTS;
    const valueAt = (axis: 'x' | 'y' | 'z', derivative: number): number => {
      const c = coefficients[axis];
      let value = 0;
      for (let k = derivative; k <= ORDER; k++) {
        value += (c[base + k]! * fallingFactorial(k, derivative) * powers[k - derivative]!) / Math.pow(durationOfSegment, derivative);
      }
      return value;
    };
    return {
      position: vec3.vec3(valueAt('x', 0), valueAt('y', 0), valueAt('z', 0)),
      velocity: vec3.vec3(valueAt('x', 1), valueAt('y', 1), valueAt('z', 1)),
      acceleration: vec3.vec3(valueAt('x', 2), valueAt('y', 2), valueAt('z', 2)),
      jerk: vec3.vec3(valueAt('x', 3), valueAt('y', 3), valueAt('z', 3)),
    };
  };
}
