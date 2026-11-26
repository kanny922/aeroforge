/**
 * 稠密线性方程组求解（LU 分解，部分主元 + 回代）。
 * 物理含义：min-snap KKT 系统 [P Aᵀ; A 0]（对称不定）的通用高斯消元；
 * 分解一次、多右端项回代（x/y/z 三轴共用同一 KKT 矩阵）。
 * 行主序 Float64Array。参考：Golub & Van Loan《Matrix Computations》第 3 章。
 */

export interface LuFactors {
  /** LU 合并存储（L 单位下三角隐式），行主序 */
  readonly lu: Float64Array;
  readonly pivots: Int32Array;
  readonly size: number;
}

/** 部分主元 LU 分解；主元绝对值 < 1e-14 视为奇异，抛错 */
export function luFactor(matrix: Float64Array, size: number): LuFactors {
  const lu = new Float64Array(matrix);
  const pivots = new Int32Array(size);
  for (let k = 0; k < size; k++) {
    let pivotRow = k;
    let pivotValue = Math.abs(lu[k * size + k]!);
    for (let row = k + 1; row < size; row++) {
      const value = Math.abs(lu[row * size + k]!);
      if (value > pivotValue) {
        pivotValue = value;
        pivotRow = row;
      }
    }
    if (pivotValue < 1e-14) throw new Error(`luFactor：矩阵奇异（列 ${k}）`);
    pivots[k] = pivotRow;
    if (pivotRow !== k) {
      for (let col = 0; col < size; col++) {
        const swap = lu[k * size + col]!;
        lu[k * size + col] = lu[pivotRow * size + col]!;
        lu[pivotRow * size + col] = swap;
      }
    }
    const diagonal = lu[k * size + k]!;
    for (let row = k + 1; row < size; row++) {
      lu[row * size + k] = lu[row * size + k]! / diagonal;
      for (let col = k + 1; col < size; col++) {
        lu[row * size + col] = lu[row * size + col]! - lu[row * size + k]! * lu[k * size + col]!;
      }
    }
  }
  return { lu, pivots, size };
}

/** 回代求解 A·x = b；b 按 pivots 逐步行交换（LAPACK getrs 语义） */
export function luSolve(factors: LuFactors, b: Float64Array): Float64Array {
  const { lu, pivots, size } = factors;
  const permuted = new Float64Array(b);
  for (let row = 0; row < size; row++) {
    const pivot = pivots[row]!;
    if (pivot !== row) {
      const swap = permuted[row]!;
      permuted[row] = permuted[pivot]!;
      permuted[pivot] = swap;
    }
  }
  const y = new Float64Array(size);
  for (let row = 0; row < size; row++) {
    let sum = permuted[row]!;
    for (let col = 0; col < row; col++) sum -= lu[row * size + col]! * y[col]!;
    y[row] = sum;
  }
  const x = new Float64Array(size);
  for (let row = size - 1; row >= 0; row--) {
    let sum = y[row]!;
    for (let col = row + 1; col < size; col++) sum -= lu[row * size + col]! * x[col]!;
    x[row] = sum / lu[row * size + row]!;
  }
  return x;
}
