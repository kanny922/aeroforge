/**
 * 稠密矩阵工具（EKF 15×15 协方差运算用，零第三方依赖）。
 * 行优先存储 Float64Array；全部纯函数返回新矩阵（除显式标注外）。
 */

export interface Matrix {
  readonly rows: number;
  readonly cols: number;
  readonly data: Float64Array;
}

export function zeros(rows: number, cols: number): Matrix {
  return { rows, cols, data: new Float64Array(rows * cols) };
}

export function identity(size: number): Matrix {
  const m = zeros(size, size);
  for (let i = 0; i < size; i++) m.data[i * size + i] = 1;
  return m;
}

export function get(m: Matrix, row: number, col: number): number {
  return m.data[row * m.cols + col]!;
}

export function set(m: Matrix, row: number, col: number, value: number): void {
  m.data[row * m.cols + col] = value;
}

export function multiply(a: Matrix, b: Matrix): Matrix {
  const result = zeros(a.rows, b.cols);
  for (let i = 0; i < a.rows; i++) {
    for (let k = 0; k < a.cols; k++) {
      const aik = a.data[i * a.cols + k]!;
      if (aik === 0) continue;
      for (let j = 0; j < b.cols; j++) {
        result.data[i * b.cols + j]! += aik * b.data[k * b.cols + j]!;
      }
    }
  }
  return result;
}

export function transpose(a: Matrix): Matrix {
  const result = zeros(a.cols, a.rows);
  for (let i = 0; i < a.rows; i++) {
    for (let j = 0; j < a.cols; j++) {
      result.data[j * a.rows + i] = a.data[i * a.cols + j]!;
    }
  }
  return result;
}

export function add(a: Matrix, b: Matrix): Matrix {
  const result = zeros(a.rows, a.cols);
  for (let i = 0; i < a.data.length; i++) result.data[i] = a.data[i]! + b.data[i]!;
  return result;
}

export function multiplyVector(m: Matrix, v: Float64Array): Float64Array {
  const result = new Float64Array(m.rows);
  for (let i = 0; i < m.rows; i++) {
    let sum = 0;
    for (let j = 0; j < m.cols; j++) sum += m.data[i * m.cols + j]! * v[j]!;
    result[i] = sum;
  }
  return result;
}

export function trace(m: Matrix): number {
  let sum = 0;
  for (let i = 0; i < Math.min(m.rows, m.cols); i++) sum += m.data[i * m.cols + i]!;
  return sum;
}