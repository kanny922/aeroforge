/**
 * 小型稠密矩阵工具（自写，零依赖；LQR 离散 Riccati 专用）。
 * 存储：行主序 Float64Array；所有函数不修改入参。
 * 规模 ≤ 20×20（本包用途），逆矩阵用带部分主元的高斯消元。
 */

export interface Matrix {
  readonly rows: number;
  readonly cols: number;
  readonly data: Float64Array;
}

export function matrix(rows: number, cols: number, initial = 0): Matrix {
  return { rows, cols, data: new Float64Array(rows * cols).fill(initial) };
}

export function identity(size: number): Matrix {
  const m = matrix(size, size);
  for (let i = 0; i < size; i++) m.data[i * size + i] = 1;
  return m;
}

export function fromArray(rows: number, cols: number, values: readonly number[]): Matrix {
  const m = matrix(rows, cols);
  values.forEach((value, i) => {
    m.data[i] = value;
  });
  return m;
}

export function get(m: Matrix, row: number, col: number): number {
  return m.data[row * m.cols + col]!;
}

export function set(m: Matrix, row: number, col: number, value: number): void {
  m.data[row * m.cols + col] = value;
}

export function multiply(a: Matrix, b: Matrix): Matrix {
  if (a.cols !== b.rows) throw new Error(`matrix.multiply 维度不匹配：${a.rows}x${a.cols} × ${b.rows}x${b.cols}`);
  const out = matrix(a.rows, b.cols);
  for (let i = 0; i < a.rows; i++) {
    for (let j = 0; j < b.cols; j++) {
      let sum = 0;
      for (let k = 0; k < a.cols; k++) sum += get(a, i, k) * get(b, k, j);
      set(out, i, j, sum);
    }
  }
  return out;
}

export function add(a: Matrix, b: Matrix): Matrix {
  if (a.rows !== b.rows || a.cols !== b.cols) throw new Error('matrix.add 维度不匹配');
  const out = matrix(a.rows, a.cols);
  for (let i = 0; i < a.data.length; i++) out.data[i] = a.data[i]! + b.data[i]!;
  return out;
}

export function subtract(a: Matrix, b: Matrix): Matrix {
  if (a.rows !== b.rows || a.cols !== b.cols) throw new Error('matrix.subtract 维度不匹配');
  const out = matrix(a.rows, a.cols);
  for (let i = 0; i < a.data.length; i++) out.data[i] = a.data[i]! - b.data[i]!;
  return out;
}

export function transpose(m: Matrix): Matrix {
  const out = matrix(m.cols, m.rows);
  for (let i = 0; i < m.rows; i++) {
    for (let j = 0; j < m.cols; j++) set(out, j, i, get(m, i, j));
  }
  return out;
}

export function scaleMatrix(m: Matrix, scalar: number): Matrix {
  const out = matrix(m.rows, m.cols);
  for (let i = 0; i < m.data.length; i++) out.data[i] = m.data[i]! * scalar;
  return out;
}

export function frobeniusNorm(m: Matrix): number {
  let sum = 0;
  for (const value of m.data) sum += value * value;
  return Math.sqrt(sum);
}

/** 逆矩阵（高斯-约当，部分主元）；奇异矩阵抛错 */
export function inverse(m: Matrix): Matrix {
  if (m.rows !== m.cols) throw new Error('matrix.inverse 仅支持方阵');
  const size = m.rows;
  const augmented: number[] = [];
  for (let i = 0; i < size; i++) {
    for (let j = 0; j < size; j++) augmented.push(get(m, i, j));
    for (let j = 0; j < size; j++) augmented.push(i === j ? 1 : 0);
  }
  const width = 2 * size;
  for (let col = 0; col < size; col++) {
    let pivot = col;
    for (let row = col + 1; row < size; row++) {
      if (Math.abs(augmented[row * width + col]!) > Math.abs(augmented[pivot * width + col]!)) pivot = row;
    }
    if (Math.abs(augmented[pivot * width + col]!) < 1e-14) throw new Error('matrix.inverse：矩阵奇异');
    if (pivot !== col) {
      for (let j = 0; j < width; j++) {
        const swap = augmented[col * width + j]!;
        augmented[col * width + j] = augmented[pivot * width + j]!;
        augmented[pivot * width + j] = swap;
      }
    }
    const divisor = augmented[col * width + col]!;
    for (let j = 0; j < width; j++) augmented[col * width + j] = augmented[col * width + j]! / divisor;
    for (let row = 0; row < size; row++) {
      if (row === col) continue;
      const factor = augmented[row * width + col]!;
      for (let j = 0; j < width; j++) augmented[row * width + j] = augmented[row * width + j]! - factor * augmented[col * width + j]!;
    }
  }
  const out = matrix(size, size);
  for (let i = 0; i < size; i++) {
    for (let j = 0; j < size; j++) set(out, i, j, augmented[i * width + size + j]!);
  }
  return out;
}
