/**
 * 二维 simplex 噪声（种子化、确定性；禁 Math.random）。
 * 用途：程序化地形高度图（渲染层视觉地形，不参与物理——宪法第 4 条）。
 * 参考：Gustavson, "Simplex noise demystified" (2005)；
 * 排列表由本地 mulberry32 派生，同 seed 逐位可复现。
 */

/** mulberry32（本地副本：core 模块零依赖，不 import sim-core） */
function createLocalPrng(seed: number): () => number {
  let state = seed >>> 0;
  return () => {
    state = (state + 0x6d2b79f5) >>> 0;
    let t = state;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

const GRADIENTS: readonly (readonly [number, number])[] = [
  [1, 1], [-1, 1], [1, -1], [-1, -1],
  [1, 0], [-1, 0], [0, 1], [0, -1],
];

const F2 = 0.5 * (Math.sqrt(3) - 1);
const G2 = (3 - Math.sqrt(3)) / 6;

/** 创建 2D simplex 噪声函数，输出 ∈ [−1, 1] 附近 */
export function createSimplex2D(seed: number): (x: number, y: number) => number {
  const random = createLocalPrng(seed);
  const permutation = new Uint8Array(256);
  for (let i = 0; i < 256; i++) permutation[i] = i;
  for (let i = 255; i > 0; i--) {
    const j = Math.floor(random() * (i + 1));
    const swap = permutation[i]!;
    permutation[i] = permutation[j]!;
    permutation[j] = swap;
  }

  const gradientAt = (hash: number): readonly [number, number] => GRADIENTS[hash & 7]!;

  return (x: number, y: number): number => {
    const skew = (x + y) * F2;
    const i = Math.floor(x + skew);
    const j = Math.floor(y + skew);
    const unskew = (i + j) * G2;
    const x0 = x - (i - unskew);
    const y0 = y - (j - unskew);
    const [i1, j1] = x0 > y0 ? [1, 0] : [0, 1];
    const x1 = x0 - i1 + G2;
    const y1 = y0 - j1 + G2;
    const x2 = x0 - 1 + 2 * G2;
    const y2 = y0 - 1 + 2 * G2;
    const ii = i & 255;
    const jj = j & 255;

    const corner = (dx: number, dy: number, hash: number): number => {
      const t = 0.5 - dx * dx - dy * dy;
      if (t < 0) return 0;
      const [gx, gy] = gradientAt(hash);
      return t * t * t * t * (gx * dx + gy * dy);
    };

    const n0 = corner(x0, y0, permutation[ii + permutation[jj]!]!);
    const n1 = corner(x1, y1, permutation[ii + i1 + permutation[jj + j1]!]!);
    const n2 = corner(x2, y2, permutation[ii + 1 + permutation[jj + 1]!]!);
    return 70 * (n0 + n1 + n2);
  };
}
