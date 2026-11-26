/**
 * 注入式伪随机源 mulberry32（宪法第 3 条：禁止 Math.random）。
 * 物理含义：传感器噪声、Dryden 湍流白噪声驱动的唯一随机来源。
 * 给定 seed，next()/gaussian() 序列逐位可复现。
 * 参考：Tommy Ettinger 的 mulberry32（公开实现）；Box-Muller 变换。
 */

export interface Prng {
  /** 均匀分布 [0, 1) */
  next(): number;
  /** 标准正态 N(0,1)，Box-Muller；每次消耗 2 个均匀样本（无缓存，保持纯消费） */
  gaussian(): number;
}

export function createPrng(seed: number): Prng {
  let state = seed >>> 0;
  function next(): number {
    state = (state + 0x6d2b79f5) | 0;
    let t = Math.imul(state ^ (state >>> 15), 1 | state);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }
  function gaussian(): number {
    const u1 = Math.max(next(), 1e-12);
    const u2 = next();
    return Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
  }
  return { next, gaussian };
}