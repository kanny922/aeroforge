/**
 * 程序化地形高度场（视觉层专用，不参与物理）。
 * fBm：4 个八度 simplex 叠加（lacunarity 2、gain 0.5），归一化到
 * 高度 ∈ [−amplitude, 0]（NED，z 向下为正——所有顶点在地面平面 z=0 或以下）。
 * 物理世界 groundHeight = 0 为平地，故地形只向下起伏（山谷），
 * 无人机（z≈−2）永不与视觉地形相交；相机传感器看到的仍为平地（已知局限，
 * 见 docs/spec.md §13）。
 * 同 seed 逐位确定性（宪法第 3 条精神，渲染层亦无隐式随机源）。
 */

import { createSimplex2D } from './simplex.js';

export interface TerrainField {
  /** NED z 坐标（≤0），m */
  heightAt(x: number, y: number): number;
}

export const TERRAIN_OCTAVES = 4;
export const TERRAIN_SCALE = 0.045;

export function createTerrainField(seed: number, amplitude: number): TerrainField {
  const noise = createSimplex2D(seed);
  return {
    heightAt(x: number, y: number): number {
      let sum = 0;
      let weight = 1;
      let totalWeight = 0;
      let frequency = TERRAIN_SCALE;
      for (let octave = 0; octave < TERRAIN_OCTAVES; octave++) {
        sum += weight * noise(x * frequency, y * frequency);
        totalWeight += weight;
        weight *= 0.5;
        frequency *= 2;
      }
      // 归一化到 [−1, 1] 再压到 [−amplitude, 0]
      const normalized = sum / totalWeight;
      return ((normalized - 1) / 2) * amplitude;
    },
  };
}
