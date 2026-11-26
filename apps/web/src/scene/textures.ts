/**
 * 程序化 canvas 贴图（首次使用时生成一次并复用同一实例，绝不在帧循环里重绘）。
 * 三张：
 *   ground   —— 512² 覆盖 8 m：草地底色 + 两层明度噪声（±8 %）+ 逐米碎点 + 1 m 细网格，
 *               repeat 15×15 铺满 120 m 场地，替代原 gridHelper（消除远处摩尔纹）。
 *   markings —— 512² 覆盖 14 m 窗口：原点停机坪圆环 + "AF" + 十字 + 4×4 m 方形航线虚线框。
 *   hazard   —— 32² 黄黑 45° 斜条纹（门梁用），沿 x/y 两轴周期 16 px，可无缝平铺。
 * 单位换算与 NED→画布映射全部取自 core/ground-markings.ts（有 node 测试锁定）。
 */

import * as THREE from 'three';
import {
  GROUND_PIXELS_PER_METER,
  GROUND_REPEAT,
  TEXTURE_PX,
  groundGridLinesPx,
  metersToMarkingPx,
  padCenterPx,
  squareCourseRectPx,
  PAD_CROSS_HALF_METERS,
  PAD_CROSS_WIDTH_METERS,
  PAD_RADIUS_METERS,
  PAD_RING_WIDTH_METERS,
  PAD_TEXT_HEIGHT_METERS,
} from '../core/ground-markings.js';

/** 草地底色 = 原 flat 基线色 #5d7f5e，贴图中心值与改动前一致，不再由 material.color 二次染色 */
const GRASS_BASE: readonly [number, number, number] = [93, 127, 94];
const GRID_MAIN = 'rgba(38, 62, 44, 0.22)';
const GRID_SOFT = 'rgba(38, 62, 44, 0.09)';
const TURF_DARK = 'rgba(41, 62, 38, 0.2)';
const TURF_LIGHT = 'rgba(150, 178, 132, 0.16)';
const MARKING_WHITE = 'rgba(226, 234, 222, 0.62)';
const COURSE_DASH = 'rgba(255, 255, 255, 0.34)';
const HAZEL_YELLOW = '#e2bd3d';
const HAZEL_BLACK = '#1d1f22';
const NOISE_AMPLITUDE = 0.08;
const TILE_PX = 32;
const STRIPE_PERIOD_PX = 16;

/** 确定性 PRNG（渲染层也不引入 Math.random，宪法第 3 条精神） */
function createPrng(seed: number): () => number {
  let state = seed >>> 0;
  return () => {
    state = (state + 0x6d2b79f5) >>> 0;
    let t = state;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function createCanvas(px: number): { canvas: HTMLCanvasElement; ctx: CanvasRenderingContext2D } {
  const canvas = document.createElement('canvas');
  canvas.width = px;
  canvas.height = px;
  const ctx = canvas.getContext('2d');
  if (!ctx) throw new Error('无法创建 2D canvas 上下文');
  return { canvas, ctx };
}

/** 环绕采样的值噪声格（bilinear），保证瓦片四边无缝 */
function createValueGrid(count: number, seed: number): Float32Array {
  const prng = createPrng(seed);
  const grid = new Float32Array(count * count);
  for (let i = 0; i < grid.length; i++) grid[i] = prng();
  return grid;
}

function sampleValueGrid(grid: Float32Array, count: number, u: number, v: number): number {
  const fx = u * count;
  const fy = v * count;
  const x0 = Math.floor(fx) % count;
  const y0 = Math.floor(fy) % count;
  const x1 = (x0 + 1) % count;
  const y1 = (y0 + 1) % count;
  const tx = fx - Math.floor(fx);
  const ty = fy - Math.floor(fy);
  const a = grid[y0 * count + x0]!;
  const b = grid[y0 * count + x1]!;
  const c = grid[y1 * count + x0]!;
  const d = grid[y1 * count + x1]!;
  return a * (1 - tx) * (1 - ty) + b * tx * (1 - ty) + c * (1 - tx) * ty + d * tx * ty;
}

function paintGrass(ctx: CanvasRenderingContext2D): void {
  const coarse = createValueGrid(8, 20261126);
  const fine = createValueGrid(32, 991);
  const image = ctx.createImageData(TEXTURE_PX, TEXTURE_PX);
  for (let y = 0; y < TEXTURE_PX; y++) {
    for (let x = 0; x < TEXTURE_PX; x++) {
      const u = x / TEXTURE_PX;
      const v = y / TEXTURE_PX;
      const wave =
        (sampleValueGrid(coarse, 8, u, v) - 0.5) * 1.4 + (sampleValueGrid(fine, 32, u, v) - 0.5) * 0.6;
      const factor = 1 + NOISE_AMPLITUDE * Math.max(-1, Math.min(1, wave));
      const index = (y * TEXTURE_PX + x) * 4;
      image.data[index] = Math.round(GRASS_BASE[0] * factor);
      image.data[index + 1] = Math.round(GRASS_BASE[1] * factor);
      image.data[index + 2] = Math.round(GRASS_BASE[2] * factor);
      image.data[index + 3] = 255;
    }
  }
  ctx.putImageData(image, 0, 0);
}

function strokeTileLine(ctx: CanvasRenderingContext2D, offset: number, horizontal: boolean): void {
  ctx.beginPath();
  if (horizontal) {
    ctx.moveTo(0, offset);
    ctx.lineTo(TEXTURE_PX, offset);
  } else {
    ctx.moveTo(offset, 0);
    ctx.lineTo(offset, TEXTURE_PX);
  }
  ctx.stroke();
}

/** 1 m 细网格：主线 1 px + 右侧 1 px 极淡副线，随机断点像磨损的场地标线 */
function paintMeterGrid(ctx: CanvasRenderingContext2D, prng: () => number): void {
  ctx.lineWidth = 1;
  ctx.lineCap = 'butt';
  for (const line of groundGridLinesPx()) {
    ctx.setLineDash([18 + prng() * 22, 4 + prng() * 8]);
    ctx.lineDashOffset = -prng() * 40;
    ctx.strokeStyle = GRID_MAIN;
    strokeTileLine(ctx, line + 0.5, false);
    strokeTileLine(ctx, line + 0.5, true);
    ctx.strokeStyle = GRID_SOFT;
    strokeTileLine(ctx, line + 1.5, false);
    strokeTileLine(ctx, line + 1.5, true);
  }
  ctx.setLineDash([]);
}

/** 草屑碎点：逐米格 3 暗 2 亮，半径限制在格内，跨瓦片无缝 */
function paintTurfSpeckles(ctx: CanvasRenderingContext2D, prng: () => number): void {
  const cells = TEXTURE_PX / GROUND_PIXELS_PER_METER;
  const jitter = GROUND_PIXELS_PER_METER - 8;
  for (let cellY = 0; cellY < cells; cellY++) {
    for (let cellX = 0; cellX < cells; cellX++) {
      const originX = cellX * GROUND_PIXELS_PER_METER;
      const originY = cellY * GROUND_PIXELS_PER_METER;
      for (let i = 0; i < 3; i++) paintSpeckle(ctx, originX, originY, jitter, prng, TURF_DARK);
      for (let i = 0; i < 2; i++) paintSpeckle(ctx, originX, originY, jitter, prng, TURF_LIGHT);
    }
  }
}

function paintSpeckle(
  ctx: CanvasRenderingContext2D,
  originX: number,
  originY: number,
  jitter: number,
  prng: () => number,
  fill: string,
): void {
  ctx.fillStyle = fill;
  ctx.beginPath();
  ctx.arc(
    originX + 4 + prng() * jitter,
    originY + 4 + prng() * jitter,
    1 + prng() * 1.4,
    0,
    Math.PI * 2,
  );
  ctx.fill();
}

function finish(texture: THREE.CanvasTexture): THREE.CanvasTexture {
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.wrapS = THREE.RepeatWrapping;
  texture.wrapT = THREE.RepeatWrapping;
  texture.anisotropy = 8;
  texture.needsUpdate = true;
  return texture;
}

let groundTexture: THREE.CanvasTexture | null = null;
let markingTexture: THREE.CanvasTexture | null = null;
let hazardTexture: THREE.CanvasTexture | null = null;

/** 地面瓦片：8 m / 512 px（= 64 px 每米），repeat 15×15 铺满 120 m */
export function getGroundTexture(): THREE.CanvasTexture {
  if (groundTexture) return groundTexture;
  const { canvas, ctx } = createCanvas(TEXTURE_PX);
  const prng = createPrng(7717);
  paintGrass(ctx);
  paintTurfSpeckles(ctx, prng);
  paintMeterGrid(ctx, prng);
  groundTexture = finish(new THREE.CanvasTexture(canvas));
  groundTexture.repeat.set(GROUND_REPEAT, GROUND_REPEAT);
  return groundTexture;
}

function paintPadRing(ctx: CanvasRenderingContext2D): void {
  const pad = padCenterPx();
  ctx.strokeStyle = MARKING_WHITE;
  ctx.lineCap = 'butt';
  ctx.lineWidth = metersToMarkingPx(PAD_RING_WIDTH_METERS);
  ctx.beginPath();
  ctx.arc(pad.x, pad.y, metersToMarkingPx(PAD_RADIUS_METERS), 0, Math.PI * 2);
  ctx.stroke();
}

/** 十字：四条从内半径到外半径的短线，中间留空给 "AF" */
function paintPadCross(ctx: CanvasRenderingContext2D): void {
  const pad = padCenterPx();
  const inner = metersToMarkingPx(PAD_TEXT_HEIGHT_METERS * 0.62);
  const outer = metersToMarkingPx(PAD_CROSS_HALF_METERS);
  ctx.strokeStyle = MARKING_WHITE;
  ctx.lineWidth = metersToMarkingPx(PAD_CROSS_WIDTH_METERS);
  for (const [dx, dy] of [
    [1, 0],
    [-1, 0],
    [0, 1],
    [0, -1],
  ] as const) {
    ctx.beginPath();
    ctx.moveTo(pad.x + dx * inner, pad.y + dy * inner);
    ctx.lineTo(pad.x + dx * outer, pad.y + dy * outer);
    ctx.stroke();
  }
}

function paintPadText(ctx: CanvasRenderingContext2D): void {
  const pad = padCenterPx();
  ctx.fillStyle = MARKING_WHITE;
  ctx.font = `700 ${Math.round(metersToMarkingPx(PAD_TEXT_HEIGHT_METERS))}px system-ui, sans-serif`;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText('AF', pad.x, pad.y);
}

function paintCourseDash(ctx: CanvasRenderingContext2D): void {
  const rect = squareCourseRectPx();
  ctx.strokeStyle = COURSE_DASH;
  ctx.lineWidth = metersToMarkingPx(0.06);
  ctx.setLineDash([metersToMarkingPx(0.3), metersToMarkingPx(0.22)]);
  ctx.strokeRect(rect.x, rect.y, rect.w, rect.h);
  ctx.setLineDash([]);
}

/** 场地标记：透明底，只画停机坪与航线框，贴到随地形起伏的 14 m 平面上 */
export function getMarkingTexture(): THREE.CanvasTexture {
  if (markingTexture) return markingTexture;
  const { canvas, ctx } = createCanvas(TEXTURE_PX);
  paintPadRing(ctx);
  paintPadCross(ctx);
  paintPadText(ctx);
  paintCourseDash(ctx);
  markingTexture = finish(new THREE.CanvasTexture(canvas));
  return markingTexture;
}

/** 黄黑斜条纹：32² 瓦片，x+y = 16k 的等距斜线，两轴周期均为 16 px ⇒ 无缝。
 * repeat 按门梁大面设定：2.38 m 长边 / 6 ≈ 0.40 m 每瓦片，0.38 m 高 / 1 ⇒ 瓦片近正方形，
 * 条纹保持约 45°，黑带宽约 0.1 m。 */
export function getHazardTexture(): THREE.CanvasTexture {
  if (hazardTexture) return hazardTexture;
  const { canvas, ctx } = createCanvas(TILE_PX);
  ctx.fillStyle = HAZEL_YELLOW;
  ctx.fillRect(0, 0, TILE_PX, TILE_PX);
  ctx.strokeStyle = HAZEL_BLACK;
  ctx.lineWidth = STRIPE_PERIOD_PX / 2;
  for (let c = -TILE_PX; c <= TILE_PX * 3; c += STRIPE_PERIOD_PX) {
    ctx.beginPath();
    ctx.moveTo(c, 0);
    ctx.lineTo(c - TILE_PX, TILE_PX);
    ctx.stroke();
  }
  hazardTexture = finish(new THREE.CanvasTexture(canvas));
  hazardTexture.repeat.set(6, 1);
  return hazardTexture;
}
