/**
 * 障碍视觉构件表（纯数据，无 three / DOM 依赖，可在 node 下测）。
 * 含义：把 core/obstacles.ts 的每个 AABB 拆成更细的渲染构件（立柱/横板/法兰…），
 * 只换渲染方式，不改几何数据来源。
 * 硬约束：构件的视觉包围盒（center ± size/2）必须严格落在它所从属的 AABB 内——
 * 相机 Worker 用同一批 AABB 做射线求交，视觉越界即「深度图与画面不一致」。
 * 坐标：NED（x 北、y 东、z 向下），单位 m；size 为三轴**全长**（不是半长）。
 */

import type { Aabb, Vec3 } from '@aeroforge/sim-core';
import { VISUAL_OBSTACLES, type ObstacleKind, type VisualObstacle } from './obstacles.js';

export type PartBatch =
  | 'shelfPost'
  | 'shelfBoard'
  | 'shelfCrate'
  | 'towerRib'
  | 'towerBand'
  | 'towerBeacon'
  | 'pipeBody'
  | 'pipeFlange'
  | 'pipeHoop'
  | 'gatePost'
  | 'gateLintel'
  | 'gateGlow';

export type PartShape = 'box' | 'cylinder' | 'sphere';
/** 圆柱轴向（NED 轴）；'x' = 水平东西向，'z' = 竖直 */
export type PartAxis = 'x' | 'y' | 'z';

export interface VisualPart {
  readonly batch: PartBatch;
  readonly shape: PartShape;
  readonly center: Vec3;
  /** NED 三轴全长，即视觉包围盒尺寸 */
  readonly size: Vec3;
  /** 仅 cylinder 有意义 */
  readonly axis?: PartAxis;
  /** 仅 shelfCrate：纸箱配色下标（同批内换色，不额外开 draw call） */
  readonly tint?: number;
}

export interface PartGroup {
  readonly batch: PartBatch;
  readonly shape: PartShape;
  readonly parts: readonly VisualPart[];
}

export interface ObstacleVisualLayout {
  readonly kind: ObstacleKind;
  readonly aabbs: readonly Aabb[];
  readonly parts: readonly VisualPart[];
}

/** 构件截面与间距（m）——集中此处，避免散落魔法数字 */
const POST_SECTION = 0.1;
const BOARD_THICKNESS = 0.06;
const CRATE_LENGTH = 0.6;
const CRATE_WIDTH = 0.5;
const CRATE_HEIGHT = 0.42;
const CRATE_SPACING = 0.78;
const RIB_SECTION = 0.12;
const BAND_THICKNESS = 0.07;
const BAND_DEPTH = 0.09;
const BAND_LEVELS: readonly number[] = [0.25, 0.5, 0.75];
const BEACON_DIAMETER = 0.18;
const PIPE_BODY_DIAMETER = 0.48;
const PIPE_BODY_INSET = 0.12;
const PIPE_FLANGE_LENGTH = 0.07;
const PIPE_HOOP_LENGTH = 0.1;
const PIPE_HOOP_DIAMETER = 0.56;
const PIPE_HOOP_SPACING = 1;
const GATE_INSET = 0.02;
const GLOW_THICKNESS = 0.06;

function vec3(x: number, y: number, z: number): Vec3 {
  return { x, y, z };
}

/** AABB → 便于建模的框架量（中心、半跨、顶/底 z、高度） */
interface Frame {
  readonly cx: number;
  readonly cy: number;
  readonly hx: number;
  readonly hy: number;
  /** 顶面 z（更负） */
  readonly top: number;
  /** 底面 z（接近 0） */
  readonly bottom: number;
  readonly height: number;
}

function frameOf(box: Aabb): Frame {
  return {
    cx: (box.min.x + box.max.x) / 2,
    cy: (box.min.y + box.max.y) / 2,
    hx: (box.max.x - box.min.x) / 2,
    hy: (box.max.y - box.min.y) / 2,
    top: box.min.z,
    bottom: box.max.z,
    height: box.max.z - box.min.z,
  };
}

function boxPart(batch: PartBatch, center: Vec3, size: Vec3): VisualPart {
  return { batch, shape: 'box', center, size };
}

function cylinderPart(batch: PartBatch, center: Vec3, length: number, diameter: number): VisualPart {
  return { batch, shape: 'cylinder', axis: 'x', center, size: vec3(length, diameter, diameter) };
}

/** 货架：四立柱 + 三层横板 + 层间纸箱（下两层各 3 / 2 个，顶板留空） */
function shelfParts(box: Aabb): VisualPart[] {
  const frame = frameOf(box);
  const parts: VisualPart[] = [];
  const postSize = vec3(POST_SECTION, POST_SECTION, frame.height);
  for (const sx of [-1, 1]) {
    for (const sy of [-1, 1]) {
      parts.push(
        boxPart(
          'shelfPost',
          vec3(frame.cx + sx * (frame.hx - POST_SECTION / 2), frame.cy + sy * (frame.hy - POST_SECTION / 2), frame.bottom - frame.height / 2),
          postSize,
        ),
      );
    }
  }
  const boardZs = [0.05, 0.4, 0.75].map((fraction) => frame.bottom - frame.height * fraction);
  const boardSize = vec3(frame.hx * 2 - 0.04, frame.hy * 2 - 0.04, BOARD_THICKNESS);
  for (const z of boardZs) parts.push(boxPart('shelfBoard', vec3(frame.cx, frame.cy, z), boardSize));
  let tint = 0;
  for (const [level, count] of [
    [0, 3],
    [1, 2],
  ] as const) {
    const surfaceZ = boardZs[level]! - BOARD_THICKNESS / 2;
    const spacing = count === 3 ? CRATE_SPACING : CRATE_SPACING * 0.7;
    for (let index = 0; index < count; index++) {
      parts.push({
        batch: 'shelfCrate',
        shape: 'box',
        center: vec3(frame.cx + (index - (count - 1) / 2) * spacing, frame.cy, surfaceZ - CRATE_HEIGHT / 2),
        size: vec3(CRATE_LENGTH, CRATE_WIDTH, CRATE_HEIGHT),
        tint: tint % 3,
      });
      tint += 1;
    }
  }
  return parts;
}

/** 塔架：四条竖肋 + 每 1.5 m 一道方形横箍（4 根/道）+ 顶部警示灯 */
function towerParts(box: Aabb): VisualPart[] {
  const frame = frameOf(box);
  const parts: VisualPart[] = [];
  const ribSize = vec3(RIB_SECTION, RIB_SECTION, frame.height);
  for (const sx of [-1, 1]) {
    for (const sy of [-1, 1]) {
      parts.push(
        boxPart(
          'towerRib',
          vec3(frame.cx + sx * (frame.hx - RIB_SECTION / 2 - 0.01), frame.cy + sy * (frame.hy - RIB_SECTION / 2 - 0.01), frame.bottom - frame.height / 2),
          ribSize,
        ),
      );
    }
  }
  const alongX = vec3(frame.hx * 2 - BAND_THICKNESS, BAND_THICKNESS, BAND_DEPTH);
  const alongY = vec3(BAND_THICKNESS, frame.hy * 2 - BAND_THICKNESS, BAND_DEPTH);
  for (const fraction of BAND_LEVELS) {
    const z = frame.bottom - frame.height * fraction;
    for (const sy of [-1, 1]) parts.push(boxPart('towerBand', vec3(frame.cx, frame.cy + sy * (frame.hy - BAND_THICKNESS / 2), z), alongX));
    for (const sx of [-1, 1]) parts.push(boxPart('towerBand', vec3(frame.cx + sx * (frame.hx - BAND_THICKNESS / 2), frame.cy, z), alongY));
  }
  parts.push({
    batch: 'towerBeacon',
    shape: 'sphere',
    center: vec3(frame.cx, frame.cy, frame.top + BEACON_DIAMETER / 2),
    size: vec3(BEACON_DIAMETER, BEACON_DIAMETER, BEACON_DIAMETER),
  });
  return parts;
}

/** 管道：水平圆柱本体（轴向 NED x）+ 两端法兰 + 每 1 m 一道深色箍 */
function pipeParts(box: Aabb): VisualPart[] {
  const frame = frameOf(box);
  const axisZ = frame.bottom - frame.height / 2;
  const parts: VisualPart[] = [
    cylinderPart('pipeBody', vec3(frame.cx, frame.cy, axisZ), frame.hx * 2 - PIPE_BODY_INSET, PIPE_BODY_DIAMETER),
  ];
  for (const sx of [-1, 1]) {
    parts.push(
      cylinderPart('pipeFlange', vec3(frame.cx + sx * (frame.hx - PIPE_FLANGE_LENGTH / 2), frame.cy, axisZ), PIPE_FLANGE_LENGTH, frame.hy * 2),
    );
  }
  for (const x of [-1, 0, 1]) {
    parts.push(
      cylinderPart('pipeHoop', vec3(frame.cx + x * PIPE_HOOP_SPACING, frame.cy, axisZ), PIPE_HOOP_LENGTH, PIPE_HOOP_DIAMETER),
    );
  }
  return parts;
}

/** 门架：AABB 高度 > 1 m 判为立柱，否则为横梁；两者各带一条内侧发光条 */
function gateParts(box: Aabb, union: Frame): VisualPart[] {
  const frame = frameOf(box);
  if (frame.height > 1) {
    const innerY = frame.cy >= union.cy ? box.min.y + GLOW_THICKNESS / 2 : box.max.y - GLOW_THICKNESS / 2;
    return [
      boxPart('gatePost', vec3(frame.cx, frame.cy, frame.bottom - frame.height / 2), vec3(frame.hx * 2 - GATE_INSET, frame.hy * 2 - GATE_INSET, frame.height - GATE_INSET)),
      boxPart('gateGlow', vec3(frame.cx, innerY, frame.bottom - frame.height / 2), vec3(GLOW_THICKNESS, GLOW_THICKNESS, frame.height * 0.92)),
    ];
  }
  return [
    boxPart('gateLintel', vec3(frame.cx, frame.cy, frame.bottom - frame.height / 2), vec3(frame.hx * 2 - GATE_INSET, frame.hy * 2 - GATE_INSET, frame.height - GATE_INSET)),
    boxPart('gateGlow', vec3(frame.cx, frame.cy, frame.bottom - GLOW_THICKNESS / 2), vec3(GLOW_THICKNESS, frame.hy * 2 - 0.1, GLOW_THICKNESS)),
  ];
}

function unionFrame(obstacle: VisualObstacle): Frame {
  const boxes = obstacle.parts;
  const merged: Aabb = {
    min: vec3(
      Math.min(...boxes.map((box) => box.min.x)),
      Math.min(...boxes.map((box) => box.min.y)),
      Math.min(...boxes.map((box) => box.min.z)),
    ),
    max: vec3(
      Math.max(...boxes.map((box) => box.max.x)),
      Math.max(...boxes.map((box) => box.max.y)),
      Math.max(...boxes.map((box) => box.max.z)),
    ),
  };
  return frameOf(merged);
}

function buildLayout(obstacle: VisualObstacle): ObstacleVisualLayout {
  const union = unionFrame(obstacle);
  return {
    kind: obstacle.kind,
    aabbs: obstacle.parts,
    parts: obstacle.parts.flatMap((box) => buildForKind(obstacle.kind, box, union)),
  };
}

function buildForKind(kind: ObstacleKind, box: Aabb, union: Frame): VisualPart[] {
  switch (kind) {
    case 'shelf':
      return shelfParts(box);
    case 'tower':
      return towerParts(box);
    case 'pipe':
      return pipeParts(box);
    case 'ringGate':
      return gateParts(box, union);
  }
}

/** 每个障碍的构件与其所属 AABB（模块加载时算一次，渲染与测试共用） */
export const OBSTACLE_VISUAL_LAYOUT: readonly ObstacleVisualLayout[] = VISUAL_OBSTACLES.map(buildLayout);

/** 全部视觉构件（渲染层的实例来源） */
export const OBSTACLE_VISUAL_PARTS: readonly VisualPart[] = OBSTACLE_VISUAL_LAYOUT.flatMap((layout) => layout.parts);

/** 构件的视觉包围盒（NED AABB） */
export function partAabb(part: VisualPart): Aabb {
  return {
    min: vec3(part.center.x - part.size.x / 2, part.center.y - part.size.y / 2, part.center.z - part.size.z / 2),
    max: vec3(part.center.x + part.size.x / 2, part.center.y + part.size.y / 2, part.center.z + part.size.z / 2),
  };
}

/** 视觉包围盒是否落在给定 AABB 内（含 1e-9 容差） */
export function isPartInside(part: VisualPart, box: Aabb, epsilon = 1e-9): boolean {
  const bounds = partAabb(part);
  return (
    bounds.min.x >= box.min.x - epsilon &&
    bounds.max.x <= box.max.x + epsilon &&
    bounds.min.y >= box.min.y - epsilon &&
    bounds.max.y <= box.max.y + epsilon &&
    bounds.min.z >= box.min.z - epsilon &&
    bounds.max.z <= box.max.z + epsilon
  );
}

/** 包围盒三轴全长（保留 3 位小数，便于出表） */
export function dimsOf(box: Aabb): readonly number[] {
  return [box.max.x - box.min.x, box.max.y - box.min.y, box.max.z - box.min.z].map((value) => Number(value.toFixed(3)));
}

/** 越界清单：空数组即全部构件视觉不超出 AABB */
export function containmentViolations(): string[] {
  const violations: string[] = [];
  OBSTACLE_VISUAL_LAYOUT.forEach((layout, index) => {
    for (const part of layout.parts) {
      if (layout.aabbs.some((box) => isPartInside(part, box))) continue;
      violations.push(`障碍[${index}] ${layout.kind}/${part.batch} 越界：视觉 [${dimsOf(partAabb(part)).join(' × ')}] @ [${part.center.x}, ${part.center.y}, ${part.center.z}]`);
    }
  });
  return violations;
}

/** 同批合批：按 batch 分组（渲染层一组一个 InstancedMesh） */
export function groupVisualParts(parts: readonly VisualPart[] = OBSTACLE_VISUAL_PARTS): readonly PartGroup[] {
  const groups = new Map<PartBatch, VisualPart[]>();
  for (const part of parts) {
    const bucket = groups.get(part.batch);
    if (bucket) bucket.push(part);
    else groups.set(part.batch, [part]);
  }
  return [...groups.entries()].map(([batch, bucket]) => ({ batch, shape: bucket[0]!.shape, parts: bucket }));
}
