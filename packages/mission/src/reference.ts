/**
 * 关卡参考轨迹：把 LevelSpec 的 course 展开为可微参考 p(t)（位置/速度/加速度/jerk/偏航）。
 * 物理含义：course=hover 为定点悬停；square 为 4×4 m 方形闭环；gate 为按门中心
 * 串联的直线穿门；waypoints 为按航点表飞行，带 holdTime 的航点插入定点悬停相位。
 * 轨迹由 planning 的 min-snap（7 阶、C0–C4 连续）生成，分段窗口用于失败定位；
 * 编队（formation）通过沿 x 平移同一参考实现（间距 spacing，中心对称）。
 * 偏航：速度模长 > 0.05 m/s 时沿速度方向（yawRate 用解析式 (vx·ay−vy·ax)/|v_xy|²），
 * 否则保持该段巡航方向（无状态，保证任意时刻求值结果一致）。
 * 参考：Mellinger & Kumar 2011；docs/spec.md §11。
 */

import { GATE_CENTER_Z } from './geometry.js';
import { vec3 } from '@aeroforge/sim-core';
import type { Vec3 } from '@aeroforge/sim-core';
import { planMinSnap, type MinSnapTrajectory } from '@aeroforge/planning';
import type { LevelSpec, Vec3Tuple } from './types.js';

export interface MissionReferenceSample {
  readonly position: Vec3;
  readonly velocity: Vec3;
  readonly acceleration: Vec3;
  readonly jerk: Vec3;
  /** 偏航角，rad（NED 系，绕 z 轴） */
  readonly yaw: number;
  /** 偏航角速率，rad/s（解析微分） */
  readonly yawRate: number;
}

export interface ReferenceWindow {
  readonly index: number;
  readonly start: number;
  readonly end: number;
  readonly label: string;
}

export interface MissionReference {
  /** 参考总时长，s */
  readonly duration: number;
  /** 起点（t=0）与终点位置，NED */
  readonly start: Vec3;
  readonly goal: Vec3;
  readonly windows: readonly ReferenceWindow[];
  evaluate(time: number): MissionReferenceSample;
  /** 时刻所属分段窗口下标（失败定位用） */
  windowAt(time: number): number;
}

type Phase =
  | { readonly kind: 'static'; readonly start: number; readonly end: number; readonly position: Vec3; readonly label: string }
  | {
      readonly kind: 'move';
      readonly start: number;
      readonly end: number;
      readonly trajectory: MinSnapTrajectory;
      /** 该段在整条轨迹内部的时间偏移（段起点在 trajectory 上的时刻） */
      readonly trajectoryStart: number;
      readonly label: string;
    }
  | { readonly kind: 'hold'; readonly start: number; readonly end: number; readonly position: Vec3; readonly yaw: number; readonly label: string };

const SPEED_YAW_EPSILON = 0.05;
const SQUARE_ALTITUDE = -2;

function toVec3(tuple: Vec3Tuple, offsetX = 0): Vec3 {
  return vec3.vec3(tuple[0] + offsetX, tuple[1], tuple[2]);
}

function shift(point: Vec3, offsetX: number): Vec3 {
  return vec3.vec3(point.x + offsetX, point.y, point.z);
}

function minSnap(points: readonly Vec3[]): MinSnapTrajectory {
  return planMinSnap(points, { velocityMax: 2, accelerationMax: 3, minSegmentTime: 0.2 });
}

/** 把整条 min-snap 轨迹按段拆成相位（标签由 segmentLabels 给出） */
function pushTrajectoryPhases(phases: Phase[], trajectory: MinSnapTrajectory, begin: number, labels: readonly string[]): number {
  let time = begin;
  let trajectoryStart = 0;
  for (let segment = 0; segment < trajectory.segmentTimes.length; segment++) {
    const duration = trajectory.segmentTimes[segment]!;
    const end = time + duration;
    phases.push({ kind: 'move', start: time, end, trajectory, trajectoryStart, label: labels[segment] ?? `段 ${segment + 1}` });
    time = end;
    trajectoryStart += duration;
  }
  return time;
}

function buildHover(level: LevelSpec, offsetX: number): Phase[] {
  const position = vec3.vec3(offsetX, 0, SQUARE_ALTITUDE);
  return [{ kind: 'static', start: 0, end: level.durationSeconds, position, label: '悬停' }];
}

const SQUARE_POINTS: readonly Vec3Tuple[] = [
  [0, 0, SQUARE_ALTITUDE],
  [4, 0, SQUARE_ALTITUDE],
  [4, 4, SQUARE_ALTITUDE],
  [0, 4, SQUARE_ALTITUDE],
  [0, 0, SQUARE_ALTITUDE],
];

function buildSquare(offsetX: number): Phase[] {
  const trajectory = minSnap(SQUARE_POINTS.map((point) => toVec3(point, offsetX)));
  return segmentPhases(trajectory, ['边 1', '边 2', '边 3', '边 4']);
}

function segmentPhases(trajectory: MinSnapTrajectory, labels: readonly string[]): Phase[] {
  const phases: Phase[] = [];
  pushTrajectoryPhases(phases, trajectory, 0, labels);
  return phases;
}

/** 门中心 x：取关卡中 ringGate 障碍；没有则内置 5 门 x=4..16 */
function gateCenterXs(level: LevelSpec): number[] {
  const xs = level.obstacles.filter((obstacle) => obstacle.kind === 'ringGate').map((gate) => gate.center[0]);
  if (xs.length > 0) return [...new Set(xs)].sort((a, b) => a - b);
  return [4, 7, 10, 13, 16];
}

function buildGate(level: LevelSpec, offsetX: number): Phase[] {
  const centers = gateCenterXs(level);
  const startX = centers[0]! - 4;
  const endX = centers[centers.length - 1]! + 4;
  const z = GATE_CENTER_Z;
  const points: Vec3[] = [vec3.vec3(startX + offsetX, 0, z)];
  for (const x of centers) points.push(vec3.vec3(x + offsetX, 0, z));
  points.push(vec3.vec3(endX + offsetX, 0, z));
  // 6 段：起点→门1、门 i→门 i+1、门5→终点；段标签按到达的门命名
  const labels = [...centers.map((_, index) => `穿门 ${index + 1}`), '退出'];
  return segmentPhases(minSnap(points), labels);
}

/**
 * 航点课程：holdTime > 0 的航点插入定点悬停；相邻两次悬停之间用一条
 * min-snap 轨迹串联（内部航点连续通过，不强制停转）。
 */
function buildWaypoints(level: LevelSpec, offsetX: number): Phase[] {
  const waypoints = level.waypoints ?? [];
  if (waypoints.length < 2) throw new Error(`关卡 ${level.id}：course=waypoints 需要至少 2 个航点`);
  const phases: Phase[] = [];
  let time = 0;
  let runStart = 0;
  const lastIndex = waypoints.length - 1;
  for (let index = 1; index <= lastIndex; index++) {
    const waypoint = waypoints[index]!;
    const shouldStop = (waypoint.holdTime ?? 0) > 0 || index === lastIndex;
    if (!shouldStop) continue;
    if (index > runStart) {
      const points = waypoints.slice(runStart, index + 1).map((spec) => toVec3(spec.p, offsetX));
      const trajectory = minSnap(points);
      const labels = points.slice(1).map((_, segment) => `航点 ${runStart + segment + 2}`);
      time = pushTrajectoryPhases(phases, trajectory, time, labels);
    }
    const holdTime = waypoint.holdTime ?? 0;
    const position = toVec3(waypoint.p, offsetX);
    const yaw = waypoint.yaw ?? 0;
    if (holdTime > 0) {
      phases.push({ kind: 'hold', start: time, end: time + holdTime, position, yaw, label: `悬停 ${index + 1}` });
      time += holdTime;
    }
    runStart = index;
  }
  if (phases.length === 0) {
    const trajectory = minSnap(waypoints.map((spec) => toVec3(spec.p, offsetX)));
    time = pushTrajectoryPhases(phases, trajectory, 0, waypoints.slice(1).map((_, i) => `航点 ${i + 2}`));
  }
  return phases;
}

function buildPhases(level: LevelSpec, offsetX: number): Phase[] {
  switch (level.course) {
    case 'hover':
      return buildHover(level, offsetX);
    case 'square':
      return buildSquare(offsetX);
    case 'gate':
      return buildGate(level, offsetX);
    case 'waypoints':
      return buildWaypoints(level, offsetX);
  }
}

function phaseEndPosition(phase: Phase): Vec3 {
  if (phase.kind === 'move') return phase.trajectory.evaluate(phase.trajectory.duration).position;
  return phase.position;
}

/** 段内静态偏航角：无速度时保持该段中点的巡航方向，避免起点 yaw 跳变 */
function cruiseYaw(trajectory: MinSnapTrajectory): number {
  const evaluation = trajectory.evaluate(trajectory.duration / 2);
  return Math.atan2(evaluation.velocity.y, evaluation.velocity.x);
}

function yawOf(velocity: Vec3, fallback: number): { yaw: number; yawRate: number } {
  const planarSpeedSquared = velocity.x * velocity.x + velocity.y * velocity.y;
  if (Math.sqrt(planarSpeedSquared) < SPEED_YAW_EPSILON) return { yaw: fallback, yawRate: 0 };
  return { yaw: Math.atan2(velocity.y, velocity.x), yawRate: 0 };
}

/** 解析 yawRate：d/dt atan2(vy, vx) = (vx·ay − vy·ax) / (vx² + vy²) */
function analyticYawRate(velocity: Vec3, acceleration: Vec3): number {
  const denominator = velocity.x * velocity.x + velocity.y * velocity.y;
  if (denominator < SPEED_YAW_EPSILON * SPEED_YAW_EPSILON) return 0;
  return (velocity.x * acceleration.y - velocity.y * acceleration.x) / denominator;
}

/** 生成参考轨迹（formation 的第 i 架按 offsetX 平移；单机 offsetX=0） */
export function createMissionReference(level: LevelSpec, offsetX = 0): MissionReference {
  const phases = buildPhases(level, offsetX);
  const duration = phases[phases.length - 1]!.end;
  const windows: ReferenceWindow[] = phases.map((phase, index) => ({
    index,
    start: phase.start,
    end: phase.end,
    label: phase.label,
  }));
  const cruiseYaws = new Map<Phase, number>();
  for (const phase of phases) {
    if (phase.kind === 'move') cruiseYaws.set(phase, cruiseYaw(phase.trajectory));
  }
  const staticEvaluator = (position: Vec3, yaw: number): MissionReferenceSample => ({
    position,
    velocity: vec3.ZERO_VEC3,
    acceleration: vec3.ZERO_VEC3,
    jerk: vec3.ZERO_VEC3,
    yaw,
    yawRate: 0,
  });
  const evaluate = (time: number): MissionReferenceSample => {
    if (time <= 0) return evaluateAt(phases[0]!, 0);
    if (time >= duration) return evaluateAt(phases[phases.length - 1]!, phases[phases.length - 1]!.end);
    let low = 0;
    let high = phases.length - 1;
    while (low < high) {
      const mid = (low + high) >> 1;
      if (phases[mid]!.end < time) low = mid + 1;
      else high = mid;
    }
    return evaluateAt(phases[low]!, time);
  };
  const evaluateAt = (phase: Phase, time: number): MissionReferenceSample => {
    if (phase.kind === 'static') return staticEvaluator(phase.position, 0);
    if (phase.kind === 'hold') return staticEvaluator(phase.position, phase.yaw);
    const local = Math.max(0, Math.min(phase.trajectory.duration, phase.trajectoryStart + (time - phase.start)));
    const evaluation = phase.trajectory.evaluate(local);
    const fallback = cruiseYaws.get(phase) ?? 0;
    const { yaw } = yawOf(evaluation.velocity, fallback);
    return {
      position: evaluation.position,
      velocity: evaluation.velocity,
      acceleration: evaluation.acceleration,
      jerk: evaluation.jerk,
      yaw,
      yawRate: analyticYawRate(evaluation.velocity, evaluation.acceleration),
    };
  };
  return {
    duration,
    start: evaluate(0).position,
    goal: phaseEndPosition(phases[phases.length - 1]!),
    windows,
    evaluate,
    windowAt(time: number): number {
      for (const window of windows) if (time >= window.start && time < window.end) return window.index;
      return windows.length - 1;
    },
  };
}

/** 编队偏移：第 i 架（共 count 架）沿 x 的偏移，中心对称 */
export function formationOffset(index: number, count: number, spacing: number): number {
  return (index - (count - 1) / 2) * spacing;
}

/** 关卡实际参与评分的飞行器数量（formation 缺省 1） */
export function aircraftCount(level: LevelSpec): number {
  return level.formation?.count ?? 1;
}

/** 按编队序号生成参考（编号越界抛错，避免静默错位） */
export function referenceForAircraft(level: LevelSpec, index = 0): MissionReference {
  const count = aircraftCount(level);
  if (index < 0 || index >= count) throw new Error(`飞行器编号 ${index} 超出编队规模 ${count}`);
  const spacing = level.formation?.spacing ?? 0;
  return createMissionReference(level, formationOffset(index, count, spacing));
}

/** 起点位置（用于构造仿真初始状态）；单机取 offset 0 */
export function missionStartPosition(level: LevelSpec, offsetX = 0): Vec3 {
  return createMissionReference(level, offsetX).start;
}

/** 悬停参考（保持初始位置）：用于 hover 课程或调试 */
export function hoverReference(position: Vec3, duration: number): MissionReference {
  const phase: Phase = { kind: 'static', start: 0, end: duration, position, label: '悬停' };
  return {
    duration,
    start: position,
    goal: position,
    windows: [{ index: 0, start: 0, end: duration, label: '悬停' }],
    evaluate: () => ({
      position,
      velocity: vec3.ZERO_VEC3,
      acceleration: vec3.ZERO_VEC3,
      jerk: vec3.ZERO_VEC3,
      yaw: 0,
      yawRate: 0,
    }),
    windowAt: () => 0,
  };
}