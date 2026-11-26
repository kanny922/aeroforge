/**
 * 物理 Worker（Vite 模块 Worker，独立线程，architecture §10 R1）。
 * 职责：主线程每渲染帧发 advance(targetTime)，本 Worker 把编队闭环推进到
 * 目标仿真时间并回传快照；主线程只读快照做插值渲染（宪法第 4 条）。
 * 相机 Worker 经 init 消息携带的 MessagePort 与本 Worker 直连，收领机真值
 * 采样（Camera.sample），不经主线程转发。
 */

import { createWorld, vec3, type Vec3, type World } from '@aeroforge/sim-core';
import { SENSOR_TICK } from '@aeroforge/control';
import { planMinSnap } from '@aeroforge/planning';
import { AircraftLoop } from '../core/aircraft.js';
import { loopingMinSnapReference } from '../core/looping-reference.js';
import { sampleReferencePath } from '../core/reference-path.js';
import type {
  CameraTruthMessage,
  ControllerKind,
  CourseKind,
  EstimatorKind,
  PhysicsInitPayload,
  PhysicsSnapshotMessage,
  PhysicsWorkerRequest,
} from '../core/protocol.js';

/** 单次 advance 的节拍预算（800 拍 = 2 s 仿真/帧）；超出部分记丢步，下帧补 */
const MAX_TICKS_PER_ADVANCE = 800;
/** 方形编队网格间距（航线 4 m 宽 + 1 m 间隙），m */
const FORMATION_SPACING = 5;
/** 航线高度（NED），m */
const COURSE_ALTITUDE = -2;

/**
 * 物理世界（炸机判定口径）：仅地面平面 z=0。
 * obstacles.ts 的 z 区间倒置已修复（min.z ≤ max.z，点测可按预期命中），
 * 但物理世界仍不接入障碍：货架顶面 z=−2 与航线高度重合，接入即 10 架编队
 * 必撞。待关卡航线抬升或货架降低后，再统一物理与视觉/相机世界。
 */
const PHYSICS_WORLD: World = createWorld([], 0);

interface WorkerConfig {
  seed: number;
  aircraftCount: number;
  course: CourseKind;
  controller: ControllerKind;
  estimator: EstimatorKind;
  windMean: Vec3;
}

let config: WorkerConfig = {
  seed: 1,
  aircraftCount: 1,
  course: 'square',
  controller: 'pid',
  estimator: 'ekf',
  windMean: vec3.ZERO_VEC3,
};
let aircraft: AircraftLoop[] = [];
let referencePath: Vec3[] = [];
let cameraPort: MessagePort | null = null;
let tickCount = 0;
let droppedSteps = 0;
let epoch = 0;

/** 编队偏移：id 0 领队原点；方形 3×3 网格；gate 沿东方向一字排开 */
function formationOffset(index: number, course: CourseKind): Vec3 {
  if (index === 0) return vec3.ZERO_VEC3;
  if (course === 'gate') return vec3.vec3(0, index * 2, 0);
  const column = ((index - 1) % 3) - 1;
  const row = Math.floor((index - 1) / 3) - 1;
  return vec3.vec3(column * FORMATION_SPACING, row * FORMATION_SPACING, 0);
}

/** 航线航点（编队平移版）；与 control.squareCourseTrajectory/gateCourseTrajectory 同形 */
function waypointsFor(course: CourseKind, offset: Vec3): Vec3[] {
  const shift = (x: number, y: number): Vec3 =>
    vec3.vec3(x + offset.x, y + offset.y, COURSE_ALTITUDE + offset.z);
  return course === 'square'
    ? [shift(0, 0), shift(4, 0), shift(4, 4), shift(0, 4), shift(0, 0)]
    : [shift(0, 0), shift(18, 0)];
}

function buildFleet(workerConfig: WorkerConfig): AircraftLoop[] {
  const loops: AircraftLoop[] = [];
  referencePath = [];
  for (let i = 0; i < workerConfig.aircraftCount; i++) {
    const offset = formationOffset(i, workerConfig.course);
    const trajectory = planMinSnap(waypointsFor(workerConfig.course, offset), {
      velocityMax: 2,
      accelerationMax: 3,
      minSegmentTime: 0.2,
    });
    if (i === 0) referencePath = sampleReferencePath(trajectory);
    loops.push(
      new AircraftLoop({
        id: i,
        seed: workerConfig.seed + i * 997,
        controller: workerConfig.controller,
        estimator: workerConfig.estimator,
        windMean: workerConfig.windMean,
        world: PHYSICS_WORLD,
        initialPosition: vec3.vec3(offset.x, offset.y, COURSE_ALTITUDE + offset.z),
        referenceOf: loopingMinSnapReference(trajectory),
      }),
    );
  }
  return loops;
}

function advance(targetTime: number): void {
  const targetTicks = Math.max(tickCount, Math.round(targetTime / SENSOR_TICK));
  const ticksBefore = tickCount;
  let budget = MAX_TICKS_PER_ADVANCE;
  while (tickCount < targetTicks && budget > 0) {
    for (const loop of aircraft) loop.tick();
    tickCount++;
    budget--;
  }
  const missed = targetTicks - tickCount;
  if (missed > 0) droppedSteps += Math.floor(missed / 2);
  const physicsSteps = Math.floor((tickCount + 1) / 2) - Math.floor((ticksBefore + 1) / 2);
  postSnapshot(physicsSteps);
}

function postSnapshot(physicsStepCount: number): void {
  const message: PhysicsSnapshotMessage = {
    type: 'snapshot',
    epoch,
    aircraft: aircraft.map((loop) => loop.snapshot()),
    stats: {
      simTime: tickCount * SENSOR_TICK,
      droppedSteps,
      physicsStepCount,
      referencePath,
    },
  };
  self.postMessage(message);
  sendTruthToCamera();
}

/** 领机真值直连相机 Worker（相机内部按 30 Hz 门控采样） */
function sendTruthToCamera(): void {
  if (!cameraPort || aircraft.length === 0) return;
  const message: CameraTruthMessage = { type: 'truth', state: aircraft[0]!.cameraState() };
  cameraPort.postMessage(message);
}

self.onmessage = (event: MessageEvent<PhysicsWorkerRequest>) => {
  const message = event.data;
  switch (message.type) {
    case 'init': {
      epoch = message.epoch;
      const payload: PhysicsInitPayload = message.payload;
      config = {
        seed: payload.seed,
        aircraftCount: payload.aircraftCount,
        course: payload.course,
        controller: payload.controller,
        estimator: payload.estimator,
        windMean: payload.windMean,
      };
      cameraPort = event.ports[0] ?? cameraPort;
      aircraft = buildFleet(config);
      tickCount = 0;
      droppedSteps = 0;
      postSnapshot(0);
      break;
    }
    case 'advance':
      if (message.epoch === epoch) advance(message.targetTime);
      break;
    case 'reset':
      // 主线程先加 epoch 再发 reset：采纳新世代即作废所有在途旧 advance/快照
      epoch = message.epoch;
      aircraft = buildFleet(config);
      tickCount = 0;
      droppedSteps = 0;
      postSnapshot(0);
      break;
    case 'setController':
      config.controller = message.kind;
      for (const loop of aircraft) loop.setControllerKind(message.kind);
      break;
    case 'setEstimator':
      config.estimator = message.kind;
      for (const loop of aircraft) loop.setEstimatorKind(message.kind);
      break;
    case 'setWind':
      config.windMean = message.meanWind;
      for (const loop of aircraft) loop.setWind(message.meanWind);
      break;
    case 'setManual':
      aircraft.find((loop) => loop.id === message.aircraftId)?.setManual(message.command);
      break;
    case 'setSensor':
      for (const loop of aircraft) loop.setSensorEnabled(message.sensor, message.enabled);
      break;
  }
};
