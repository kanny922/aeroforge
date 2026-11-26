/**
 * Zustand 仅存 UI 配置与低频统计；仿真状态只走 Worker 快照 + ref（宪法第 4 条）。
 * 配置修改经 useSimulation 转发给 Worker；绝不在主线程重建动力学状态。
 */

import { create } from 'zustand';
import type { ControllerKind, CourseKind, EstimatorKind } from '../core/protocol.js';

export type CameraMode = 'follow' | 'free' | 'nose';
export type TerrainMode = 'flat' | 'terrain';
export type TimeOfDay = 'day' | 'night';

export interface SimulationStats {
  readonly fps: number;
  readonly physicsHz: number;
  readonly simTime: number;
  readonly droppedSteps: number;
  readonly drawCalls: number;
  readonly cameraHz: number;
  readonly cameraResolution: string;
}

interface SimulationUiState {
  course: CourseKind;
  aircraftCount: number;
  controller: ControllerKind;
  estimator: EstimatorKind;
  windMean: number;
  timeScale: number;
  paused: boolean;
  replayTime: number | null;
  cameraMode: CameraMode;
  cameraEnabled: boolean;
  cameraResolution: 160 | 320;
  terrainMode: TerrainMode;
  timeOfDay: TimeOfDay;
  sensors: { gps: boolean; barometer: boolean; magnetometer: boolean };
  /** 编队炸机统计（无炸机为 null；impactSpeed 取首架撞击速度） */
  crash: { count: number; impactSpeed: number } | null;
  stats: SimulationStats;
  setCourse: (course: CourseKind) => void;
  setAircraftCount: (count: number) => void;
  setController: (kind: ControllerKind) => void;
  setEstimator: (kind: EstimatorKind) => void;
  setWindMean: (speed: number) => void;
  setTimeScale: (scale: number) => void;
  setPaused: (paused: boolean) => void;
  setReplayTime: (time: number | null) => void;
  setCameraMode: (mode: CameraMode) => void;
  setCameraEnabled: (enabled: boolean) => void;
  setCameraResolution: (resolution: 160 | 320) => void;
  setTerrainMode: (mode: TerrainMode) => void;
  setTimeOfDay: (time: TimeOfDay) => void;
  setSensor: (sensor: 'gps' | 'barometer' | 'magnetometer', enabled: boolean) => void;
  setCrash: (crash: { count: number; impactSpeed: number } | null) => void;
  setStats: (patch: Partial<SimulationStats>) => void;
}

const initialStats: SimulationStats = {
  fps: 0,
  physicsHz: 0,
  simTime: 0,
  droppedSteps: 0,
  drawCalls: 0,
  cameraHz: 0,
  cameraResolution: 'OFF',
};

export const useSimulationStore = create<SimulationUiState>((set) => ({
  course: 'square',
  aircraftCount: 1,
  controller: 'pid',
  estimator: 'ekf',
  windMean: 0,
  timeScale: 1,
  paused: false,
  replayTime: null,
  cameraMode: 'follow',
  cameraEnabled: false,
  cameraResolution: 160,
  terrainMode: 'flat',
  timeOfDay: 'day',
  sensors: { gps: true, barometer: true, magnetometer: true },
  crash: null,
  stats: initialStats,
  setCourse: (course) => set({ course }),
  setAircraftCount: (count) => set({ aircraftCount: Math.max(1, Math.min(10, Math.round(count))) }),
  setController: (controller) => set({ controller }),
  setEstimator: (estimator) => set({ estimator }),
  setWindMean: (windMean) => set({ windMean }),
  setTimeScale: (timeScale) => set({ timeScale }),
  setPaused: (paused) => set({ paused }),
  setReplayTime: (replayTime) => set({ replayTime }),
  setCameraMode: (cameraMode) => set({ cameraMode }),
  setCameraEnabled: (cameraEnabled) => set({ cameraEnabled }),
  setCameraResolution: (cameraResolution) => set({ cameraResolution }),
  setTerrainMode: (terrainMode) => set({ terrainMode }),
  setTimeOfDay: (timeOfDay) => set({ timeOfDay }),
  setSensor: (sensor, enabled) => set((state) => ({ sensors: { ...state.sensors, [sensor]: enabled } })),
  setCrash: (crash) => set({ crash }),
  setStats: (patch) => set((state) => ({ stats: { ...state.stats, ...patch } })),
}));
