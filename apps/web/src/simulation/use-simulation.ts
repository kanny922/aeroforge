/**
 * 仿真运行时（React 不进状态）：Worker 生命周期、快照环形缓冲、双 Worker 直连。
 * 主线程 rAF 只推进"目标仿真时间"，物理 Worker 异步回快照；R3F useFrame
 * 从 runtimeRef 读取并插值（宪法第 4 条：渲染不修改仿真状态）。
 */

import { useCallback, useEffect, useRef, type RefObject } from 'react';
import type { Vec3 } from '@aeroforge/sim-core';
import type { ManualCommand } from '@aeroforge/control';
import { nearestSnapshotIndex } from '../core/replay.js';
import { useSimulationStore } from '../state/store.js';
import { RingBuffer } from '../core/ring-buffer.js';
import type {
  AircraftSnapshot,
  CameraFrameMessage,
  CameraWorkerRequest,
  PhysicsInitPayload,
  PhysicsSnapshotMessage,
  PhysicsWorkerRequest,
} from '../core/protocol.js';

export interface SnapshotBatch {
  readonly aircraft: readonly AircraftSnapshot[];
  readonly time: number;
  readonly receivedAt: number;
  readonly referencePath: readonly Vec3[];
}

export interface SimulationRuntime {
  latest: SnapshotBatch | null;
  previous: SnapshotBatch | null;
  liveLatest: SnapshotBatch | null;
  livePrevious: SnapshotBatch | null;
  replayTime: number | null;
  history: RingBuffer<SnapshotBatch>;
  cameraFrame: CameraFrameMessage | null;
}

export interface SimulationControls {
  readonly runtimeRef: RefObject<SimulationRuntime | null>;
  readonly singleStep: () => void;
  readonly reset: () => void;
  readonly setManual: (command: ManualCommand | null) => void;
  readonly seek: (time: number) => void;
  readonly resumeLive: () => void;
}

declare global {
  interface Window {
    __debug: {
      fps: number;
      drawCalls: number;
      physicsHz: number;
      droppedSteps: number;
      cameraHz: number;
      cameraRes: string;
    };
  }
}

function initialPayload(state: ReturnType<typeof useSimulationStore.getState>): PhysicsInitPayload {
  return {
    seed: 20261125,
    aircraftCount: state.aircraftCount,
    course: state.course,
    controller: state.controller,
    estimator: state.estimator,
    windMean: { x: state.windMean, y: 0, z: 0 },
  };
}

export function useSimulation(): SimulationControls {
  const runtimeRef = useRef<SimulationRuntime | null>(null);
  const physicsWorkerRef = useRef<Worker | null>(null);
  const cameraWorkerRef = useRef<Worker | null>(null);
  const targetTimeRef = useRef(0);
  const pausedRef = useRef(false);
  const timeScaleRef = useRef(1);
  const epochRef = useRef(0);

  const course = useSimulationStore((state) => state.course);
  const aircraftCount = useSimulationStore((state) => state.aircraftCount);
  const controller = useSimulationStore((state) => state.controller);
  const estimator = useSimulationStore((state) => state.estimator);
  const windMean = useSimulationStore((state) => state.windMean);
  const timeScale = useSimulationStore((state) => state.timeScale);
  const paused = useSimulationStore((state) => state.paused);
  const cameraEnabled = useSimulationStore((state) => state.cameraEnabled);
  const cameraResolution = useSimulationStore((state) => state.cameraResolution);
  const sensors = useSimulationStore((state) => state.sensors);

  pausedRef.current = paused;
  timeScaleRef.current = timeScale;

  const post = useCallback((message: PhysicsWorkerRequest): void => {
    physicsWorkerRef.current?.postMessage(message);
  }, []);

  useEffect(() => {
    const runtime: SimulationRuntime = {
      latest: null,
      previous: null,
      liveLatest: null,
      livePrevious: null,
      replayTime: null,
      history: new RingBuffer<SnapshotBatch>(600),
      cameraFrame: null,
    };
    runtimeRef.current = runtime;
    const physics = new Worker(new URL('../physics/physics-worker.ts', import.meta.url), { type: 'module' });
    const camera = new Worker(new URL('../physics/camera-worker.ts', import.meta.url), { type: 'module' });
    physicsWorkerRef.current = physics;
    cameraWorkerRef.current = camera;
    const channel = new MessageChannel();

    physics.onmessage = (event: MessageEvent<PhysicsSnapshotMessage>) => {
      const message = event.data;
      if (message.type !== 'snapshot' || message.epoch !== epochRef.current) return;
      const previous = runtime.liveLatest;
      const latest: SnapshotBatch = {
        aircraft: message.aircraft,
        time: message.stats.simTime,
        receivedAt: performance.now(),
        referencePath: message.stats.referencePath,
      };
      runtime.livePrevious = previous;
      runtime.liveLatest = latest;
      if (runtime.replayTime === null) {
        runtime.previous = previous;
        runtime.latest = latest;
      }
      if (latest.time < historyTimeRef.current || latest.time - historyTimeRef.current >= 1 / 60) {
        runtime.history.push(latest);
        historyTimeRef.current = latest.time;
      }
      window.__debug = {
        ...window.__debug,
        droppedSteps: message.stats.droppedSteps,
      };
      physicsStepsRef.current += message.stats.physicsStepCount;
      simTimeRef.current = latest.time;
      droppedStepsRef.current = message.stats.droppedSteps;
      // 炸机统计：仅在数量变化时写 store（快照 ~200 Hz，避免每帧重渲染顶栏）
      const crashed = message.aircraft.filter((aircraft) => aircraft.crashed);
      if (crashed.length !== crashCountRef.current) {
        crashCountRef.current = crashed.length;
        useSimulationStore.setState({
          crash: crashed.length === 0
            ? null
            : { count: crashed.length, impactSpeed: Math.max(...crashed.map((aircraft) => aircraft.impactSpeed)) },
        });
      }
    };
    camera.onmessage = (event: MessageEvent<CameraFrameMessage>) => {
      runtime.cameraFrame = event.data;
      cameraFramesRef.current++;
    };
    physics.onerror = (event) => console.error('物理 Worker:', event.message);
    camera.onerror = (event) => console.error('相机 Worker:', event.message);

    const state = useSimulationStore.getState();
    physics.postMessage({ type: 'init', epoch: epochRef.current, payload: initialPayload(state) }, [channel.port2]);
    camera.postMessage({ type: 'init' }, [channel.port1]);
    camera.postMessage({ type: 'setEnabled', enabled: state.cameraEnabled } satisfies CameraWorkerRequest);
    camera.postMessage({ type: 'setResolution', width: state.cameraResolution, height: (state.cameraResolution * 3) / 4 } satisfies CameraWorkerRequest);

    let frameId = 0;
    let previousTime = performance.now();
    let statsStart = previousTime;
    let frameCount = 0;
    const animate = (now: number): void => {
      const elapsed = Math.min(0.25, (now - previousTime) / 1000);
      previousTime = now;
      frameCount++;
      if (!pausedRef.current) {
        targetTimeRef.current += elapsed * timeScaleRef.current;
        physics.postMessage({ type: 'advance', epoch: epochRef.current, targetTime: targetTimeRef.current });
      }
      if (now - statsStart >= 500) {
        const seconds = (now - statsStart) / 1000;
        const fps = frameCount / seconds;
        const physicsHz = physicsStepsRef.current / seconds;
        const cameraHz = cameraFramesRef.current / seconds;
        const patch = {
          fps,
          physicsHz,
          simTime: simTimeRef.current,
          droppedSteps: droppedStepsRef.current,
          cameraHz,
          cameraResolution: stateRef.current.cameraEnabled
            ? `${stateRef.current.cameraResolution}×${(stateRef.current.cameraResolution * 3) / 4}`
            : 'OFF',
        };
        useSimulationStore.setState((current) => ({ stats: { ...current.stats, ...patch } }));
        window.__debug = {
          fps,
          drawCalls: useSimulationStore.getState().stats.drawCalls,
          physicsHz,
          droppedSteps: droppedStepsRef.current,
          cameraHz,
          cameraRes: patch.cameraResolution,
        };
        statsStart = now;
        frameCount = 0;
        physicsStepsRef.current = 0;
        cameraFramesRef.current = 0;
      }
      frameId = requestAnimationFrame(animate);
    };
    frameId = requestAnimationFrame(animate);

    return () => {
      cancelAnimationFrame(frameId);
      channel.port1.close();
      channel.port2.close();
      physics.terminate();
      camera.terminate();
      physicsWorkerRef.current = null;
      cameraWorkerRef.current = null;
      runtimeRef.current = null;
    };
  }, []);

  const physicsStepsRef = useRef(0);
  const cameraFramesRef = useRef(0);
  const simTimeRef = useRef(0);
  const droppedStepsRef = useRef(0);
  const crashCountRef = useRef(0);
  const historyTimeRef = useRef(-Infinity);
  const stateRef = useRef(useSimulationStore.getState());
  stateRef.current = useSimulationStore.getState();

  useEffect(() => {
    const payload = initialPayload(useSimulationStore.getState());
    epochRef.current++;
    targetTimeRef.current = 0;
    if (runtimeRef.current) {
      runtimeRef.current.latest = null;
      runtimeRef.current.previous = null;
      runtimeRef.current.liveLatest = null;
      runtimeRef.current.livePrevious = null;
      runtimeRef.current.replayTime = null;
      runtimeRef.current.history.clear();
      historyTimeRef.current = -Infinity;
      crashCountRef.current = 0;
      useSimulationStore.setState({ replayTime: null, crash: null });
    }
    post({ type: 'init', epoch: epochRef.current, payload });
  }, [course, aircraftCount, post]);

  useEffect(() => post({ type: 'setController', kind: controller }), [controller, post]);
  useEffect(() => post({ type: 'setEstimator', kind: estimator }), [estimator, post]);
  useEffect(() => post({ type: 'setWind', meanWind: { x: windMean, y: 0, z: 0 } }), [windMean, post]);
  useEffect(() => {
    for (const sensor of ['gps', 'barometer', 'magnetometer'] as const) {
      post({ type: 'setSensor', sensor, enabled: sensors[sensor] });
    }
  }, [sensors, post]);
  useEffect(() => {
    cameraWorkerRef.current?.postMessage({ type: 'setEnabled', enabled: cameraEnabled } satisfies CameraWorkerRequest);
  }, [cameraEnabled]);
  useEffect(() => {
    cameraWorkerRef.current?.postMessage({
      type: 'setResolution',
      width: cameraResolution,
      height: (cameraResolution * 3) / 4,
    } satisfies CameraWorkerRequest);
  }, [cameraResolution]);

  const setManual = useCallback((command: ManualCommand | null): void => {
    post({ type: 'setManual', aircraftId: 0, command });
  }, [post]);

  const seek = useCallback((time: number): void => {
    const runtime = runtimeRef.current;
    if (!runtime) return;
    const history = runtime.history.toArray();
    const index = nearestSnapshotIndex(history, time);
    const selected = history[index];
    if (!selected) return;
    runtime.latest = selected;
    runtime.previous = history[Math.max(0, index - 1)] ?? selected;
    runtime.replayTime = selected.time;
    useSimulationStore.setState({ replayTime: selected.time, paused: true });
  }, []);

  const resumeLive = useCallback((): void => {
    const runtime = runtimeRef.current;
    if (!runtime) return;
    runtime.latest = runtime.liveLatest;
    runtime.previous = runtime.livePrevious;
    runtime.replayTime = null;
    // 进入回放时 seek 会暂停物理，返回实时必须同时解除暂停
    useSimulationStore.setState({ replayTime: null, paused: false });
  }, []);

  const singleStep = useCallback((): void => {
    const runtime = runtimeRef.current;
    if (runtime?.replayTime !== null && runtime?.replayTime !== undefined) {
      seek(runtime.replayTime + 0.01);
      return;
    }
    targetTimeRef.current += 0.01;
    post({ type: 'advance', epoch: epochRef.current, targetTime: targetTimeRef.current });
  }, [post, seek]);

  const reset = useCallback((): void => {
    epochRef.current++;
    targetTimeRef.current = 0;
    historyTimeRef.current = -Infinity;
    const runtime = runtimeRef.current;
    if (runtime) {
      runtime.latest = null;
      runtime.previous = null;
      runtime.liveLatest = null;
      runtime.livePrevious = null;
      runtime.replayTime = null;
      runtime.history.clear();
    }
    useSimulationStore.setState({ replayTime: null, crash: null });
    crashCountRef.current = 0;
    post({ type: 'reset', epoch: epochRef.current });
  }, [post]);

  return { runtimeRef, singleStep, reset, setManual, seek, resumeLive };
}
