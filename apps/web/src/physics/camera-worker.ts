/**
 * 相机 Worker（独立线程，architecture §10 R1：相机与物理分离、允许降帧）。
 * 经 init 传输的 MessagePort 直连物理 Worker 收领机真值（不走主线程），
 * 用 sensors.Camera 逐像素射线求交（sim-core world.raycast）产深度/RGB/语义。
 * 默认分辨率 160×120（实测 1.9 ms/帧），可选 320×240；无视觉任务时主线程
 * 发 setEnabled(false) 挂起采样（默认关相机省核）。
 */

import { createPrng, createWorld } from '@aeroforge/sim-core';
import { Camera, type CameraMeasurement } from '@aeroforge/sensors';
import { obstacleAabbs } from '../core/obstacles.js';
import type { CameraTruthMessage, CameraWorkerRequest } from '../core/protocol.js';

const DEFAULT_WIDTH = 160;
const DEFAULT_HEIGHT = 120;

let camera: Camera | null = null;
let width = DEFAULT_WIDTH;
let height = DEFAULT_HEIGHT;
let enabled = false;

function rebuild(): void {
  camera = new Camera({
    prng: createPrng(1009),
    world: createWorld(obstacleAabbs()),
    width,
    height,
  });
}

function handleTruth(message: CameraTruthMessage): void {
  if (!enabled || !camera) return;
  const measurement: CameraMeasurement | null = camera.sample(message.state, message.state.time);
  if (measurement) {
    // Window.postMessage 与 Worker 重载不同：显式按 Worker 重载调用（transfer 第二参）
    const scope = self as unknown as {
      postMessage(message: unknown, options: { transfer: Transferable[] }): void;
    };
    scope.postMessage(
      {
        type: 'cameraFrame',
        time: measurement.time,
        width: measurement.width,
        height: measurement.height,
        rgb: measurement.rgb,
        depth: measurement.depth,
        semantic: measurement.semantic,
      },
      { transfer: [measurement.rgb.buffer, measurement.depth.buffer, measurement.semantic.buffer] },
    );
  }
}

self.onmessage = (event: MessageEvent<CameraWorkerRequest>) => {
  const port = event.ports[0];
  if (port) port.onmessage = (portEvent: MessageEvent<CameraTruthMessage>) => handleTruth(portEvent.data);
  switch (event.data.type) {
    case 'setResolution':
      if (event.data.width !== width || event.data.height !== height) {
        width = event.data.width;
        height = event.data.height;
        rebuild();
      }
      break;
    case 'setEnabled':
      enabled = event.data.enabled;
      break;
    case 'init':
      rebuild();
      break;
  }
};
