import { useEffect, useRef, type RefObject } from 'react';
import type { SimulationRuntime } from '../simulation/use-simulation.js';
import { useSimulationStore } from '../state/store.js';

/** 相机 Worker 的 RGB 帧预览，10Hz 绘制，不参与物理或三维渲染 */
export function CameraPreview({ runtimeRef }: { readonly runtimeRef: RefObject<SimulationRuntime | null> }) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const enabled = useSimulationStore((state) => state.cameraEnabled);
  useEffect(() => {
    if (!enabled) return;
    let frameId = 0;
    let previous = 0;
    const draw = (now: number): void => {
      const canvas = canvasRef.current;
      const frame = runtimeRef.current?.cameraFrame;
      if (canvas && frame && now - previous >= 100) {
        canvas.width = frame.width;
        canvas.height = frame.height;
        const context = canvas.getContext('2d');
        context?.putImageData(new ImageData(new Uint8ClampedArray(frame.rgb), frame.width, frame.height), 0, 0);
        previous = now;
      }
      frameId = requestAnimationFrame(draw);
    };
    frameId = requestAnimationFrame(draw);
    return () => cancelAnimationFrame(frameId);
  }, [enabled, runtimeRef]);
  if (!enabled) return null;
  return <div className="camera-preview"><div>CAM / RGB</div><canvas ref={canvasRef} aria-label="相机 Worker RGB 预览" /><span>语义与深度帧走独立 Worker</span></div>;
}
