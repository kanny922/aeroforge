import { useEffect, useRef, type RefObject } from 'react';
import type { SimulationRuntime } from '../simulation/use-simulation.js';
import type { Vec3 } from '@aeroforge/sim-core';
import { obstacleAabbs } from '../core/obstacles.js';

function prepareCanvas(canvas: HTMLCanvasElement): CanvasRenderingContext2D | null {
  const ratio = Math.min(2, window.devicePixelRatio || 1);
  const width = Math.round(canvas.clientWidth * ratio);
  const height = Math.round(canvas.clientHeight * ratio);
  if (canvas.width !== width || canvas.height !== height) {
    canvas.width = width;
    canvas.height = height;
  }
  const context = canvas.getContext('2d');
  if (!context) return null;
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  context.clearRect(0, 0, canvas.clientWidth, canvas.clientHeight);
  return context;
}

function drawPath(context: CanvasRenderingContext2D, points: readonly Vec3[], project: (point: Vec3) => readonly [number, number], color: string, dashed = false): void {
  if (points.length < 2) return;
  context.strokeStyle = color;
  context.lineWidth = 1.2;
  context.setLineDash(dashed ? [4, 4] : []);
  context.beginPath();
  points.forEach((point, index) => {
    const [x, y] = project(point);
    if (index === 0) context.moveTo(x, y);
    else context.lineTo(x, y);
  });
  context.stroke();
  context.setLineDash([]);
}

export function MiniMap({ runtimeRef }: { readonly runtimeRef: RefObject<SimulationRuntime | null> }) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  useEffect(() => {
    let frameId = 0;
    let previous = 0;
    const draw = (now: number): void => {
      if (now - previous >= 50 && canvasRef.current) {
        const context = prepareCanvas(canvasRef.current);
        const runtime = runtimeRef.current;
        if (context && runtime?.latest) {
          const width = canvasRef.current.clientWidth;
          const height = canvasRef.current.clientHeight;
          const path = runtime.latest.referencePath;
          const history = runtime.history.toArray();
          const truthTrail = history.map((batch) => batch.aircraft[0]?.truth.position).filter((point): point is Vec3 => point !== undefined);
          const points = [...path, ...truthTrail];
          const minX = Math.min(...points.map((point) => point.x)) - 2;
          const maxX = Math.max(...points.map((point) => point.x)) + 2;
          const minY = Math.min(...points.map((point) => point.y)) - 2;
          const maxY = Math.max(...points.map((point) => point.y)) + 2;
          const scale = Math.min((width - 20) / (maxX - minX), (height - 20) / (maxY - minY));
          const project = (point: Vec3): readonly [number, number] => [
            width / 2 + (point.x - (minX + maxX) / 2) * scale,
            height / 2 - (point.y - (minY + maxY) / 2) * scale,
          ];
          context.strokeStyle = '#1f343d';
          context.lineWidth = .5;
          for (let x = 10; x < width; x += 20) { context.beginPath(); context.moveTo(x, 0); context.lineTo(x, height); context.stroke(); }
          for (let y = 10; y < height; y += 20) { context.beginPath(); context.moveTo(0, y); context.lineTo(width, y); context.stroke(); }
          context.fillStyle = '#33434a';
          for (const box of obstacleAabbs()) {
            const center = { x: (box.min.x + box.max.x) / 2, y: (box.min.y + box.max.y) / 2, z: 0 };
            const [x, y] = project(center);
            context.fillRect(x - (box.max.x - box.min.x) * scale / 2, y - (box.max.y - box.min.y) * scale / 2, (box.max.x - box.min.x) * scale, (box.max.y - box.min.y) * scale);
          }
          drawPath(context, path, project, '#53dbc7', true);
          drawPath(context, truthTrail, project, '#f4b740');
          for (const aircraft of runtime.latest.aircraft) {
            const [x, y] = project(aircraft.truth.position);
            context.fillStyle = aircraft.id === 0 ? '#f4b740' : '#76a9fa';
            context.fillRect(x - 1.5, y - 1.5, 3, 3);
          }
        }
        previous = now;
      }
      frameId = requestAnimationFrame(draw);
    };
    frameId = requestAnimationFrame(draw);
    return () => cancelAnimationFrame(frameId);
  }, [runtimeRef]);
  return (
    <div className="minimap-panel hud-panel">
      <div className="hud-title">MAP / 北向上</div>
      <canvas ref={canvasRef} aria-label="规划轨迹、已飞轨迹和十架无人机小地图" />
      <div className="map-legend"><span><i className="planned" />规划</span><span><i className="flown" />已飞</span><span>N ↑</span></div>
    </div>
  );
}
