import { useEffect, useRef, type RefObject } from 'react';
import type { SimulationRuntime } from '../simulation/use-simulation.js';

interface Series {
  readonly values: readonly number[];
  readonly color: string;
  readonly dashed?: boolean;
}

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

function drawSeries(context: CanvasRenderingContext2D, series: Series, left: number, top: number, width: number, height: number, min: number, max: number): void {
  const count = series.values.length;
  if (count < 2) return;
  context.save();
  context.beginPath();
  context.rect(left, top, width, height);
  context.clip();
  context.strokeStyle = series.color;
  context.lineWidth = 1;
  context.setLineDash(series.dashed ? [3, 3] : []);
  context.beginPath();
  series.values.forEach((value, index) => {
    const x = left + index / (count - 1) * width;
    const y = top + height - (value - min) / Math.max(1e-9, max - min) * height;
    if (index === 0) context.moveTo(x, y);
    else context.lineTo(x, y);
  });
  context.stroke();
  context.restore();
}

function leaderHistory(runtime: SimulationRuntime | null) {
  const history = runtime?.history.toArray() ?? [];
  const stride = Math.max(1, Math.floor(history.length / 240));
  return history.filter((_, index) => index % stride === 0).map((batch) => batch.aircraft[0]).filter((aircraft) => aircraft !== undefined);
}

function drawPositionChart(context: CanvasRenderingContext2D, aircraft: ReturnType<typeof leaderHistory>, top: number, width: number): void {
  const colors = ['#53dbc7', '#76a9fa', '#f4b740'];
  const axes = ['x', 'y', 'z'] as const;
  context.fillStyle = '#7f919d';
  context.font = '9px ui-monospace, monospace';
  context.fillText('位置 / m', 8, top + 10);
  axes.forEach((axis, index) => {
    const truth = aircraft.map((sample) => sample.truth.position[axis]);
    const estimate = aircraft.map((sample) => sample.estimate.position[axis]);
    const min = Math.min(...truth, ...estimate) - 0.2;
    const max = Math.max(...truth, ...estimate) + 0.2;
    drawSeries(context, { values: truth, color: colors[index]! }, 8, top + 18, width - 16, 70, min, max);
    drawSeries(context, { values: estimate, color: colors[index]!, dashed: true }, 8, top + 18, width - 16, 70, min, max);
  });
  context.fillStyle = '#53656f';
  context.fillText('实线 真值 · 虚线 EKF · X/Y/Z', 8, top + 102);
}

function drawErrorChart(context: CanvasRenderingContext2D, aircraft: ReturnType<typeof leaderHistory>, top: number, width: number): void {
  const error = aircraft.map((sample) => {
    const dot = Math.abs(sample.truth.attitude.w * sample.estimate.attitude.w + sample.truth.attitude.x * sample.estimate.attitude.x + sample.truth.attitude.y * sample.estimate.attitude.y + sample.truth.attitude.z * sample.estimate.attitude.z);
    return 2 * Math.acos(Math.min(1, dot)) * 180 / Math.PI;
  });
  context.fillStyle = '#7f919d';
  context.font = '9px ui-monospace, monospace';
  context.fillText('姿态误差 / °', 8, top + 10);
  drawSeries(context, { values: error, color: '#f4b740' }, 8, top + 18, width - 16, 56, 0, Math.max(5, ...error));
}

function drawMotorChart(context: CanvasRenderingContext2D, aircraft: ReturnType<typeof leaderHistory>, top: number, width: number): void {
  const colors = ['#53dbc7', '#76a9fa', '#f4b740', '#e78cba'];
  const motors = aircraft.map((sample) => sample.rotorSpeeds.map((speed) => speed * 60 / (2 * Math.PI)));
  const all = motors.flat();
  context.fillStyle = '#7f919d';
  context.font = '9px ui-monospace, monospace';
  context.fillText('电机 / RPM', 8, top + 10);
  colors.forEach((color, motor) => {
    drawSeries(context, { values: motors.map((speeds) => speeds[motor] ?? 0), color }, 8, top + 18, width - 16, 56, Math.min(...all) - 100, Math.max(...all) + 100);
  });
}

export function TelemetryCharts({ runtimeRef }: { readonly runtimeRef: RefObject<SimulationRuntime | null> }) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  useEffect(() => {
    let frameId = 0;
    let previous = 0;
    const draw = (now: number): void => {
      if (now - previous >= 50 && canvasRef.current) {
        const context = prepareCanvas(canvasRef.current);
        const aircraft = leaderHistory(runtimeRef.current);
        if (context && aircraft.length > 1) {
          const width = canvasRef.current.clientWidth;
          drawPositionChart(context, aircraft, 0, width);
          drawErrorChart(context, aircraft, 114, width);
          drawMotorChart(context, aircraft, 200, width);
        }
        previous = now;
      }
      frameId = requestAnimationFrame(draw);
    };
    frameId = requestAnimationFrame(draw);
    return () => cancelAnimationFrame(frameId);
  }, [runtimeRef]);
  return <div className="charts-panel hud-panel"><div className="hud-title">TELEMETRY / 闭环</div><canvas ref={canvasRef} aria-label="真值与估计位置、姿态误差、电机转速曲线" /></div>;
}
