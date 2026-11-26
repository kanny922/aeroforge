import { useEffect, useState, type RefObject } from 'react';
import type { SimulationRuntime } from '../simulation/use-simulation.js';
import { useSimulationStore } from '../state/store.js';
import { deriveTelemetry, type HudTelemetry } from './telemetry.js';

/** 仪表最高 10Hz 更新；曲线与小地图直接读 ref，不进入 React state */
export function useHudTelemetry(runtimeRef: RefObject<SimulationRuntime | null>): HudTelemetry | null {
  const [telemetry, setTelemetry] = useState<HudTelemetry | null>(null);
  const gpsEnabled = useSimulationStore((state) => state.sensors.gps);

  useEffect(() => {
    let frameId = 0;
    let previousUpdate = 0;
    const update = (now: number): void => {
      if (now - previousUpdate >= 100) {
        const leader = runtimeRef.current?.latest?.aircraft[0];
        setTelemetry(leader ? deriveTelemetry(leader, gpsEnabled) : null);
        previousUpdate = now;
      }
      frameId = requestAnimationFrame(update);
    };
    frameId = requestAnimationFrame(update);
    return () => cancelAnimationFrame(frameId);
  }, [gpsEnabled, runtimeRef]);

  return telemetry;
}
