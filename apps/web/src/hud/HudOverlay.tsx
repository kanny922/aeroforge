import type { RefObject } from 'react';
import type { SimulationRuntime } from '../simulation/use-simulation.js';
import { InstrumentPanel } from './InstrumentPanel.js';
import { MiniMap } from './MiniMap.js';
import { TelemetryCharts } from './TelemetryCharts.js';
import { useHudTelemetry } from './use-hud-telemetry.js';
import type { HudTelemetry } from './telemetry.js';

function ErrorReadout({ telemetry }: { readonly telemetry: HudTelemetry }) {
  return (
    <div className="error-readout hud-panel">
      <div className="hud-title">ESTIMATION / 误差</div>
      <div><span>位置</span><b>{telemetry.positionError.toFixed(3)} m</b></div>
      <div><span>姿态</span><b>{telemetry.attitudeErrorDegrees.toFixed(3)} °</b></div>
      <div className="error-vector">ΔN {telemetry.positionErrorVector.x.toFixed(2)} · ΔE {telemetry.positionErrorVector.y.toFixed(2)} · ΔD {telemetry.positionErrorVector.z.toFixed(2)}</div>
    </div>
  );
}

export function HudOverlay({ runtimeRef }: { readonly runtimeRef: RefObject<SimulationRuntime | null> }) {
  const telemetry = useHudTelemetry(runtimeRef);
  const leader = runtimeRef.current?.latest?.aircraft[0];
  return (
    <div className="hud-overlay">
      {telemetry && leader && (
        <>
          <InstrumentPanel telemetry={telemetry} aircraft={leader} />
          <div className="hud-right">
            <ErrorReadout telemetry={telemetry} />
            <TelemetryCharts runtimeRef={runtimeRef} />
            <MiniMap runtimeRef={runtimeRef} />
          </div>
        </>
      )}
    </div>
  );
}
