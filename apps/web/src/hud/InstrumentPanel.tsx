import type { AircraftSnapshot } from '../core/protocol.js';
import type { HudTelemetry } from './telemetry.js';

function AttitudeIndicator({ telemetry }: { readonly telemetry: HudTelemetry }) {
  const pitchOffset = Math.max(-45, Math.min(45, telemetry.pitchDegrees)) * 1.6;
  return (
    <svg className="attitude-svg" viewBox="0 0 160 160" role="img" aria-label="人工地平仪">
      <defs><clipPath id="attitude-clip"><circle cx="80" cy="80" r="57" /></clipPath></defs>
      <circle cx="80" cy="80" r="59" fill="none" stroke="currentColor" strokeWidth="1" opacity=".5" />
      <g clipPath="url(#attitude-clip)">
        <rect x="10" y="-80" width="140" height="160" fill="#17465a" />
        <rect x="10" y="80" width="140" height="160" fill="#43372c" />
        <g transform={`rotate(${-telemetry.rollDegrees} 80 80) translate(0 ${pitchOffset})`} stroke="#dce9e8" strokeWidth="1">
          <path d="M10 80H150" />
          {[-40, -20, 20, 40].map((angle) => <path key={angle} d={`M${angle % 40 === 0 ? 42 : 52} ${80 + angle}H${angle % 40 === 0 ? 118 : 108}`} />)}
        </g>
      </g>
      <path d="M45 80H67L80 89L93 80H115" fill="none" stroke="#f4b740" strokeWidth="2" />
      <circle cx="80" cy="80" r="3" fill="#f4b740" />
      <path d="M80 13V24M80 136V147M13 80H24M136 80H147" stroke="currentColor" />
      <text x="80" y="35" textAnchor="middle" fill="currentColor" fontSize="9">{telemetry.headingDegrees.toFixed(0)}°</text>
    </svg>
  );
}

function AltitudeTape({ telemetry }: { readonly telemetry: HudTelemetry }) {
  const base = Math.max(2, Math.round(telemetry.altitude));
  return (
    <div className="altitude-tape" aria-label={`高度 ${telemetry.altitude.toFixed(2)} 米`}>
      {[2, 1, 0, -1, -2].map((offset) => (
        <div key={offset} className={offset === 0 ? 'is-current' : ''}>
          <i /><span>{Math.max(0, base + offset)}</span>
        </div>
      ))}
      <b>{telemetry.altitude.toFixed(2)}<small>m</small></b>
    </div>
  );
}

function VelocityVector({ aircraft }: { readonly aircraft: AircraftSnapshot }) {
  const velocity = aircraft.truth.velocity;
  const east = Math.max(-28, Math.min(28, velocity.y * 8));
  const north = Math.max(-28, Math.min(28, -velocity.x * 8));
  return (
    <svg className="velocity-vector" viewBox="0 0 90 90" role="img" aria-label="速度矢量">
      <circle cx="45" cy="45" r="25" fill="none" stroke="currentColor" strokeWidth=".6" opacity=".45" />
      <path d="M20 45H70M45 20V70" stroke="currentColor" strokeWidth=".6" opacity=".45" />
      <path d={`M45 45L${45 + east} ${45 + north}`} stroke="#53dbc7" strokeWidth="2" />
      <circle cx={45 + east} cy={45 + north} r="4" fill="none" stroke="#53dbc7" />
      <text x="45" y="12" textAnchor="middle" fill="currentColor" fontSize="7">N</text>
    </svg>
  );
}

export function InstrumentPanel({ telemetry, aircraft }: { readonly telemetry: HudTelemetry; readonly aircraft: AircraftSnapshot }) {
  return (
    <div className="instrument-panel hud-panel">
      <div className="hud-title">FLIGHT / 领机</div>
      <div className="instrument-grid">
        <AttitudeIndicator telemetry={telemetry} />
        <AltitudeTape telemetry={telemetry} />
        <VelocityVector aircraft={aircraft} />
      </div>
      <div className="instrument-readouts">
        <span>SPD <b>{telemetry.speed.toFixed(2)}</b> m/s</span>
        <span>V/S <b>{telemetry.verticalSpeed >= 0 ? '+' : ''}{telemetry.verticalSpeed.toFixed(2)}</b> m/s</span>
        <span>HDG <b>{telemetry.headingDegrees.toFixed(0)}</b>°</span>
      </div>
      <div className="battery-row">
        <span>BAT <b>{telemetry.voltage.toFixed(2)} V</b></span>
        <span>{telemetry.chargePercent.toFixed(0)}%</span>
      </div>
      <div className="battery-track"><i style={{ width: `${telemetry.chargePercent}%` }} /></div>
      <div className="sensor-row"><span>GPS <b>{telemetry.gpsSatellites} SAT</b></span><span>{telemetry.mode === 'manual' ? 'MANUAL' : 'AUTO'}</span></div>
    </div>
  );
}
