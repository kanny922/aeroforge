import type { AircraftSnapshot } from '../core/protocol.js';
import { eulerForDisplay } from '../core/frame.js';

export interface HudTelemetry {
  readonly time: number;
  readonly mode: 'auto' | 'manual';
  readonly altitude: number;
  readonly estimatedAltitude: number;
  readonly speed: number;
  readonly verticalSpeed: number;
  readonly headingDegrees: number;
  readonly rollDegrees: number;
  readonly pitchDegrees: number;
  readonly positionError: number;
  readonly positionErrorVector: { readonly x: number; readonly y: number; readonly z: number };
  readonly attitudeErrorDegrees: number;
  readonly voltage: number;
  readonly chargePercent: number;
  readonly gpsSatellites: number;
  readonly rotorRpm: readonly number[];
  readonly covarianceTrace: number;
}

function radiansToDegrees(radians: number): number {
  return radians * 180 / Math.PI;
}

function attitudeErrorDegrees(truth: AircraftSnapshot['truth']['attitude'], estimate: AircraftSnapshot['estimate']['attitude']): number {
  const dot = Math.abs(truth.w * estimate.w + truth.x * estimate.x + truth.y * estimate.y + truth.z * estimate.z);
  if (dot > 1 - 1e-15) return 0;
  return radiansToDegrees(2 * Math.acos(Math.min(1, dot)));
}

/** 从领机只读快照提取显示量；角度仅在显示层由四元数转换 */
export function deriveTelemetry(aircraft: AircraftSnapshot, gpsEnabled: boolean): HudTelemetry {
  const { truth, estimate } = aircraft;
  const attitude = eulerForDisplay(truth.attitude);
  const error = {
    x: estimate.position.x - truth.position.x,
    y: estimate.position.y - truth.position.y,
    z: estimate.position.z - truth.position.z,
  };
  return {
    time: aircraft.time,
    mode: aircraft.mode,
    altitude: -truth.position.z,
    estimatedAltitude: -estimate.position.z,
    speed: Math.hypot(truth.velocity.x, truth.velocity.y, truth.velocity.z),
    verticalSpeed: -truth.velocity.z,
    headingDegrees: (radiansToDegrees(attitude.yaw) + 360) % 360,
    rollDegrees: radiansToDegrees(attitude.roll),
    pitchDegrees: radiansToDegrees(attitude.pitch),
    positionError: Math.hypot(error.x, error.y, error.z),
    positionErrorVector: error,
    attitudeErrorDegrees: attitudeErrorDegrees(truth.attitude, estimate.attitude),
    voltage: aircraft.batteryVoltage,
    chargePercent: aircraft.batteryCharge * 100,
    gpsSatellites: gpsEnabled ? 12 : 0,
    rotorRpm: aircraft.rotorSpeeds.map((speed) => speed * 60 / (2 * Math.PI)),
    covarianceTrace: aircraft.covarianceTrace,
  };
}
