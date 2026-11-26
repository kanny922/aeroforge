import assert from 'node:assert/strict';
import { describe, it } from 'node:test';
import { quat, vec3 } from '@aeroforge/sim-core';
import type { AircraftSnapshot } from '../core/protocol.js';
import { deriveTelemetry } from './telemetry.js';

const snapshot: AircraftSnapshot = {
  id: 0,
  time: 1,
  mode: 'auto',
  truth: {
    position: vec3.vec3(1, 2, -3),
    attitude: quat.fromEuler(0.2, -0.3, 0.4),
    velocity: vec3.vec3(3, 4, -2),
  },
  estimate: {
    position: vec3.vec3(1, 2.5, -3.5),
    attitude: quat.fromEuler(0.2, -0.3, 0.4),
    velocity: vec3.vec3(3, 4, -2),
  },
  referencePosition: vec3.vec3(1, 2, -3),
  rotorSpeeds: [Math.PI * 10, Math.PI * 20, Math.PI * 30, Math.PI * 40],
  batteryVoltage: 16.8,
  batteryCharge: 0.75,
  covarianceTrace: 0.2,
  crashed: false,
  impactSpeed: 0,
};

describe('deriveTelemetry', () => {
  it('提取高度、速度、航向和电量', () => {
    const telemetry = deriveTelemetry(snapshot, true);
    assert.equal(telemetry.altitude, 3);
    assert.ok(Math.abs(telemetry.speed - Math.sqrt(29)) < 1e-12);
    assert.equal(telemetry.verticalSpeed, 2);
    assert.ok(Math.abs(telemetry.headingDegrees - 0.4 * 180 / Math.PI) < 1e-12);
    assert.equal(telemetry.chargePercent, 75);
    assert.equal(telemetry.gpsSatellites, 12);
  });

  it('位置与姿态误差使用真值和估计双通道', () => {
    const telemetry = deriveTelemetry(snapshot, false);
    assert.ok(Math.abs(telemetry.positionError - Math.sqrt(0.5)) < 1e-12);
    assert.equal(telemetry.positionErrorVector.y, 0.5);
    assert.ok(telemetry.attitudeErrorDegrees < 1e-10);
    assert.equal(telemetry.gpsSatellites, 0);
  });

  it('电机 rad/s 转换为 RPM', () => {
    assert.deepEqual(deriveTelemetry(snapshot, true).rotorRpm, [300, 600, 900, 1200]);
  });
});
