import assert from 'node:assert/strict';
import { test } from 'node:test';
import {
  BATTERY_CELL_COUNT,
  BATTERY_INTERNAL_RESISTANCE,
  GRAVITY,
  MASS,
  MAX_ROTOR_SPEED,
} from './constants.js';
import {
  advanceBattery,
  cellOpenCircuitVoltage,
  internalResistance,
  maxRotorSpeedAtVoltage,
  solveTerminalVoltage,
} from './battery.js';
import type { BatteryState } from './types.js';

const FULL: BatteryState = { stateOfCharge: 1, terminalVoltage: 16.8, current: 0, protection: 'none' };

test('OCV 端点：满电 4.2 V/单体，放空 3.45 V/单体', () => {
  assert.ok(Math.abs(cellOpenCircuitVoltage(1) - 4.2) < 1e-12);
  assert.ok(Math.abs(cellOpenCircuitVoltage(0) - 3.45) < 1e-12);
});

test('OCV 随 SoC 单调不减', () => {
  let previous = cellOpenCircuitVoltage(0);
  for (let soc = 0.05; soc <= 1.0001; soc += 0.05) {
    const value = cellOpenCircuitVoltage(Math.min(1, soc));
    assert.ok(value >= previous - 1e-12);
    previous = value;
  }
});

test('内阻随 DoD 增长：满电 R0，放空 2·R0', () => {
  assert.ok(Math.abs(internalResistance(1) - BATTERY_INTERNAL_RESISTANCE) < 1e-12);
  assert.ok(Math.abs(internalResistance(0) - 2 * BATTERY_INTERNAL_RESISTANCE) < 1e-12);
});

test('零推力：端电压等于 OCV，电流为零，SoC 不变', () => {
  const next = advanceBattery(FULL, 0, 0.005);
  assert.ok(Math.abs(next.terminalVoltage - 4.2 * BATTERY_CELL_COUNT) < 1e-12);
  assert.equal(next.current, 0);
  assert.equal(next.stateOfCharge, 1);
  assert.equal(next.protection, 'none');
});

test('悬停负载：电压下垂、电流为正、SoC 缓慢下降', () => {
  const next = advanceBattery(FULL, MASS * GRAVITY, 0.005);
  assert.ok(next.terminalVoltage < 16.8);
  assert.ok(next.current > 5 && next.current < 15, `current=${next.current}`);
  assert.ok(next.stateOfCharge < 1 && next.stateOfCharge > 0.999);
  assert.equal(next.protection, 'none');
});

test('验收：悬停电流 ∈ [10.5, 13.5] A（F450 级真实区间，benchmark §6.1）', () => {
  const next = advanceBattery(FULL, MASS * GRAVITY, 0.005);
  assert.ok(next.current >= 10.5 && next.current <= 13.5, `current=${next.current}`);
});

test('验收：悬停续航 ∈ [20, 28] min（5000 mAh，benchmark §6.1）', () => {
  const dt = 1;
  let battery = FULL;
  let seconds = 0;
  while (battery.protection === 'none' && battery.stateOfCharge > 0 && seconds < 2400) {
    battery = advanceBattery(battery, MASS * GRAVITY, dt);
    seconds += dt;
  }
  const minutes = seconds / 60;
  assert.ok(minutes >= 20 && minutes <= 28, `endurance=${minutes}min`);
});

test('低压保护：SoC=0.05 悬停时单体电压 < 3.5 V 触发 land', () => {
  const low: BatteryState = { ...FULL, stateOfCharge: 0.05 };
  const next = advanceBattery(low, MASS * GRAVITY, 0.005);
  assert.ok(next.terminalVoltage / BATTERY_CELL_COUNT < 3.5);
  assert.equal(next.protection, 'land');
});

test('端电压求解：零功率返回 OCV，超最大功率钳到 OCV/2', () => {
  assert.equal(solveTerminalVoltage(16.8, 0, 0.02), 16.8);
  assert.equal(solveTerminalVoltage(16.8, 1e6, 0.02), 8.4);
});

test('电压降额：标称电压对应额定转速，半压减半，满电不超速', () => {
  assert.ok(Math.abs(maxRotorSpeedAtVoltage(14.8, MAX_ROTOR_SPEED) - MAX_ROTOR_SPEED) < 1e-9);
  assert.ok(Math.abs(maxRotorSpeedAtVoltage(7.4, MAX_ROTOR_SPEED) - MAX_ROTOR_SPEED / 2) < 1e-9);
  assert.ok(maxRotorSpeedAtVoltage(16.8, MAX_ROTOR_SPEED) <= MAX_ROTOR_SPEED);
});