import assert from 'node:assert/strict';
import { test } from 'node:test';
import { createWorld, vec3 } from '@aeroforge/sim-core';
import { hoverReference, MANUAL_COMMAND_CENTERED } from '@aeroforge/control';
import { AircraftLoop } from './aircraft.js';

function hoverAircraft(seed: number): AircraftLoop {
  return new AircraftLoop({
    id: 0,
    seed,
    controller: 'pid',
    estimator: 'ekf',
    windMean: vec3.ZERO_VEC3,
    referenceOf: () => hoverReference(vec3.vec3(0, 0, -2)),
  });
}

function runSeconds(aircraft: AircraftLoop, seconds: number): void {
  const ticks = Math.round(seconds / 0.0025);
  for (let i = 0; i < ticks; i++) aircraft.tick();
}

test('闭环 2s：悬停位置保持在参考附近（GPS 噪声地板内）', () => {
  const aircraft = hoverAircraft(7);
  runSeconds(aircraft, 2);
  const snapshot = aircraft.snapshot();
  const deviation = vec3.length(vec3.subtract(snapshot.truth.position, vec3.vec3(0, 0, -2)));
  assert.ok(deviation < 1, `悬停偏差 ${deviation.toFixed(3)} m`);
  assert.ok(snapshot.time > 1.99, `time=${snapshot.time}`);
});

test('快照字段完整：双通道、转速四元、电量', () => {
  const aircraft = hoverAircraft(11);
  runSeconds(aircraft, 0.5);
  const snapshot = aircraft.snapshot();
  assert.equal(snapshot.id, 0);
  assert.equal(snapshot.mode, 'auto');
  assert.equal(snapshot.rotorSpeeds.length, 4);
  assert.ok(snapshot.rotorSpeeds.every((speed) => speed > 0), '悬停转速应全正');
  assert.ok(snapshot.batteryVoltage > 15, `电压 ${snapshot.batteryVoltage}`);
  assert.ok(snapshot.batteryCharge > 0.99, `SoC ${snapshot.batteryCharge}`);
  assert.ok(snapshot.covarianceTrace > 0, 'EKF 协方差迹应非零');
  assert.ok(
    Math.abs(snapshot.truth.attitude.w) > 0.9,
    '悬停姿态应接近水平',
  );
});

test('真值旁路：covarianceTrace = 0，估计 = 真值', () => {
  const aircraft = hoverAircraft(13);
  aircraft.setEstimatorKind('truth');
  runSeconds(aircraft, 0.5);
  const snapshot = aircraft.snapshot();
  assert.equal(snapshot.covarianceTrace, 0);
  // TruthEstimator 保存的是本拍物理步前的状态引用，与步后真值差一个 5ms 位移（悬停 <1mm）
  assert.ok(
    vec3.length(vec3.subtract(snapshot.estimate.position, snapshot.truth.position)) < 0.01,
  );
});

test('手动接管与切回：mode 翻转，切回自动清积分', () => {
  const aircraft = hoverAircraft(17);
  runSeconds(aircraft, 0.2);
  aircraft.setManual({ ...MANUAL_COMMAND_CENTERED, roll: 0.5 });
  assert.equal(aircraft.snapshot().mode, 'manual');
  runSeconds(aircraft, 0.1);
  aircraft.setManual(null);
  assert.equal(aircraft.snapshot().mode, 'auto');
  // 切回自动后继续稳定飞行
  runSeconds(aircraft, 1);
  const snapshot = aircraft.snapshot();
  const deviation = vec3.length(vec3.subtract(snapshot.truth.position, vec3.vec3(0, 0, -2)));
  assert.ok(deviation < 2, `切回后偏差 ${deviation.toFixed(3)} m`);
});

test('确定性：同 seed 两实例逐位一致', () => {
  const first = hoverAircraft(23);
  const second = hoverAircraft(23);
  // 6s：湍流/GPS 多径等 AR 噪声源累积 1200 物理步后仍须逐位复现（重置竞态回归哨兵）
  runSeconds(first, 6);
  runSeconds(second, 6);
  const a = first.snapshot();
  const b = second.snapshot();
  assert.deepStrictEqual(a.truth, b.truth);
  assert.deepStrictEqual(a.estimate, b.estimate);
  assert.deepStrictEqual(a.rotorSpeeds, b.rotorSpeeds);
});

test('传感器开关与风场热更新不抛错', () => {
  const aircraft = hoverAircraft(29);
  aircraft.setSensorEnabled('gps', false);
  aircraft.setSensorEnabled('barometer', false);
  aircraft.setSensorEnabled('magnetometer', false);
  aircraft.setWind(vec3.vec3(3, 0, 0));
  runSeconds(aircraft, 0.5);
  aircraft.setSensorEnabled('gps', true);
  aircraft.setControllerKind('se3');
  runSeconds(aircraft, 0.5);
  assert.ok(Number.isFinite(aircraft.snapshot().truth.position.x));
});

test('炸机判定：手动满杆下降触地后机体冻结并上报撞击速度', () => {
  const aircraft = new AircraftLoop({
    id: 0,
    seed: 31,
    controller: 'pid',
    estimator: 'ekf',
    windMean: vec3.ZERO_VEC3,
    world: createWorld(),
    referenceOf: () => hoverReference(vec3.vec3(0, 0, -2)),
  });
  aircraft.setManual({ roll: 0, pitch: 0, yaw: 0, vertical: -1 });
  runSeconds(aircraft, 6);
  const crashed = aircraft.snapshot();
  assert.equal(crashed.crashed, true, '6s 满杆下降应触地');
  assert.equal(crashed.truth.position.z, 0, '位置钳到地面，不得穿地');
  assert.ok(crashed.impactSpeed > 0.5, `撞击速度 ${crashed.impactSpeed}`);
  assert.deepEqual([...crashed.rotorSpeeds], [0, 0, 0, 0]);
  assert.equal(aircraft.crashInfo?.cause, 'ground');
  // 冻结：继续推进（含切回自动）位置/速度不变，时间戳仍随编队时钟走
  const frozenTruth = crashed.truth;
  const frozenTime = crashed.time;
  aircraft.setManual(null);
  runSeconds(aircraft, 2);
  const after = aircraft.snapshot();
  assert.deepEqual(after.truth, frozenTruth);
  assert.ok(after.time > frozenTime, '编队时钟继续走时，快照时间戳须对齐');
});

test('未注入 world 的 AircraftLoop 保持旧行为（无炸机判定）', () => {
  const aircraft = hoverAircraft(33);
  aircraft.setManual({ roll: 0, pitch: 0, yaw: 0, vertical: -1 });
  runSeconds(aircraft, 6);
  assert.equal(aircraft.snapshot().crashed, false);
  assert.ok(aircraft.snapshot().truth.position.z > 0, '无世界几何时穿地继续下落');
});

test('initialPosition：编队槽位起飞（与参考起点重合，无追赶掉高）', () => {
  const slot = vec3.vec3(5, -5, -2);
  const aircraft = new AircraftLoop({
    id: 4,
    seed: 41,
    controller: 'pid',
    estimator: 'ekf',
    windMean: vec3.ZERO_VEC3,
    world: createWorld(),
    initialPosition: slot,
    referenceOf: () => hoverReference(slot),
  });
  runSeconds(aircraft, 5);
  assert.equal(aircraft.crashed, false);
  const position = aircraft.snapshot().truth.position;
  assert.ok(Math.abs(position.x - 5) < 0.2 && Math.abs(position.y + 5) < 0.2, `漂出槽位 ${JSON.stringify(position)}`);
  assert.ok(Math.abs(position.z + 2) < 0.2, `掉高 ${position.z}`);
});
