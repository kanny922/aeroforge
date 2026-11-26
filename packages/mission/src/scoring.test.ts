/**
 * 评分引擎测试：分段线性分项、权重归一化、碰撞/擦碰、超时与失败定位（分段 + 时间窗）。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { vec3 } from '@aeroforge/sim-core';
import { loadBuiltinLevel } from './levels.js';
import { createMissionReference } from './reference.js';
import {
  averageFormationScore,
  defaultEnergyBudgetMah,
  scoreMission,
  standardDeviation,
  type MissionRunRecord,
} from './scoring.js';
import type { LevelSpec } from './types.js';

function hoverRecord(overrides: Partial<MissionRunRecord> = {}): MissionRunRecord {
  const level: LevelSpec = loadBuiltinLevel('hover-01');
  const reference = createMissionReference(level);
  const samples = Array.from({ length: 101 }, (_, index) => ({
    time: index * 0.1,
    position: vec3.vec3(0, 0, -2),
    velocity: vec3.ZERO_VEC3,
    reference: vec3.vec3(0, 0, -2),
    deviation: 0.1,
  }));
  return {
    level,
    reference,
    simDuration: level.durationSeconds,
    samples,
    completionTime: 9.5,
    crashed: false,
    impactSpeed: 0,
    crashTime: null,
    contactCause: null,
    scrapeCount: 0,
    energyMahUsed: defaultEnergyBudgetMah(level) * 0.8,
    averageJerk: 0.5,
    referenceAverageJerk: 0,
    maxDeviation: 0.1,
    ...overrides,
  };
}

test('scoring：理想运行满分（五个分项均为 1）', () => {
  const score = scoreMission(hoverRecord());
  assert.ok(Math.abs(score.total - 100) < 1e-9, `total=${score.total}`);
  for (const [key, value] of Object.entries(score.components)) {
    assert.ok(Math.abs(value - 1) < 1e-9, `${key}=${value}`);
  }
  assert.equal(score.failures.length, 0);
});

test('scoring：偏差 RMSE 0.65m → s_dev = 0.5（0.3 满分 / 1.0 零分）', () => {
  const record = hoverRecord();
  const samples = record.samples.map((sample) => ({ ...sample, deviation: 0.65 }));
  const score = scoreMission({ ...record, samples, maxDeviation: 0.65 });
  assert.ok(Math.abs(score.components.deviation - 0.5) < 1e-9, `s_dev=${score.components.deviation}`);
});

test('scoring：炸机（撞击 > 1m/s）碰撞分归零并定位到分段', () => {
  const score = scoreMission(hoverRecord({ crashed: true, impactSpeed: 5.2, crashTime: 6, contactCause: 'obstacle' }));
  assert.equal(score.components.collision, 0);
  const collision = score.failures.find((failure) => failure.kind === 'collision')!;
  assert.equal(collision.segment, 0);
  assert.ok(Math.abs(collision.endTime - 6) < 1e-9);
  assert.ok(collision.detail.includes('5.20'));
  assert.ok(score.total < 100);
});

test('scoring：低速擦碰按次数线性扣分（每次 0.25）', () => {
  const score = scoreMission(hoverRecord({ scrapeCount: 1, impactSpeed: 0.4 }));
  assert.ok(Math.abs(score.components.collision - 0.75) < 1e-9);
  assert.equal(scoreMission(hoverRecord({ scrapeCount: 4 })).components.collision, 0);
});

test('scoring：未完成 → 时间分 0 且报超时失败', () => {
  const score = scoreMission(hoverRecord({ completionTime: null }));
  assert.equal(score.components.time, 0);
  const timeout = score.failures.find((failure) => failure.kind === 'timeout');
  assert.ok(timeout && timeout.startTime === 10 && timeout.endTime === 10);
});

test('scoring：能耗超过 2× 预算 → s_energy = 0，并报能耗失败', () => {
  const record = hoverRecord();
  const budget = defaultEnergyBudgetMah(record.level);
  const score = scoreMission({ ...record, energyMahUsed: budget * 2 });
  assert.equal(score.components.energy, 0);
  assert.ok(score.failures.some((failure) => failure.kind === 'energy'));
});

test('scoring：抖动参考有下限（悬停 jerk 4m/s³ → smooth 0；参考 2m/s³ 时 2 仍满分）', () => {
  assert.equal(scoreMission(hoverRecord({ averageJerk: 4 })).components.smooth, 0);
  const record = hoverRecord({ averageJerk: 2, referenceAverageJerk: 2 });
  assert.equal(scoreMission(record).components.smooth, 1);
});

test('scoring：权重缺省合并后按和归一化', () => {
  const level: LevelSpec = {
    ...hoverRecord().level,
    scoring: { weights: { time: 1, deviation: 1, energy: 1, collision: 1, smooth: 1 } },
  };
  const score = scoreMission(hoverRecord({ level }));
  assert.ok(Math.abs(score.normalizedWeights.time - 0.2) < 1e-9);
  assert.ok(Math.abs(score.normalizedWeights.smooth - 0.2) < 1e-9);
  assert.ok(Math.abs(score.total - 100 * score.components.time) < 1e-9);
});

test('scoring：偏差失败定位到最差分段的完整时间窗', () => {
  const record = hoverRecord();
  const samples = record.samples.map((sample) => ({ ...sample, deviation: 0.9 }));
  const score = scoreMission({ ...record, samples, maxDeviation: 0.9 });
  const failure = score.failures.find((event) => event.kind === 'deviation')!;
  assert.equal(failure.segment, 0);
  assert.equal(failure.startTime, 0);
  assert.ok(failure.endTime > 9);
  assert.ok(failure.detail.includes('0.90'));
});

test('scoring：编队总分取平均；样本标准差（n−1）', () => {
  const a = scoreMission(hoverRecord());
  const b = scoreMission(hoverRecord({ completionTime: null }));
  assert.ok(Math.abs(averageFormationScore([a, b]) - (a.total + b.total) / 2) < 1e-9);
  assert.ok(Math.abs(standardDeviation([90, 100]) - Math.sqrt(50)) < 1e-9);
  assert.equal(standardDeviation([95]), 0);
});