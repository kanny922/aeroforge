/**
 * 任务评分引擎：把一次闭环运行记录折算为 0–100 总分 + 五个分项（雷达图数据）。
 * 物理含义：评分只消费运行记录（真值轨迹、完成/碰撞/能耗/抖动量），不做仿真；
 * 各分项按分段线性归一（满分点 → 零分点），权重可被关卡覆盖并按和归一化。
 * 分项口径（见 docs/spec.md §11）：
 *   s_time     完成且 t ≤ durationSeconds 为 1，线性到 2× 为 0；未完成 0
 *   s_dev      轨迹 RMSE ≤ 0.3 m 为 1，1.0 m 为 0
 *   s_energy   放电量 ≤ 预算为 1，线性到 2× 预算为 0（预算缺省 = 悬停功率 × 时长）
 *   s_collision 无接触为 1；撞击速度 > 1 m/s 记炸机为 0；低速擦碰每次线性扣分
 *   s_smooth   平均 jerk ≤ 参考值为 1，线性到 4× 为 0（参考值有下限，防悬停过罚）
 * 参考：Mellinger & Kumar 2011（轨迹平滑度）；docs/spec.md §11。
 */

import {
  AIR_DENSITY_SEA_LEVEL,
  BATTERY_CELL_COUNT,
  BATTERY_CELL_NOMINAL,
  electricalPower,
  GRAVITY,
  MASS,
  type Vec3,
} from '@aeroforge/sim-core';
import type { MissionReference } from './reference.js';
import type { LevelSpec, ScoringWeights } from './types.js';

/** 默认权重（smooth 默认 0.1；权重和不为 1 时按和归一化） */
export const DEFAULT_WEIGHTS: ScoringWeights = {
  time: 0.3,
  deviation: 0.2,
  energy: 0.2,
  collision: 0.3,
  smooth: 0.1,
};

/** 炸机撞击速度阈值，m/s：超过计炸机（碰撞分归零） */
export const CRASH_IMPACT_SPEED = 1.0;
/** 每次低速擦碰的碰撞分扣减 */
export const SCRAPE_PENALTY = 0.25;
/** s_dev 满分 / 零分阈值，m */
export const DEVIATION_FULL_SCORE = 0.3;
export const DEVIATION_ZERO_SCORE = 1.0;
/** s_smooth 参考 jerk 下限，m/s³（悬停解析 jerk 为 0，避免过罚） */
export const SMOOTH_REFERENCE_FLOOR = 1.0;

export interface MissionRunSample {
  readonly time: number;
  /** 真值位置，NED */
  readonly position: Vec3;
  readonly velocity: Vec3;
  /** 参考位置，NED */
  readonly reference: Vec3;
  /** |truth − reference|，m */
  readonly deviation: number;
}

/** 一次（单机）闭环运行的完整记录，评分引擎的唯一输入 */
export interface MissionRunRecord {
  readonly level: LevelSpec;
  readonly reference: MissionReference;
  /** 仿真实际时长，s */
  readonly simDuration: number;
  /** 采样轨迹（建议 20–50 Hz） */
  readonly samples: readonly MissionRunSample[];
  /** 完成时刻（到达终点 ± 容差），未完成 null */
  readonly completionTime: number | null;
  /** 炸机（撞击速度 > CRASH_IMPACT_SPEED） */
  readonly crashed: boolean;
  /** 接触速度，m/s（未接触 0） */
  readonly impactSpeed: number;
  readonly crashTime: number | null;
  readonly contactCause: 'ground' | 'obstacle' | null;
  /** 低速擦碰次数（撞击速度 ≤ 阈值） */
  readonly scrapeCount: number;
  /** 电池放电量，mAh */
  readonly energyMahUsed: number;
  /** 真值平均 jerk，m/s³ */
  readonly averageJerk: number;
  /** 参考轨迹平均 jerk，m/s³ */
  readonly referenceAverageJerk: number;
  readonly maxDeviation: number;
}

export interface ScoreComponents {
  readonly time: number;
  readonly deviation: number;
  readonly energy: number;
  readonly collision: number;
  readonly smooth: number;
}

export type FailureKind = 'deviation' | 'collision' | 'timeout' | 'energy';

export interface FailureEvent {
  readonly kind: FailureKind;
  /** 参考分段下标（-1 表示全局/与分段无关） */
  readonly segment: number;
  readonly startTime: number;
  readonly endTime: number;
  readonly detail: string;
}

export interface MissionScore {
  /** 0–100 总分 */
  readonly total: number;
  /** 五个分项 0–1（雷达图） */
  readonly components: ScoreComponents;
  /** 实际生效权重（已与默认合并并按和归一化） */
  readonly normalizedWeights: ScoreComponents;
  readonly failures: readonly FailureEvent[];
  readonly crashed: boolean;
  readonly impactSpeed: number;
  readonly completionTime: number | null;
  readonly energyMahUsed: number;
  readonly energyBudgetMah: number;
  readonly rmseDeviation: number;
  readonly maxDeviation: number;
  readonly averageJerk: number;
}

function clamp01(value: number): number {
  return Math.max(0, Math.min(1, value));
}

/** 分段线性：value ≤ full → 1；value ≥ zero → 0；中间线性 */
function fallingScore(value: number, full: number, zero: number): number {
  if (value <= full) return 1;
  if (value >= zero) return 0;
  return clamp01((zero - value) / (zero - full));
}

/** 悬停功率 × 时长折算的默认能耗预算，mAh */
export function defaultEnergyBudgetMah(level: LevelSpec): number {
  const hoverPower = electricalPower(MASS * GRAVITY, AIR_DENSITY_SEA_LEVEL);
  const packVoltage = BATTERY_CELL_COUNT * BATTERY_CELL_NOMINAL;
  return (hoverPower * level.durationSeconds) / packVoltage / 3.6;
}

export function resolveWeights(level: LevelSpec): ScoreComponents {
  const merged: ScoringWeights = { ...DEFAULT_WEIGHTS, ...level.scoring.weights };
  const total = merged.time + merged.deviation + merged.energy + merged.collision + merged.smooth;
  return {
    time: merged.time / total,
    deviation: merged.deviation / total,
    energy: merged.energy / total,
    collision: merged.collision / total,
    smooth: merged.smooth / total,
  };
}

function rootMeanSquareDeviation(samples: readonly MissionRunSample[]): number {
  if (samples.length === 0) return Infinity;
  const sum = samples.reduce((accumulator, sample) => accumulator + sample.deviation * sample.deviation, 0);
  return Math.sqrt(sum / samples.length);
}

function collisionScore(record: MissionRunRecord): number {
  if (record.crashed) return 0;
  return Math.max(0, 1 - SCRAPE_PENALTY * record.scrapeCount);
}

function smoothScore(record: MissionRunRecord): number {
  const reference = Math.max(record.referenceAverageJerk, SMOOTH_REFERENCE_FLOOR);
  return fallingScore(record.averageJerk, reference, 4 * reference);
}

/** 偏差失败定位：按参考分段求平均偏差，取最差且峰值超过 0.5 m 的分段 */
function deviationFailure(record: MissionRunRecord): FailureEvent | null {
  const windows = record.reference.windows;
  let worstIndex = -1;
  let worstMean = -1;
  let worstPeak = 0;
  windows.forEach((window) => {
    const values = record.samples.filter((sample) => sample.time >= window.start && sample.time <= window.end);
    if (values.length === 0) return;
    const mean = values.reduce((sum, sample) => sum + sample.deviation, 0) / values.length;
    const peak = values.reduce((maximum, sample) => Math.max(maximum, sample.deviation), 0);
    if (mean > worstMean) {
      worstMean = mean;
      worstIndex = window.index;
      worstPeak = peak;
    }
  });
  if (worstIndex < 0 || worstPeak <= 0.5) return null;
  const window = windows[worstIndex]!;
  return {
    kind: 'deviation',
    segment: worstIndex,
    startTime: window.start,
    endTime: window.end,
    detail: `分段「${window.label}」平均偏差 ${worstMean.toFixed(2)} m，峰值 ${worstPeak.toFixed(2)} m`,
  };
}

function collectFailures(record: MissionRunRecord, energyBudgetMah: number): FailureEvent[] {
  const failures: FailureEvent[] = [];
  if (record.crashTime !== null) {
    failures.push({
      kind: 'collision',
      segment: record.reference.windowAt(record.crashTime),
      startTime: Math.max(0, record.crashTime - 0.1),
      endTime: record.crashTime,
      detail: `${record.contactCause === 'ground' ? '触地' : '撞障'}，撞击速度 ${record.impactSpeed.toFixed(2)} m/s`,
    });
  }
  if (record.completionTime === null) {
    failures.push({
      kind: 'timeout',
      segment: record.reference.windows.length - 1,
      startTime: Math.min(record.level.durationSeconds, record.simDuration),
      endTime: record.simDuration,
      detail: `未在 ${record.level.durationSeconds.toFixed(1)} s 内到达终点`,
    });
  }
  const deviation = deviationFailure(record);
  if (deviation) failures.push(deviation);
  if (record.energyMahUsed > energyBudgetMah) {
    failures.push({
      kind: 'energy',
      segment: -1,
      startTime: 0,
      endTime: record.simDuration,
      detail: `放电 ${record.energyMahUsed.toFixed(1)} mAh 超过预算 ${energyBudgetMah.toFixed(1)} mAh`,
    });
  }
  return failures;
}

/** 单机运行记录 → 评分 */
export function scoreMission(record: MissionRunRecord): MissionScore {
  const level = record.level;
  const energyBudgetMah = level.scoring.energyBudgetMah ?? defaultEnergyBudgetMah(level);
  const weights = resolveWeights(level);
  const rmseDeviation = rootMeanSquareDeviation(record.samples);
  const components: ScoreComponents = {
    time:
      record.completionTime === null
        ? 0
        : fallingScore(record.completionTime, level.durationSeconds, 2 * level.durationSeconds),
    deviation: fallingScore(rmseDeviation, DEVIATION_FULL_SCORE, DEVIATION_ZERO_SCORE),
    energy: fallingScore(record.energyMahUsed, energyBudgetMah, 2 * energyBudgetMah),
    collision: collisionScore(record),
    smooth: smoothScore(record),
  };
  const weighted =
    weights.time * components.time +
    weights.deviation * components.deviation +
    weights.energy * components.energy +
    weights.collision * components.collision +
    weights.smooth * components.smooth;
  return {
    total: 100 * weighted,
    components,
    normalizedWeights: weights,
    failures: collectFailures(record, energyBudgetMah),
    crashed: record.crashed,
    impactSpeed: record.impactSpeed,
    completionTime: record.completionTime,
    energyMahUsed: record.energyMahUsed,
    energyBudgetMah,
    rmseDeviation,
    maxDeviation: record.maxDeviation,
    averageJerk: record.averageJerk,
  };
}

/** 编队总分：各机总分的算术平均 */
export function averageFormationScore(scores: readonly MissionScore[]): number {
  if (scores.length === 0) throw new Error('编队评分需要至少 1 架');
  return scores.reduce((sum, score) => sum + score.total, 0) / scores.length;
}

/** 样本标准差（n−1）；n < 2 时返回 0 */
export function standardDeviation(values: readonly number[]): number {
  if (values.length < 2) return 0;
  const mean = values.reduce((sum, value) => sum + value, 0) / values.length;
  const variance =
    values.reduce((sum, value) => sum + (value - mean) * (value - mean), 0) / (values.length - 1);
  return Math.sqrt(variance);
}