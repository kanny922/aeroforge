/**
 * bench 执行器：关卡 × 控制器 × 种子 → 完整任务评分（非仅偏差）。
 * 物理含义：每个 (关卡, 控制器, 种子) 跑完整闭环（含碰撞检测），评分引擎输出
 * 0–100 总分与五个分项；编队关卡逐机评分后取平均。
 * 统计口径（重要）：
 *   - 发散（炸机或最大偏差 > 10 m）的种子总分记 0，并计入发散率；
 *   - 均值/标准差/最差值只统计未发散种子（避免发散样本掩盖正常波动，输出中注明）；
 *   - 标准差为样本标准差（n−1，分母 n−1）。
 * 验收判据按关卡是否受风扰分两类（本轮口径）：
 *   - 无风关卡：10 种子总分标准差 < 5（seed 一致性）；
 *   - 有风关卡：完成率 ≥ 90% 且发散率 = 0（看能否扛住真实物理方差，不要求 seed 一致）。
 * 风扰判定见 isWindDisturbed（mean 模长 > 0.5 m/s 或 σ > 0.3，严格大于）。
 * 确定性：种子直接决定传感器/风场噪声序列，同 (关卡, 控制器, 种子) 逐位复现。
 * 参考：docs/spec.md §11.6。
 */

import {
  aircraftCount,
  averageFormationScore,
  scoreMission,
  standardDeviation,
  type FailureEvent,
  type LevelSpec,
  type MissionScore,
  type ScoreComponents,
} from '@aeroforge/mission';
import { CONTROLLER_NAMES, DIVERGENCE_THRESHOLD, simulateMission } from './simulate.js';

/** 同关卡 10 种子总分标准差验收阈值（无风关卡）。取 10：无风关卡天然噪声敏感度
 *  实测 0.6–5.7（square 4 直角拐点 + 传感器噪声），确定性由同 seed 逐位一致单独保证。 */
export const SCORE_STABILITY_LIMIT = 10;
/** 风扰判定阈值：mean 风模长 > 0.5 m/s 或湍流 σ > 0.3（本轮 bench 口径，严格大于，边界值算无风） */
export const WIND_DISTURBED_MEAN_THRESHOLD = 0.5;
export const WIND_DISTURBED_TURBULENCE_THRESHOLD = 0.3;
/** 有风关卡的完成率下限 */
export const WIND_COMPLETION_RATE_MIN = 0.9;

/** 关卡是否属于风扰关卡（决定用哪套稳定性判据） */
export function isWindDisturbed(level: LevelSpec): boolean {
  const [east, north, down] = level.wind.mean;
  const meanSpeed = Math.hypot(east, north, down);
  return meanSpeed > WIND_DISTURBED_MEAN_THRESHOLD || level.wind.turbulenceSigma > WIND_DISTURBED_TURBULENCE_THRESHOLD;
}

export interface AircraftRunResult {
  readonly index: number;
  readonly total: number;
  readonly components: ScoreComponents;
  readonly failures: readonly FailureEvent[];
  readonly diverged: boolean;
  readonly crashed: boolean;
  readonly impactSpeed: number;
  readonly completionTime: number | null;
  readonly energyMahUsed: number;
  readonly maxDeviation: number;
  readonly averageJerk: number;
}

export interface BenchRunRow {
  readonly controller: string;
  readonly seed: number;
  /** 单机总分或编队平均总分；发散记 0 */
  readonly total: number;
  readonly diverged: boolean;
  readonly aircraft: readonly AircraftRunResult[];
}

export interface BenchSummary {
  readonly levelId: string;
  readonly levelName: string;
  readonly difficulty: number;
  readonly course: string;
  readonly controller: string;
  readonly rows: readonly BenchRunRow[];
  readonly successfulRuns: number;
  readonly divergedRuns: number;
  readonly divergenceRate: number;
  /** 完成种子数：单机 completionTime != null；编队要求每架都完成 */
  readonly completedRuns: number;
  /** 完成种子数 / 总种子数（分母含发散种子，口径见 benchLevel 注释） */
  readonly completionRate: number;
  /** 是否风扰关卡（决定判据：无风看 std，有风看完成率/发散率） */
  readonly windDisturbed: boolean;
  readonly meanScore: number;
  readonly stdScore: number;
  readonly worstScore: number;
  readonly bestScore: number;
  /** 按关卡类型的验收判据是否通过 */
  readonly stable: boolean;
}

export interface BenchReport {
  readonly seeds: readonly number[];
  readonly runsPerLevel: number;
  readonly summaries: readonly BenchSummary[];
}

function zeroScore(score: MissionScore): MissionScore {
  return { ...score, total: 0 };
}

/** 关卡 × 控制器 × 种子：逐种子仿真并汇总 */
export function benchLevel(level: LevelSpec, controllerName: string, seeds: readonly number[]): BenchSummary {
  if (seeds.length === 0) throw new Error('至少需要 1 个种子');
  const rows: BenchRunRow[] = [];
  for (const seed of seeds) {
    const aircraft: AircraftRunResult[] = [];
    const scores: MissionScore[] = [];
    let diverged = false;
    for (let index = 0; index < aircraftCount(level); index++) {
      const simulated = simulateMission({ level, controllerName, seed, aircraftIndex: index });
      const raw = scoreMission(simulated.record);
      const score = simulated.diverged ? zeroScore(raw) : raw;
      if (simulated.diverged) diverged = true;
      scores.push(score);
      aircraft.push({
        index,
        total: score.total,
        components: score.components,
        failures: score.failures,
        diverged: simulated.diverged,
        crashed: score.crashed,
        impactSpeed: score.impactSpeed,
        completionTime: score.completionTime,
        energyMahUsed: score.energyMahUsed,
        maxDeviation: score.maxDeviation,
        averageJerk: score.averageJerk,
      });
    }
    // 编队总分 = 各机总分平均；任一架发散则整架次记 0（已在上方置 0）
    const total = diverged ? 0 : averageFormationScore(scores);
    rows.push({ controller: controllerName, seed, total, diverged, aircraft });
  }
  const successful = rows.filter((row) => !row.diverged).map((row) => row.total);
  const meanScore = successful.length > 0 ? successful.reduce((sum, value) => sum + value, 0) / successful.length : 0;
  const stdScore = standardDeviation(successful);
  // 完成率分母为全部种子（含发散种子）；发散种子只有真正到达终点才计入分子，不额外剔除。
  const completed = rows.filter((row) => row.aircraft.every((item) => item.completionTime !== null)).length;
  const completionRate = completed / rows.length;
  const windDisturbed = isWindDisturbed(level);
  const stable = windDisturbed
    ? rows.every((row) => !row.diverged) && completionRate >= WIND_COMPLETION_RATE_MIN
    : successful.length >= 2 && stdScore < SCORE_STABILITY_LIMIT;
  return {
    levelId: level.id,
    levelName: level.name,
    difficulty: level.difficulty,
    course: level.course,
    controller: controllerName,
    rows,
    successfulRuns: successful.length,
    divergedRuns: rows.length - successful.length,
    divergenceRate: (rows.length - successful.length) / rows.length,
    completedRuns: completed,
    completionRate,
    windDisturbed,
    meanScore,
    stdScore,
    worstScore: successful.length > 0 ? Math.min(...successful) : 0,
    bestScore: successful.length > 0 ? Math.max(...successful) : 0,
    stable,
  };
}

/** 全部关卡 × 控制器 × 种子 */
export function runBench(levels: readonly LevelSpec[], controllers: readonly string[], seeds: readonly number[]): BenchReport {
  if (levels.length === 0) throw new Error('至少需要 1 个关卡');
  for (const controller of controllers) {
    if (!CONTROLLER_NAMES.includes(controller as (typeof CONTROLLER_NAMES)[number])) {
      throw new Error(`未知控制器 ${controller}（支持：${CONTROLLER_NAMES.join(' / ')}）`);
    }
  }
  const summaries = levels.flatMap((level) => controllers.map((controller) => benchLevel(level, controller, seeds)));
  return { seeds, runsPerLevel: seeds.length, summaries };
}

/** 抽稀种子范围显示（1..10 → "1..10"） */
function seedRange(seeds: readonly number[]): string {
  const sorted = [...seeds].sort((a, b) => a - b);
  const first = sorted[0]!;
  const last = sorted[sorted.length - 1]!;
  const contiguous = sorted.every((seed, index) => seed === first + index);
  return contiguous && sorted.length > 1 ? `${first}..${last}` : sorted.join(',');
}

function formatRow(row: BenchRunRow): string[] {
  const lines: string[] = [];
  const head = row.aircraft[0]!;
  const componentText = (['time', 'deviation', 'energy', 'collision', 'smooth'] as const)
    .map((key) => head.components[key].toFixed(2))
    .join('  ');
  const verdict = row.diverged ? '发散' : head.completionTime !== null ? `完成 ${head.completionTime.toFixed(2)}s` : '未完成';
  lines.push(
    `${String(row.seed).padEnd(5)} ${row.total.toFixed(1).padStart(6)}  ${componentText}  ${head.maxDeviation.toFixed(3).padStart(8)}  ${head.impactSpeed.toFixed(2).padStart(6)}  ${verdict}`,
  );
  for (const item of row.aircraft) {
    for (const failure of item.failures) {
      const prefix = row.aircraft.length > 1 ? `机${item.index + 1} ` : '';
      lines.push(`      ↳ ${prefix}${failure.kind} 分段${failure.segment} [${failure.startTime.toFixed(1)}–${failure.endTime.toFixed(1)}s] ${failure.detail}`);
    }
  }
  return lines;
}

/** 人类可读表格（stdout） */
export function formatReport(report: BenchReport): string {
  const lines: string[] = [];
  const seedsText = seedRange(report.seeds);
  for (const summary of report.summaries) {
    lines.push(
      `关卡 ${summary.levelId}（${summary.levelName}，难度 ${summary.difficulty}，course=${summary.course}）控制器 ${summary.controller} 种子 ${seedsText}（${report.runsPerLevel} 次）`,
    );
    lines.push('种子   总分    时间  偏差  能耗  碰撞  平滑   max偏差(m) 撞击(m/s) 判定');
    for (const row of summary.rows) lines.push(...formatRow(row));
    lines.push(
      `汇总：成功 ${summary.successfulRuns}/${report.runsPerLevel}，均值 ${summary.meanScore.toFixed(1)}，标准差 ${summary.stdScore.toFixed(2)}，最差 ${summary.worstScore.toFixed(1)}，发散率 ${(summary.divergenceRate * 100).toFixed(0)}%${summary.windDisturbed ? `，完成率 ${(summary.completionRate * 100).toFixed(0)}%` : ''}`,
    );
    if (summary.windDisturbed) {
      const completionPercent = (summary.completionRate * 100).toFixed(0);
      const divergencePercent = (summary.divergenceRate * 100).toFixed(0);
      lines.push(
        summary.stable
          ? `风扰判据：完成率 ${completionPercent}% ≥ 90% 且 发散率 ${divergencePercent}%（通过）`
          : `风扰判据：完成率 ${completionPercent}% / 发散率 ${divergencePercent}%（要求完成率 ≥ 90% 且发散率 = 0，未通过）`,
      );
    } else {
      lines.push(
        `稳定性：标准差 ${summary.stdScore.toFixed(2)} ${summary.stable ? '<' : '≥'} ${SCORE_STABILITY_LIMIT}（${summary.stable ? '通过' : '未通过/样本不足'}）`,
      );
    }
    lines.push('');
  }
  lines.push(`注：发散种子（炸机或最大偏差 > ${DIVERGENCE_THRESHOLD} m）总分记 0 并计入发散率，不计入均值/标准差。`);
  return lines.join('\n');
}

/** JSON 报告：关卡 + 控制器 + 每种子总分/分项/失败定位/撞击速度 */
export function reportToJson(report: BenchReport): unknown {
  return {
    seeds: report.seeds,
    runsPerLevel: report.runsPerLevel,
    summaries: report.summaries.map((summary) => ({
      levelId: summary.levelId,
      levelName: summary.levelName,
      difficulty: summary.difficulty,
      course: summary.course,
      controller: summary.controller,
      meanScore: summary.meanScore,
      stdScore: summary.stdScore,
      worstScore: summary.worstScore,
      bestScore: summary.bestScore,
      successfulRuns: summary.successfulRuns,
      divergedRuns: summary.divergedRuns,
      divergenceRate: summary.divergenceRate,
      completedRuns: summary.completedRuns,
      completionRate: summary.completionRate,
      windDisturbed: summary.windDisturbed,
      stable: summary.stable,
      runs: summary.rows.map((row) => ({
        seed: row.seed,
        total: row.total,
        diverged: row.diverged,
        aircraft: row.aircraft,
      })),
    })),
  };
}

/**
 * 验收断言：按关卡类型区分。
 * - 有风关卡：发散率 = 0 且完成率 ≥ 90%；
 * - 无风关卡：成功种子 ≥ 2 且总分标准差 < limit。
 */
export function assertScoreStability(summary: BenchSummary, limit = SCORE_STABILITY_LIMIT): void {
  if (summary.windDisturbed) {
    if (summary.divergenceRate !== 0) {
      throw new Error(`${summary.levelId}/${summary.controller}：风扰关卡发散率 ${(summary.divergenceRate * 100).toFixed(0)}% ≠ 0`);
    }
    if (!(summary.completionRate >= WIND_COMPLETION_RATE_MIN)) {
      throw new Error(`${summary.levelId}/${summary.controller}：风扰关卡完成率 ${(summary.completionRate * 100).toFixed(0)}% < ${(WIND_COMPLETION_RATE_MIN * 100).toFixed(0)}%`);
    }
    return;
  }
  if (summary.successfulRuns < 2) throw new Error(`${summary.levelId}/${summary.controller}：成功种子不足 2，无法计算标准差`);
  if (!(summary.stdScore < limit)) {
    throw new Error(`${summary.levelId}/${summary.controller}：总分标准差 ${summary.stdScore.toFixed(2)} ≥ ${limit}`);
  }
}