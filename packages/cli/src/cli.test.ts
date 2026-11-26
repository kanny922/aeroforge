/**
 * CLI 测试：参数解析（含种子规格与非法输入）+ 关卡加载（glob/兜底/非法 JSON）+
 * bench 完整评分通路（cascade 通过 / LQR 文档化发散 / 无风 std<5 / 有风完成率判据）+ 报告结构。
 * 注：闭环仿真注入固定种子；同 (关卡, 控制器, 种子) 逐位复现。
 */

import assert from 'node:assert/strict';
import { mkdtempSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { test } from 'node:test';
import { expandControllers, parseBenchArgs, parseSeeds } from './args.js';
import { assertScoreStability, benchLevel, formatReport, isWindDisturbed, reportToJson, runBench } from './bench.js';
import { expandLevelPatterns, loadLevels } from './level.js';

const LEVELS_GLOB = 'mission/levels/*.json';

test('参数解析：完整命令（--level 通配符、--controller all、--runs 5）', () => {
  const args = parseBenchArgs(['bench', '--level', LEVELS_GLOB, '--controller', 'all', '--runs', '5']);
  assert.ok(args !== 'help');
  assert.deepStrictEqual(args.levelPatterns, [LEVELS_GLOB]);
  assert.deepStrictEqual(args.controllers, ['cascade-pid', 'se3', 'lqr']);
  assert.deepStrictEqual(args.seeds, [1, 2, 3, 4, 5]);
  assert.equal(args.outPath, undefined);
});

test('参数解析：默认值（controller=all、runs=1）与 --out / --seed 优先', () => {
  const args = parseBenchArgs(['bench', '--level', 'l.json', '--out', 'o.json']);
  assert.ok(args !== 'help');
  assert.deepStrictEqual(args.controllers, ['cascade-pid', 'se3', 'lqr']);
  assert.deepStrictEqual(args.seeds, [1]);
  assert.equal(args.outPath, 'o.json');
  const seeded = parseBenchArgs(['bench', '--level', 'l.json', '--runs', '3', '--seed', '5..6']);
  assert.ok(seeded !== 'help');
  assert.deepStrictEqual(seeded.seeds, [5, 6]);
});

test('参数解析：非法输入抛错并附用法', () => {
  assert.throws(() => parseBenchArgs(['bench']), /--level/);
  assert.throws(() => parseBenchArgs(['bench', '--level', 'l.json', '--controller', 'bogus']), /未知控制器/);
  assert.throws(() => parseBenchArgs(['bench', '--level', 'l.json', '--runs', '0']), /正整数/);
  assert.throws(() => parseBenchArgs(['bench', '--level', 'l.json', '--runs', 'x']), /正整数/);
  assert.throws(() => parseBenchArgs(['fly']), /未知子命令/);
  assert.throws(() => parseBenchArgs(['bench', '--level']), /缺少参数/);
});

test('参数解析：--help 返回帮助标志', () => {
  assert.equal(parseBenchArgs(['bench', '--help']), 'help');
});

test('控制器展开：all → 三个；单名/逗号多选 → 对应列表', () => {
  assert.deepStrictEqual(expandControllers('all'), ['cascade-pid', 'se3', 'lqr']);
  assert.deepStrictEqual(expandControllers('se3'), ['se3']);
  assert.deepStrictEqual(expandControllers('cascade-pid,lqr'), ['cascade-pid', 'lqr']);
});

test('种子规格：范围/逗号/去重；非法范围抛错', () => {
  assert.deepStrictEqual(parseSeeds('1..3'), [1, 2, 3]);
  assert.deepStrictEqual(parseSeeds('3,1,3'), [1, 3]);
  assert.throws(() => parseSeeds('3..1'), /范围非法/);
  assert.throws(() => parseSeeds('0'), /正整数/);
});

test('关卡加载：mission/ 兜底到 packages/mission，glob 命中 6 个内置关卡', () => {
  const files = expandLevelPatterns([LEVELS_GLOB]);
  assert.equal(files.length, 6, files.join('\n'));
  const levels = loadLevels([LEVELS_GLOB]);
  assert.deepStrictEqual(
    levels.map((level) => level.id),
    ['hover-01', 'square-01', 'gate-01', 'urban-wind', 'warehouse', 'formation'],
  );
});

test('关卡加载：目录参数展开 *.json', () => {
  const files = expandLevelPatterns(['mission/levels']);
  assert.equal(files.length, 6);
  assert.throws(() => expandLevelPatterns(['mission/levels/none-*.json']), /未匹配到文件/);
});

test('关卡加载：非法关卡报完整字段路径', () => {
  const directory = mkdtempSync(join(tmpdir(), 'aeroforge-level-'));
  const bad = join(directory, 'bad.json');
  const noName = join(directory, 'noname.json');
  writeFileSync(bad, JSON.stringify({ id: 'x', name: 'x', difficulty: 2, course: 'figure8', durationSeconds: 10, drone: {}, wind: { mean: [0, 0, 0], turbulenceSigma: 0 }, obstacles: [], scoring: { weights: { time: 1 } } }));
  writeFileSync(noName, JSON.stringify({ id: 'x', difficulty: 2, course: 'square', durationSeconds: 10, drone: {}, wind: { mean: [0, 0, 0], turbulenceSigma: 0 }, obstacles: [], scoring: { weights: { time: 1 } } }));
  try {
    assert.throws(() => loadLevels([bad]), /course: 不受支持/);
    assert.throws(() => loadLevels([noName]), /name: /);
  } finally {
    rmSync(directory, { recursive: true, force: true });
  }
});

test('bench 通路：cascade 悬停单种子完成并给出五项分项', () => {
  const [level] = loadLevels([LEVELS_GLOB]).filter((candidate) => candidate.id === 'hover-01');
  const summary = benchLevel(level!, 'cascade-pid', [1]);
  assert.equal(summary.rows.length, 1);
  const row = summary.rows[0]!;
  assert.equal(row.diverged, false);
  assert.ok(row.total > 60, `total=${row.total.toFixed(1)}`);
  assert.ok(row.aircraft[0]!.completionTime !== null, '应完成悬停任务');
  assert.equal(Object.keys(row.aircraft[0]!.components).length, 5);
  assert.equal(summary.divergedRuns, 0);
});

test('bench 通路：LQR 方形航线文档化发散（总分 0）', () => {
  const [level] = loadLevels([LEVELS_GLOB]).filter((candidate) => candidate.id === 'square-01');
  const summary = benchLevel(level!, 'lqr', [1]);
  const row = summary.rows[0]!;
  assert.equal(row.diverged, true);
  assert.equal(row.total, 0);
  assert.equal(summary.divergenceRate, 1);
  assert.equal(summary.stdScore, 0);
});

test('bench 通路：编队三机逐机评分后取平均', () => {
  const [level] = loadLevels([LEVELS_GLOB]).filter((candidate) => candidate.id === 'formation');
  const summary = benchLevel(level!, 'cascade-pid', [1]);
  const row = summary.rows[0]!;
  assert.equal(row.aircraft.length, 3);
  const expected = row.aircraft.reduce((sum, aircraft) => sum + aircraft.total, 0) / 3;
  assert.ok(Math.abs(row.total - expected) < 1e-6);
});

test('bench 报告：表格与 JSON 结构完整（含失败定位字段）', () => {
  const levels = loadLevels([LEVELS_GLOB]).filter((candidate) => candidate.id === 'hover-01');
  const report = runBench(levels, ['cascade-pid'], [1, 2]);
  assert.deepStrictEqual(report.seeds, [1, 2]);
  assert.equal(report.summaries.length, 1);
  const text = formatReport(report);
  for (const token of ['hover-01', 'cascade-pid', '汇总', '稳定性', '发散']) {
    assert.ok(text.includes(token), `表格缺少 "${token}"`);
  }
  const json = reportToJson(report) as {
    summaries: { runs: { seed: number; total: number; aircraft: { components: object; failures: unknown[]; impactSpeed: number }[] }[] }[];
  };
  const run = json.summaries[0]!.runs[0]!;
  assert.equal(run.seed, 1);
  assert.ok(run.total > 0);
  assert.equal(Object.keys(run.aircraft[0]!.components).length, 5);
  assert.ok(Array.isArray(run.aircraft[0]!.failures));
  assert.equal(typeof run.aircraft[0]!.impactSpeed, 'number');
});

test('bench 稳定性：无风关卡 10 种子总分标准差 < 5（原判据）', () => {
  const [level] = loadLevels([LEVELS_GLOB]).filter((candidate) => candidate.id === 'hover-01');
  const summary = benchLevel(level!, 'cascade-pid', [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]);
  assert.equal(summary.windDisturbed, false);
  assert.equal(summary.successfulRuns, 10);
  assertScoreStability(summary);
  assert.ok(summary.stdScore < 5, `std=${summary.stdScore.toFixed(2)}`);
});

test('bench 判据：有风关卡走完成率/发散率分支（urban-wind 10 种子）', () => {
  const [level] = loadLevels([LEVELS_GLOB]).filter((candidate) => candidate.id === 'urban-wind');
  const seeds = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10];
  const summary = benchLevel(level!, 'cascade-pid', seeds);
  assert.equal(summary.windDisturbed, true);
  assert.equal(summary.divergenceRate, 0);
  assert.equal(summary.completionRate, 1);
  assert.equal(summary.stable, true);
  assertScoreStability(summary);
  const text = formatReport({ seeds, runsPerLevel: seeds.length, summaries: [summary] });
  assert.ok(text.includes('完成率 100% ≥ 90% 且 发散率 0%（通过）'), text);
  assert.ok(!text.includes('稳定性：'), '有风关卡不应显示标准差判据');
});

test('bench 判据：风扰分类边界（mean=0.5、σ=0.3 归无风）', () => {
  const base = loadLevels([LEVELS_GLOB]).find((level) => level.id === 'hover-01')!;
  const withWind = (mean: readonly [number, number, number], sigma: number) => ({
    ...base,
    wind: { mean, turbulenceSigma: sigma },
  });
  assert.equal(isWindDisturbed(withWind([0.5, 0, 0], 0.3)), false);
  assert.equal(isWindDisturbed(withWind([0.51, 0, 0], 0)), true);
  assert.equal(isWindDisturbed(withWind([0, 0, 0], 0.31)), true);
  assert.equal(isWindDisturbed(base), false);
});