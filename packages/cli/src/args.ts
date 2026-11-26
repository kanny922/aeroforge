/**
 * bench 子命令参数解析（手写，零第三方依赖——宪法：引入新依赖须先确认）。
 * 语法：aeroforge bench --level <path|glob>[,...] [--controller <name|all>[,...]]
 *        [--runs <n>] [--seed <1..10|1,2,3>] [--out <path>]
 * --seed 与 --runs 同时给出时以 --seed 为准（种子即决定运行次数）。
 */

import { CONTROLLER_NAMES } from './simulate.js';

export interface BenchArgs {
  /** 关卡路径或通配符（可多个，支持逗号分隔；glob 由 level.ts 展开） */
  readonly levelPatterns: readonly string[];
  /** 控制器名列表（已展开 all） */
  readonly controllers: readonly string[];
  readonly seeds: readonly number[];
  readonly outPath: string | undefined;
}

export const USAGE = `用法：aeroforge bench --level <关卡.json|通配符> [选项]
示例：aeroforge bench --level "mission/levels/*.json" --controller cascade-pid --seed 1..10

选项：
  --level <path|glob>       关卡文件/通配符（可重复或逗号分隔），如 mission/levels/*.json
  --controller <name|all>   控制器：${CONTROLLER_NAMES.join(' / ')} / all（默认 all，可逗号分隔）
  --runs <n>                每个控制器重复次数（种子 1..n），默认 1
  --seed <spec>            种子规格：1..10 或 1,3,5（优先于 --runs）
  --out <path>             结果 JSON 输出路径（默认仅打印表格）
  --help                   显示本帮助`;

function valueAfter(argv: readonly string[], flag: string): string | undefined {
  const index = argv.indexOf(flag);
  if (index < 0) return undefined;
  const value = argv[index + 1];
  if (value === undefined || value.startsWith('--')) {
    throw new Error(`选项 ${flag} 缺少参数\n${USAGE}`);
  }
  return value;
}

/** "1..10" / "1,2,3" → 升序去重种子列表 */
export function parseSeeds(spec: string): number[] {
  const seeds: number[] = [];
  for (const part of spec.split(',').map((item) => item.trim()).filter((item) => item.length > 0)) {
    const range = /^(\d+)\.\.(\d+)$/.exec(part);
    if (range) {
      const start = Number(range[1]);
      const end = Number(range[2]);
      if (!Number.isInteger(start) || !Number.isInteger(end) || start < 1 || end < start || end - start > 1000) {
        throw new Error(`--seed 范围非法：${part}`);
      }
      for (let seed = start; seed <= end; seed++) seeds.push(seed);
      continue;
    }
    const single = Number(part);
    if (!Number.isInteger(single) || single < 1) throw new Error(`--seed 必须为正整数，收到 ${part}`);
    seeds.push(single);
  }
  if (seeds.length === 0) throw new Error('--seed 不能为空');
  return [...new Set(seeds)].sort((a, b) => a - b);
}

/** 解析 argv；非法参数抛错并附用法 */
export function parseBenchArgs(argv: readonly string[]): BenchArgs | 'help' {
  if (argv.includes('--help') || argv.includes('-h')) return 'help';
  const command = argv[0];
  if (command !== 'bench') {
    throw new Error(`未知子命令 ${command ?? '(空)'}（当前仅支持 bench）\n${USAGE}`);
  }
  const levelRaw = valueAfter(argv, '--level');
  if (!levelRaw) throw new Error(`缺少必选参数 --level\n${USAGE}`);
  const levelPatterns = levelRaw.split(',').map((item) => item.trim()).filter((item) => item.length > 0);
  if (levelPatterns.length === 0) throw new Error(`--level 不能为空\n${USAGE}`);
  const controllers = expandControllers(valueAfter(argv, '--controller') ?? 'all');
  const runsRaw = valueAfter(argv, '--runs') ?? '1';
  const runs = Number(runsRaw);
  if (!Number.isInteger(runs) || runs < 1) throw new Error(`--runs 必须为正整数，收到 ${runsRaw}`);
  const seedRaw = valueAfter(argv, '--seed');
  const seeds = seedRaw === undefined ? Array.from({ length: runs }, (_, index) => index + 1) : parseSeeds(seedRaw);
  return { levelPatterns, controllers, seeds, outPath: valueAfter(argv, '--out') };
}

/** 展开控制器选择：all → 全部；支持逗号分隔多选；未知名抛错 */
export function expandControllers(selection: string): readonly string[] {
  if (selection === 'all') return [...CONTROLLER_NAMES];
  const names = [...new Set(selection.split(',').map((item) => item.trim()).filter((item) => item.length > 0))];
  if (names.length === 0) throw new Error('--controller 不能为空');
  for (const name of names) {
    if (!CONTROLLER_NAMES.includes(name as (typeof CONTROLLER_NAMES)[number])) {
      throw new Error(`未知控制器 ${name}（支持：${CONTROLLER_NAMES.join(' / ')} / all）`);
    }
  }
  return names;
}