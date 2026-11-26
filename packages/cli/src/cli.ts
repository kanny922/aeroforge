#!/usr/bin/env node
/**
 * aeroforge CLI 入口（bin: aeroforge）。当前唯一子命令：bench。
 * bench = 关卡 × 控制器 × 种子 的确定性闭环仿真，经 mission 评分引擎输出
 * 总分 + 五个分项（雷达图数据）+ 失败定位 + 撞击速度；全部走 EKF 默认路径。
 */

import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname } from 'node:path';
import { parseBenchArgs, USAGE } from './args.js';
import { formatReport, reportToJson, runBench } from './bench.js';
import { loadLevels } from './level.js';

function main(argv: readonly string[]): void {
  const args = parseBenchArgs(argv);
  if (args === 'help') {
    console.log(USAGE);
    return;
  }
  const levels = loadLevels(args.levelPatterns);
  const report = runBench(levels, args.controllers, args.seeds);
  console.log(formatReport(report));
  if (args.outPath) {
    mkdirSync(dirname(args.outPath), { recursive: true });
    writeFileSync(args.outPath, JSON.stringify(reportToJson(report), null, 2));
    console.log(`结果已导出：${args.outPath}`);
  }
}

try {
  main(process.argv.slice(2));
} catch (error) {
  console.error(`错误：${error instanceof Error ? error.message : String(error)}`);
  process.exitCode = 1;
}