import { readFileSync, writeFileSync } from 'node:fs';
import { resolve } from 'node:path';

const coveragePath = resolve('coverage/lcov.info');
const records = readFileSync(coveragePath, 'utf8').split('end_of_record');
let simCoreFiles = 0;
let simCoreTotalLines = 0;
let simCoreCoveredLines = 0;
let overallTotalLines = 0;
let overallCoveredLines = 0;

for (const record of records) {
  const source = /^SF:(.+)$/m.exec(record)?.[1]?.replaceAll('\\', '/');
  if (!source || source.includes('.test.js') || source.includes('.spec.js'))
    continue;
  const isSimCore = source.includes('packages/sim-core/dist/');
  if (isSimCore) simCoreFiles += 1;
  for (const match of record.matchAll(/^DA:(\d+),(\d+)/gm)) {
    const covered = Number(match[2]) > 0;
    overallTotalLines += 1;
    if (covered) overallCoveredLines += 1;
    if (isSimCore) {
      simCoreTotalLines += 1;
      if (covered) simCoreCoveredLines += 1;
    }
  }
}

if (simCoreFiles === 0 || simCoreTotalLines === 0 || overallTotalLines === 0) {
  console.error('覆盖率检查失败：LCOV 中没有有效的整体或 sim-core 行数据。');
  process.exitCode = 1;
} else {
  const overallPercent = (overallCoveredLines / overallTotalLines) * 100;
  const simCorePercent = (simCoreCoveredLines / simCoreTotalLines) * 100;
  const summary = {
    overall: {
      coveredLines: overallCoveredLines,
      totalLines: overallTotalLines,
      lineCoveragePercent: Number(overallPercent.toFixed(2)),
      thresholdPercent: 60,
    },
    simCore: {
      files: simCoreFiles,
      coveredLines: simCoreCoveredLines,
      totalLines: simCoreTotalLines,
      lineCoveragePercent: Number(simCorePercent.toFixed(2)),
      thresholdPercent: 80,
    },
  };
  writeFileSync(
    'coverage/summary.json',
    `${JSON.stringify(summary, null, 2)}\n`,
  );
  console.log(
    `OVERALL_LINE_COVERAGE ${overallPercent.toFixed(2)}% ` +
      `(${overallCoveredLines}/${overallTotalLines})，门禁 ≥60%`,
  );
  console.log(
    `SIM_CORE_LINE_COVERAGE ${simCorePercent.toFixed(2)}% ` +
      `(${simCoreCoveredLines}/${simCoreTotalLines})，门禁 ≥80%`,
  );
  if (overallPercent < 60 || simCorePercent < 80) {
    console.error('行覆盖率未达到整体 60% 或 sim-core 80% 门禁。');
    process.exitCode = 1;
  }
}
