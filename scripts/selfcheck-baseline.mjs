import { createHash } from 'node:crypto';
import { readFileSync, writeFileSync } from 'node:fs';
import { spawnSync } from 'node:child_process';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const constantsPath = join(root, 'packages/sim-core/src/constants.ts');
const tscPath = join(root, 'node_modules/typescript/bin/tsc');
const testPath = join(root, 'packages/sim-core/dist/quadrotor.test.js');
const coefficientTestPath = join(root, 'scripts/baseline-k-t.test.mjs');
const originalNeedle = 'export const THRUST_COEFFICIENT = 8.54858e-6;';
const mutatedNeedle = 'export const THRUST_COEFFICIENT = 8.54858e-6 * 1.1;';
const testNamePattern =
  '验收：(悬停 10s|自由落体 1.0s|无阻力无风悬停 60s)|k_T 固定转子速度推力锚点';
const digest = (buffer) => createHash('sha256').update(buffer).digest('hex');

function runNode(args) {
  return spawnSync(process.execPath, args, {
    cwd: root,
    encoding: 'utf8',
    timeout: 120_000,
    maxBuffer: 10 * 1024 * 1024,
  });
}

function build() {
  const result = runNode([tscPath, '-b']);
  if (result.status !== 0) {
    process.stdout.write(result.stdout ?? '');
    process.stderr.write(result.stderr ?? '');
  }
  return result.status === 0;
}

function runPhysicsTests() {
  const result = runNode([
    '--test',
    `--test-name-pattern=${testNamePattern}`,
    '--test-reporter=tap',
    testPath,
    coefficientTestPath,
  ]);
  const output = `${result.stdout ?? ''}${result.stderr ?? ''}`;
  const summary = Object.fromEntries(
    [...output.matchAll(/^# (tests|pass|fail) (\d+)$/gm)].map((match) => [
      match[1],
      Number(match[2]),
    ]),
  );
  const failures = [...output.matchAll(/^not ok \d+ - (.+)$/gm)].map(
    (match) => match[1],
  );
  return { result, output, summary, failures };
}

function printRun(label, run) {
  console.log(`\n=== ${label} ===`);
  console.log(run.output.trimEnd());
  console.log(
    `SUMMARY ${label}: exit=${run.result.status} tests=${run.summary.tests ?? 0} ` +
      `pass=${run.summary.pass ?? 0} fail=${run.summary.fail ?? 0}`,
  );
}

function isGreen(run) {
  return (
    run.result.status === 0 &&
    run.summary.tests === 4 &&
    run.summary.pass === 4 &&
    run.summary.fail === 0
  );
}

function isMeaningfulRed(run) {
  return (
    run.result.status !== 0 &&
    run.summary.tests === 4 &&
    run.summary.fail >= 1 &&
    run.failures.some((name) => name.includes('k_T 固定转子速度推力锚点'))
  );
}

const original = readFileSync(constantsPath);
const source = original.toString('utf8');
if (
  !source.includes(originalNeedle) ||
  source.indexOf(originalNeedle) !== source.lastIndexOf(originalNeedle)
) {
  console.error(
    '基准无效：constants.ts 中未找到唯一的 k_T 定义，未修改任何文件。',
  );
  process.exitCode = 1;
} else {
  console.log(`原始 SHA-256：${digest(original)}`);
  console.log(
    '正对照：重建并运行 3 个真实物理验收测试 + 1 个固定 k_T 推力锚点。',
  );
  if (!build()) {
    console.error('基准无效：原始代码重建失败。');
    process.exitCode = 1;
  } else {
    const baseline = runPhysicsTests();
    printRun('修改前（正对照）', baseline);
    if (!isGreen(baseline)) {
      console.error('基准无效：原始物理基准不是 4/4 通过。');
      process.exitCode = 1;
    } else {
      let restored = false;
      let rebuildSucceeded = false;
      try {
        const mutated = Buffer.from(
          source.replace(originalNeedle, mutatedNeedle),
          'utf8',
        );
        writeFileSync(constantsPath, mutated);
        console.log('\n变异：THRUST_COEFFICIENT × 1.1，重建并运行同一组测试。');
        if (!build()) {
          console.error('基准无效：变异版本重建失败，无法证明测试有效性。');
          process.exitCode = 1;
        } else {
          const changedRun = runPhysicsTests();
          printRun('修改后（k_T × 1.1）', changedRun);
          if (!isMeaningfulRed(changedRun)) {
            console.error(
              '基准无效：k_T × 1.1 后，真实物理验收测试未按预期失败。',
            );
            process.exitCode = 1;
          } else {
            console.log(
              '变异有效性通过：固定转速推力锚点捕获到 k_T 参数回归。',
            );
          }
        }
      } finally {
        writeFileSync(constantsPath, original);
        restored = readFileSync(constantsPath).equals(original);
        console.log(
          `\n恢复确认：${restored ? '原文逐字节恢复成功' : '恢复失败'}`,
        );
        console.log(`恢复后 SHA-256：${digest(readFileSync(constantsPath))}`);
        rebuildSucceeded = build();
        if (!restored || !rebuildSucceeded) process.exitCode = 1;
        if (restored && rebuildSucceeded) {
          const restoredRun = runPhysicsTests();
          printRun('恢复后（负对照复测）', restoredRun);
          if (!isGreen(restoredRun)) process.exitCode = 1;
        }
      }
      if (process.exitCode !== 1) {
        console.log(
          '\nBASELINE_SELFCHECK_PASS：修改前绿、k_T × 1.1 后红、恢复后绿。',
        );
      }
    }
  }
}
