#!/usr/bin/env node
/**
 * 生成【合成】回放日志 —— 仅用于验证回放管线本身是否工作，**不是真实验证**。
 *
 * 做法：用「精确指数映射」（q ← q ⊗ exp(ω·dt/2)，1 ms 步长）生成参考姿态，
 * 再把同一组 ω 以 200 Hz 采样写成 CSV。回放脚本用我们 5 ms 的切线近似积分器
 * 复现它，误差反映的是【我们积分器的截断误差】，而不是与真实世界的差异。
 *
 * 用法：node scripts/make-synthetic-log.mjs --out logs/synthetic.csv
 * 输出头部含 SYNTHETIC 标记，防止被误当成真实日志。
 */

import { writeFileSync, mkdirSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { quat, vec3 } from '../packages/sim-core/dist/index.js';

function parseArgs(argv) {
  const args = { out: 'logs/synthetic.csv', seconds: 8 };
  for (let i = 0; i < argv.length; i++) {
    if (argv[i] === '--out') args.out = argv[++i];
    else if (argv[i] === '--seconds') args.seconds = Number(argv[++i]);
  }
  return args;
}

/** 平滑机动：三轴角速率幅值 ≤ 3 rad/s */
function omegaAt(t) {
  return vec3.vec3(
    3 * Math.sin(2 * Math.PI * 0.7 * t) * Math.sin(2 * Math.PI * 0.11 * t),
    2.5 * Math.cos(2 * Math.PI * 0.5 * t),
    1.5 * Math.sin(2 * Math.PI * 1.3 * t),
  );
}

function main() {
  const args = parseArgs(process.argv.slice(2));
  const fineDt = 0.001;
  const sampleEvery = 5; // 1ms × 5 = 200 Hz
  const totalSteps = Math.round(args.seconds / fineDt);
  let q = quat.IDENTITY_QUATERNION;
  const rows = [];
  for (let step = 0; step <= totalSteps; step++) {
    const t = step * fineDt;
    const omega = omegaAt(t);
    if (step % sampleEvery === 0) {
      rows.push(
        `${t.toFixed(4)},${omega.x.toFixed(6)},${omega.y.toFixed(6)},${omega.z.toFixed(6)},` +
          `${q.w.toFixed(9)},${q.x.toFixed(9)},${q.y.toFixed(9)},${q.z.toFixed(9)}`,
      );
    }
    // 精确指数映射：对步内恒定 ω 是精确解
    const speed = vec3.length(omega);
    if (speed > 1e-12) {
      q = quat.normalize(quat.multiply(q, quat.fromAxisAngle(vec3.scale(omega, 1 / speed), speed * fineDt)));
    }
  }
  const header = '# SYNTHETIC — 合成日志，仅用于验证回放管线，不是真实飞行数据\nt,gx,gy,gz,qw,qx,qy,qz';
  const path = resolve(args.out);
  mkdirSync(dirname(path), { recursive: true });
  writeFileSync(path, `${header}\n${rows.join('\n')}\n`, 'utf8');
  console.log(`已生成合成日志: ${args.out}（${rows.length} 样本，${args.seconds}s，含 SYNTHETIC 标记）`);
}

main();
