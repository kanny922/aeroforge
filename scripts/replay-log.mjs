#!/usr/bin/env node
/**
 * 真实飞行日志回放：用日志里的陀螺角速率驱动我们自己的四元数积分器，
 * 与日志记录的真实姿态逐步对比，输出姿态误差（度）。
 *
 * 验证层级（诚实说明）：这是【运动学/积分器验证】——
 *   验证四元数积分、坐标系约定、时间处理能否复现真实传感器数据；
 *   它【不】验证动力学（力矩→角加速度），因为那需要知道该机架的
 *   k_T / k_Q / 惯量 / 力臂，跨机架套参数会得到无意义的数字。
 *
 * 输入 CSV（首行必须是表头，列名大小写不敏感）：
 *   必需: t (s), gx, gy, gz (rad/s 或 deg/s，用 --gyro-unit 指定), qw, qx, qy, qz
 *   姿态四元数约定：body→NED，Hamilton，(w,x,y,z)
 *   若日志只有欧拉角，先自行转成四元数。
 *
 * 用法：
 *   node scripts/replay-log.mjs --log logs/flight.csv
 *   node scripts/replay-log.mjs --log logs/flight.csv --gyro-unit deg --out artifacts/replay.json
 */

import { readFileSync, writeFileSync, mkdirSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { quat, vec3, FIXED_TIMESTEP } from '../packages/sim-core/dist/index.js';

const RAD = Math.PI / 180;

function parseArgs(argv) {
  const args = { log: null, gyroUnit: 'rad', dt: FIXED_TIMESTEP, out: null };
  for (let i = 0; i < argv.length; i++) {
    const key = argv[i];
    if (key === '--log') args.log = argv[++i];
    else if (key === '--gyro-unit') args.gyroUnit = argv[++i];
    else if (key === '--dt') args.dt = Number(argv[++i]);
    else if (key === '--out') args.out = argv[++i];
    else if (key === '--help' || key === '-h') {
      console.log(
        '用法: node scripts/replay-log.mjs --log <csv> [--gyro-unit rad|deg] [--dt 秒] [--out json]\n' +
          'CSV 必需列: t, gx, gy, gz, qw, qx, qy, qz',
      );
      process.exit(0);
    }
  }
  if (!args.log) {
    console.error('缺少 --log <csv>');
    process.exit(2);
  }
  return args;
}

/** 四元数夹角（度），对径等价 */
function angleDeg(a, b) {
  const dot = Math.abs(a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z);
  return (2 * Math.acos(Math.min(1, dot))) / RAD;
}

function parseCsv(path, gyroUnit) {
  const text = readFileSync(path, 'utf8').replace(/^\uFEFF/, '');
  const lines = text
    .split(/\r?\n/)
    .filter((line) => line.trim().length > 0 && !line.trimStart().startsWith('#'));
  if (lines.length < 2) throw new Error('CSV 至少需要表头 + 1 行数据');
  const header = lines[0].split(',').map((name) => name.trim().toLowerCase());
  const index = (name) => {
    const at = header.indexOf(name);
    if (at < 0) throw new Error(`缺少列 "${name}"；实际列: ${header.join(',')}`);
    return at;
  };
  const cols = {
    t: index('t'),
    gx: index('gx'),
    gy: index('gy'),
    gz: index('gz'),
    qw: index('qw'),
    qx: index('qx'),
    qy: index('qy'),
    qz: index('qz'),
  };
  const scale = gyroUnit === 'deg' ? RAD : 1;
  const rows = [];
  for (let i = 1; i < lines.length; i++) {
    const cells = lines[i].split(',');
    const read = (at) => {
      const value = Number(cells[at]);
      if (!Number.isFinite(value)) throw new Error(`第 ${i + 1} 行列 ${at + 1} 不是数字`);
      return value;
    };
    rows.push({
      t: read(cols.t),
      gyro: vec3.vec3(read(cols.gx) * scale, read(cols.gy) * scale, read(cols.gz) * scale),
      q: quat.normalize({ w: read(cols.qw), x: read(cols.qx), y: read(cols.qy), z: read(cols.qz) }),
    });
  }
  for (let i = 1; i < rows.length; i++) {
    if (!(rows[i].t > rows[i - 1].t)) throw new Error(`时间戳非严格递增（第 ${i + 1} 行）`);
  }
  return rows;
}

/**
 * 回放：从首样本姿态出发，按固定 dt 重采样日志陀螺（零阶保持），
 * 用 sim-core 的 quat.integrate 积分；在每个日志采样时刻与真实姿态比对。
 */
function replay(rows, dt) {
  let q = rows[0].q;
  let cursor = 1;
  let next = rows[0].t;
  const errors = [];
  const samples = [];
  const tEnd = rows[rows.length - 1].t;
  for (let step = 0; ; step++) {
    const t = rows[0].t + step * dt;
    if (t > tEnd + 1e-9) break;
    // 找当前时刻对应的日志样本（零阶保持）
    while (cursor < rows.length - 1 && rows[cursor].t <= t + 1e-12) cursor++;
    const holder = rows[Math.max(0, cursor - 1)];
    // 只在与日志采样时刻对齐时记误差（避免插值假设）
    if (Math.abs(holder.t - t) <= dt * 0.5 || next <= t) {
      const truth = holder.q;
      const error = angleDeg(q, truth);
      errors.push(error);
      samples.push({ t, error });
      while (next <= t) next += 1 / 200; // 仅用于节流记录
    }
    q = quat.integrate(q, holder.gyro, dt);
  }
  return { errors, samples };
}

function main() {
  const args = parseArgs(process.argv.slice(2));
  const rows = parseCsv(args.log, args.gyroUnit);
  const dt = args.dt;
  const { errors, samples } = replay(rows, dt);
  if (errors.length === 0) throw new Error('没有可比较的样本');
  const rms = Math.sqrt(errors.reduce((sum, value) => sum + value * value, 0) / errors.length);
  const max = Math.max(...errors);
  const duration = rows[rows.length - 1].t - rows[0].t;
  const summary = {
    log: args.log,
    durationSeconds: Number(duration.toFixed(3)),
    samples: errors.length,
    dt: dt,
    gyroUnit: args.gyroUnit,
    attitudeRmseDeg: Number(rms.toFixed(4)),
    attitudeMaxDeg: Number(max.toFixed(4)),
    finalErrorDeg: Number(errors[errors.length - 1].toFixed(4)),
    note: '运动学/积分器验证：陀螺驱动的姿态复现误差；不验证动力学参数',
  };
  console.log('=== 日志回放结果 ===');
  console.log(`日志: ${args.log}`);
  console.log(`时长: ${summary.durationSeconds}s，样本: ${summary.samples}，dt: ${dt}s，陀螺单位: ${args.gyroUnit}`);
  console.log(`姿态误差 RMSE: ${summary.attitudeRmseDeg}°`);
  console.log(`姿态误差 最大: ${summary.attitudeMaxDeg}°`);
  console.log(`末帧误差: ${summary.finalErrorDeg}°`);
  console.log(`口径: ${summary.note}`);
  if (args.out) {
    mkdirSync(dirname(resolve(args.out)), { recursive: true });
    writeFileSync(resolve(args.out), JSON.stringify({ summary, samples }, null, 2), 'utf8');
    console.log(`已写出: ${args.out}`);
  }
  // 误差随时间增长明显 → 积分器或坐标系有问题，用非零退出码提示
  process.exitCode = rms > 2 ? 1 : 0;
}

main();
