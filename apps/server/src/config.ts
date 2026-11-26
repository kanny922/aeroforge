/**
 * UDP 桥接服务配置与命令行解析。
 * 模式 A：仿真机是被控对象（外部 PX4 SITL 发位置设定值，本服务回传感器真值）。
 * 模式 B：仿真机是 SITL 替身（QGC 连接，验证 MAVLink 协议兼容）。
 * CLI：node apps/server/dist/index.js --mode a|b --port 14550 --level mission/levels/square-01.json
 */

import { existsSync } from 'node:fs';
import { join } from 'node:path';

export type BridgeMode = 'a' | 'b';

export interface ServerConfig {
  readonly mode: BridgeMode;
  readonly port: number;
  readonly levelPath: string;
}

export const DEFAULT_PORT = 14_550;
export const DEFAULT_LEVEL = 'mission/levels/square-01.json';

export function serverUsage(): string {
  return [
    'AeroForge MAVLink UDP 桥接',
    '用法：node apps/server/dist/index.js [--mode a|b] [--port 14550] [--level FILE]',
    '',
    '  --mode a  仿真机作为被控对象（外部 PX4 SITL 发位置指令）',
    '  --mode b  仿真机作为 SITL 替身（QGroundControl 连接）',
    '  --port N  UDP 监听端口（1–65535，默认 14550）',
    '  --level F 关卡 JSON（mission/ 前缀可回退到 packages/mission/levels/）',
  ].join('\n');
}

function parsePort(value: string): number {
  const port = Number(value);
  if (!Number.isInteger(port) || port < 1 || port > 65_535) {
    throw new Error(`--port 必须是 1–65535 的整数：${value}`);
  }
  return port;
}

/** argv 不含 node/script；--help 返回字符串标志 */
export function parseServerArgs(argv: readonly string[]): ServerConfig | 'help' {
  let mode: BridgeMode = 'a';
  let port = DEFAULT_PORT;
  let levelPath = DEFAULT_LEVEL;
  for (let i = 0; i < argv.length; i++) {
    const argument = argv[i]!;
    if (argument === '--help' || argument === '-h') return 'help';
    const value = argv[i + 1];
    switch (argument) {
      case '--mode':
        if (value !== 'a' && value !== 'b') throw new Error('--mode 必须是 a 或 b');
        mode = value;
        i += 1;
        break;
      case '--port':
        if (value === undefined) throw new Error('--port 缺少参数');
        port = parsePort(value);
        i += 1;
        break;
      case '--level':
        if (value === undefined) throw new Error('--level 缺少参数');
        levelPath = value;
        i += 1;
        break;
      default:
        throw new Error(`未知参数：${argument}`);
    }
  }
  return { mode, port, levelPath };
}

/** mission/ 是给用户的简写；仓库内实际关卡在 packages/mission/levels/ */
export function resolveLevelPath(path: string): string {
  if (existsSync(path) || !path.startsWith('mission/levels/')) return path;
  const fallback = join('packages/mission/levels', path.slice('mission/levels/'.length));
  return existsSync(fallback) ? fallback : path;
}