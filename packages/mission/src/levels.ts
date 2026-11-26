/**
 * 内置关卡加载：读取 packages/mission/levels/*.json 并经 schema 校验。
 * 路径锚定模块位置（dist/../levels），与进程 cwd 无关；
 * 排序按 difficulty → id，保证 bench 输出顺序稳定。
 * 参考：docs/spec.md §11。
 */

import { readdirSync, readFileSync } from 'node:fs';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseLevelSpec } from './schema.js';
import type { LevelSpec } from './types.js';

/** 内置关卡目录（源码树与 dist 均解析到包根的 levels/） */
export const BUILTIN_LEVELS_DIR = fileURLToPath(new URL('../levels/', import.meta.url));

/** 读取并校验单个关卡文件 */
export function loadLevelFile(path: string): LevelSpec {
  const raw = readFileSync(path, 'utf8');
  let parsed: unknown;
  try {
    parsed = JSON.parse(raw);
  } catch (error) {
    throw new Error(`关卡文件 ${path} 不是合法 JSON：${(error as Error).message}`);
  }
  return parseLevelSpec(parsed);
}

/** 读取目录下全部 *.json 关卡（按 difficulty、id 排序） */
export function loadLevelsFromDirectory(directory = BUILTIN_LEVELS_DIR): LevelSpec[] {
  const files = readdirSync(directory).filter((file) => file.endsWith('.json')).sort();
  const levels = files.map((file) => loadLevelFile(join(directory, file)));
  return levels.sort((a, b) => a.difficulty - b.difficulty || a.id.localeCompare(b.id));
}

/** 全部内置关卡 */
export function loadBuiltinLevels(): LevelSpec[] {
  return loadLevelsFromDirectory();
}

/** 按 id 取内置关卡（不存在抛错并列出可用 id） */
export function loadBuiltinLevel(id: string): LevelSpec {
  const level = loadBuiltinLevels().find((candidate) => candidate.id === id);
  if (!level) {
    const available = loadBuiltinLevels().map((candidate) => candidate.id).join(', ');
    throw new Error(`未知内置关卡 ${id}（可用：${available}）`);
  }
  return level;
}

/** LLM 生成失败时的兜底关卡（square-01） */
export function fallbackLevel(): LevelSpec {
  return loadBuiltinLevel('square-01');
}