/**
 * 关卡路径解析：支持通配符（"mission/levels/*.json"）、目录、逗号多值，
 * 并对仓库布局做兜底：mission/... → packages/mission/...，levels/... → packages/mission/levels/...
 * （验收命令使用 mission/levels/*.json，而包实际位于 packages/mission）。
 * 文件内容校验统一交给 @aeroforge/mission 的 parseLevelSpec（完整字段路径报错）。
 */

import { existsSync, readdirSync, statSync } from 'node:fs';
import { isAbsolute, join, resolve } from 'node:path';
import { loadLevelFile, type LevelSpec } from '@aeroforge/mission';

const WILDCARD = /[*?]/;

function normalize(pattern: string): string {
  return pattern.replace(/\\/g, '/');
}

function splitPattern(pattern: string): { directory: string; base: string } {
  const normalized = normalize(pattern);
  const slash = normalized.lastIndexOf('/');
  if (slash < 0) return { directory: '.', base: normalized };
  return { directory: normalized.slice(0, slash) || '.', base: normalized.slice(slash + 1) };
}

/** 目录兜底候选：原路径 → packages/<路径> → levels/... → packages/mission/levels/... */
export function directoryCandidates(directory: string): readonly string[] {
  const candidates = [directory];
  if (!isAbsolute(directory)) {
    candidates.push(join('packages', directory));
    if (directory === 'levels' || directory.startsWith('levels/')) {
      candidates.push(join('packages', 'mission', directory));
    }
  }
  return [...new Set(candidates.map((candidate) => resolve(candidate)))];
}

/** 文件兜底候选（相对路径优先原样，再试 packages/ 前缀） */
function fileCandidates(path: string): readonly string[] {
  if (isAbsolute(path)) return [path];
  return [...new Set([path, join('packages', path)].map((candidate) => resolve(candidate)))];
}

function globToRegExp(base: string): RegExp {
  const escaped = base.replace(/[.+^${}()|[\]\\]/g, '\\$&').replace(/\*/g, '.*').replace(/\?/g, '.');
  return new RegExp(`^${escaped}$`);
}

function expandDirectory(directory: string, base: string): string[] {
  const matcher = globToRegExp(base);
  const files: string[] = [];
  for (const candidate of directoryCandidates(directory)) {
    if (!existsSync(candidate) || !statSync(candidate).isDirectory()) continue;
    for (const entry of readdirSync(candidate)) {
      const full = join(candidate, entry);
      if (matcher.test(entry) && statSync(full).isFile()) files.push(full);
    }
  }
  return files;
}

/** 单个参数（文件/目录/通配符）→ 关卡文件绝对路径列表 */
function expandOne(pattern: string): string[] {
  if (WILDCARD.test(pattern)) {
    const { directory, base } = splitPattern(pattern);
    const files = expandDirectory(directory, base);
    if (files.length === 0) {
      const tried = directoryCandidates(directory).join('、');
      throw new Error(`关卡通配符 ${pattern} 未匹配到文件（已尝试目录：${tried}）`);
    }
    return files;
  }
  const { directory, base } = splitPattern(pattern);
  const fileOptions = fileCandidates(pattern).filter((candidate) => existsSync(candidate));
  const file = fileOptions.find((candidate) => statSync(candidate).isFile());
  if (file) return [file];
  const directoryOptions = directoryCandidates(directory).filter(
    (candidate) => existsSync(candidate) && statSync(candidate).isDirectory(),
  );
  for (const candidate of directoryOptions) {
    const target = join(candidate, base);
    if (!existsSync(target)) continue;
    if (statSync(target).isFile()) return [target];
    if (statSync(target).isDirectory()) {
      const files = expandDirectory(target, '*.json');
      if (files.length > 0) return files;
    }
  }
  throw new Error(`关卡文件不存在：${pattern}（已尝试：${[...fileOptions, ...directoryOptions].join('、') || '无'}）`);
}

/** 展开全部 --level 参数（去重、排序，保证输出顺序稳定） */
export function expandLevelPatterns(patterns: readonly string[]): string[] {
  const files = patterns.flatMap((pattern) => expandOne(pattern));
  return [...new Set(files.map((file) => resolve(file)))].sort();
}

/** 加载并校验全部关卡（按难度、id 排序，保证表格输出稳定） */
export function loadLevels(patterns: readonly string[]): LevelSpec[] {
  const files = expandLevelPatterns(patterns);
  return files
    .map((file) => loadLevelFile(file))
    .sort((a, b) => a.difficulty - b.difficulty || a.id.localeCompare(b.id));
}