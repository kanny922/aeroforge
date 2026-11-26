/** CLI 配置解析测试：默认值、完整参数、非法输入、关卡路径回退。 */

import assert from 'node:assert/strict';
import { existsSync } from 'node:fs';
import { test } from 'node:test';
import { DEFAULT_LEVEL, DEFAULT_PORT, parseServerArgs, resolveLevelPath, serverUsage } from './config.js';

test('默认配置：mode=a / port=14550 / square-01', () => {
  assert.deepStrictEqual(parseServerArgs([]), {
    mode: 'a',
    port: DEFAULT_PORT,
    levelPath: DEFAULT_LEVEL,
  });
});

test('完整 CLI 参数与帮助', () => {
  assert.deepStrictEqual(
    parseServerArgs(['--mode', 'b', '--port', '14551', '--level', 'mission/levels/gate-01.json']),
    { mode: 'b', port: 14551, levelPath: 'mission/levels/gate-01.json' },
  );
  assert.equal(parseServerArgs(['--help']), 'help');
  assert.ok(serverUsage().includes('--mode a|b'));
});

test('非法参数抛错', () => {
  assert.throws(() => parseServerArgs(['--mode', 'c']), /--mode/);
  assert.throws(() => parseServerArgs(['--port', '0']), /1–65535/);
  assert.throws(() => parseServerArgs(['--port', '65536']), /1–65535/);
  assert.throws(() => parseServerArgs(['--port']), /缺少参数/);
  assert.throws(() => parseServerArgs(['--level']), /缺少参数/);
  assert.throws(() => parseServerArgs(['--bogus']), /未知参数/);
});

test('mission/ 关卡路径回退到 packages/mission/levels/', () => {
  const resolved = resolveLevelPath('mission/levels/square-01.json');
  assert.ok(existsSync(resolved), resolved);
  assert.ok(resolved.replaceAll('\\', '/').endsWith('packages/mission/levels/square-01.json'));
  assert.equal(resolveLevelPath('mission/levels/none.json'), 'mission/levels/none.json');
});