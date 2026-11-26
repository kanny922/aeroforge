/**
 * 关卡 DSL 校验测试：合法解析、未知字段、类型/范围错误、单阵风上限、
 * ringGate size 拒绝、航点课程下限，以及「一次报全部问题 + 完整字段路径」。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { parseLevelSpec } from './schema.js';
import { LevelValidationError } from './types.js';

function validLevel(): Record<string, unknown> {
  return {
    id: 'test-01',
    name: '测试',
    difficulty: 2,
    course: 'square',
    durationSeconds: 12,
    drone: { mass: 1.5, batteryMah: 5000 },
    wind: { mean: [0, 0, 0], turbulenceSigma: 0.2 },
    obstacles: [{ kind: 'tower', center: [1, 2] }],
    scoring: { weights: { time: 0.5, deviation: 0.5 } },
  };
}

function issuesOf(mutate: (level: Record<string, unknown>) => void): string[] {
  const level = validLevel();
  mutate(level);
  try {
    parseLevelSpec(level);
  } catch (error) {
    assert.ok(error instanceof LevelValidationError);
    return error.issues.map((issue) => `${issue.path}: ${issue.message}`);
  }
  assert.fail('应当校验失败');
}

test('schema：合法关卡解析并保留字段', () => {
  const spec = parseLevelSpec(validLevel());
  assert.equal(spec.id, 'test-01');
  assert.equal(spec.course, 'square');
  assert.deepStrictEqual(spec.wind.mean, [0, 0, 0]);
  assert.equal(spec.obstacles[0]!.kind, 'tower');
  assert.deepStrictEqual(spec.obstacles[0]!.center, [1, 2]);
});

test('schema：未知字段与拼写错误被拒绝（完整路径）', () => {
  const issues = issuesOf((level) => {
    level.durationSecond = 9;
    level.scoring = { weight: { time: 1 } };
  });
  assert.ok(issues.some((issue) => issue.endsWith('.durationSecond: 未知字段')), issues.join('\n'));
  assert.ok(issues.some((issue) => issue.startsWith('scoring.weight: 未知字段')), issues.join('\n'));
});

test('schema：数值越界与类型错误一次报全（含数组下标）', () => {
  const issues = issuesOf((level) => {
    level.difficulty = 9;
    level.wind = { mean: [0, 'x', 0], turbulenceSigma: -1 };
    level.scoring = { weights: { time: 2 } };
  });
  assert.ok(issues.some((issue) => issue.startsWith('difficulty: 超过上限')), issues.join('\n'));
  assert.ok(issues.some((issue) => issue.startsWith('wind.mean[1]: 期望有限数字')), issues.join('\n'));
  assert.ok(issues.some((issue) => issue.startsWith('wind.turbulenceSigma: 低于下限')), issues.join('\n'));
  assert.ok(issues.some((issue) => issue.startsWith('scoring.weights.time: 超过上限')), issues.join('\n'));
});

test('schema：阵风最多 1 条（内核 WindConfig 限制）', () => {
  const issues = issuesOf((level) => {
    level.wind = {
      mean: [0, 0, 0],
      turbulenceSigma: 0,
      gusts: [
        { t0: 1, duration: 2, amplitude: 3, direction: [1, 0, 0] },
        { t0: 5, duration: 2, amplitude: 3, direction: [0, 1, 0] },
      ],
    };
  });
  assert.ok(issues.some((issue) => issue.startsWith('wind.gusts: ')), issues.join('\n'));
});

test('schema：ringGate 不接受 size；waypoints 课程至少 2 航点', () => {
  const issues = issuesOf((level) => {
    level.obstacles = [{ kind: 'ringGate', center: [0, 0], size: [1, 1, 1] }];
    level.course = 'waypoints';
    level.waypoints = [{ p: [0, 0, -2] }];
  });
  assert.ok(issues.some((issue) => issue.startsWith('obstacles[0].size: ')), issues.join('\n'));
  assert.ok(issues.some((issue) => issue.startsWith('waypoints: ')), issues.join('\n'));
});

test('schema：未知 course / 非对象 / 空权重均拒绝', () => {
  assert.ok(issuesOf((level) => (level.course = 'figure8')).some((issue) => issue.startsWith('course: ')));
  assert.throws(() => parseLevelSpec(null), LevelValidationError);
  assert.ok(issuesOf((level) => (level.scoring = { weights: {} })).some((issue) => issue.startsWith('scoring.weights: ')));
});

test('schema：错误消息包含全部路径（可直接打印给用户）', () => {
  try {
    parseLevelSpec({
      ...validLevel(),
      id: '',
      wind: { mean: [0, 0], turbulenceSigma: 'x' },
    });
  } catch (error) {
    assert.ok(error instanceof LevelValidationError);
    const message = error.message;
    assert.ok(message.includes('id: '), message);
    assert.ok(message.includes('wind.mean: '), message);
    assert.ok(message.includes('wind.turbulenceSigma: '), message);
    return;
  }
  assert.fail('应当校验失败');
});