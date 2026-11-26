import assert from 'node:assert/strict';
import { test } from 'node:test';
import { nearestSnapshotIndex, selectReplayPair } from './replay.js';

const history = [{ time: 0 }, { time: 1 }, { time: 2 }, { time: 3 }];

test('回放选择包含目标时间的相邻快照', () => {
  assert.deepEqual(selectReplayPair(history, 1.4), { before: history[1], after: history[2] });
  assert.deepEqual(selectReplayPair(history, -5), { before: history[0], after: history[1] });
  assert.deepEqual(selectReplayPair(history, 9), { before: history[2], after: history[3] });
});

test('空历史无回放帧，单帧历史前后相同', () => {
  assert.equal(selectReplayPair([], 1), null);
  assert.deepEqual(selectReplayPair([history[0]!], 1), { before: history[0], after: history[0] });
});

test('最近帧索引用于时间轴拖动', () => {
  assert.equal(nearestSnapshotIndex(history, 1.6), 2);
  assert.equal(nearestSnapshotIndex([], 1), -1);
});
