import assert from 'node:assert/strict';
import { test } from 'node:test';
import { isManualKey, manualCommandFromKeys } from './manual-input.js';

test('WASD/QE 映射到俯仰、横滚和垂直速度', () => {
  assert.deepEqual(manualCommandFromKeys(new Set(['KeyW', 'KeyD', 'KeyE'])), { roll: 1, pitch: 1, yaw: 0, vertical: 1 });
  assert.deepEqual(manualCommandFromKeys(new Set(['KeyS', 'KeyA', 'KeyQ'])), { roll: -1, pitch: -1, yaw: 0, vertical: -1 });
});

test('方向键偏航与相反键互相抵消', () => {
  assert.deepEqual(manualCommandFromKeys(new Set(['ArrowLeft', 'ArrowRight', 'KeyW', 'KeyS'])), { roll: 0, pitch: 0, yaw: 0, vertical: 0 });
});

test('仅识别配置内的手动飞行按键', () => {
  assert.equal(isManualKey('KeyW'), true);
  assert.equal(isManualKey('Tab'), false);
  assert.deepEqual(manualCommandFromKeys(new Set()), { roll: 0, pitch: 0, yaw: 0, vertical: 0 });
});
