import assert from 'node:assert/strict';
import { test } from 'node:test';
import { RingBuffer } from './ring-buffer.js';

test('环形缓冲：按写入顺序读取，越界返回 undefined', () => {
  const ring = new RingBuffer<number>(3);
  assert.equal(ring.length, 0);
  assert.equal(ring.at(0), undefined);
  ring.push(1);
  ring.push(2);
  ring.push(3);
  assert.equal(ring.length, 3);
  assert.equal(ring.at(0), 1);
  assert.equal(ring.at(2), 3);
  assert.equal(ring.at(3), undefined);
  assert.deepStrictEqual(ring.toArray(), [1, 2, 3]);
});

test('环形缓冲：写满后覆盖最旧元素', () => {
  const ring = new RingBuffer<number>(3);
  for (const value of [1, 2, 3, 4, 5]) ring.push(value);
  assert.equal(ring.length, 3);
  assert.deepStrictEqual(ring.toArray(), [3, 4, 5]);
  assert.equal(ring.oldest(), 3);
  assert.equal(ring.newest(), 5);
});

test('环形缓冲：clear 与 forEach', () => {
  const ring = new RingBuffer<string>(4);
  for (const value of ['a', 'b']) ring.push(value);
  const seen: string[] = [];
  ring.forEach((value) => seen.push(value));
  assert.deepStrictEqual(seen, ['a', 'b']);
  ring.clear();
  assert.equal(ring.length, 0);
  assert.equal(ring.at(0), undefined);
});
