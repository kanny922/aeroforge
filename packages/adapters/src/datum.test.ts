/**
 * 局部基准换算测试：互逆性、1° 纬度/米的比例、经度随纬度缩放、基准拒绝越界。
 * 数值预期由公式直接给出（1/111320 度/米），不使用被测函数的反函数自证。
 */

import assert from 'node:assert/strict';
import { test } from 'node:test';
import {
  createLocalDatum,
  geodeticToLocalNed,
  isWithinDatumRange,
  localNedToGeodetic,
  MAX_ABSOLUTE_LATITUDE_DEG,
  METERS_PER_DEGREE_LATITUDE,
} from './datum.js';

const SHANGHAI = createLocalDatum(31.2304, 121.4737, 4);

test('基准点本身映射到原点', () => {
  const geodetic = localNedToGeodetic({ x: 0, y: 0, z: 0 }, SHANGHAI);
  assert.equal(geodetic.latitudeDeg, 31.2304);
  assert.equal(geodetic.longitudeDeg, 121.4737);
  assert.equal(geodetic.altitudeM, 4);
});

test('向北 111320 m = 纬度 +1°；向下 10 m = 高度 −10 m', () => {
  const geodetic = localNedToGeodetic({ x: METERS_PER_DEGREE_LATITUDE, y: 0, z: 10 }, SHANGHAI);
  assert.ok(Math.abs(geodetic.latitudeDeg - 32.2304) < 1e-12);
  assert.equal(geodetic.altitudeM, -6);
});

test('经度比例按 cos(lat0) 放大', () => {
  const east = 1000;
  const geodetic = localNedToGeodetic({ x: 0, y: east, z: 0 }, SHANGHAI);
  const expected = 121.4737 + east / (METERS_PER_DEGREE_LATITUDE * Math.cos((31.2304 * Math.PI) / 180));
  assert.ok(Math.abs(geodetic.longitudeDeg - expected) < 1e-12);
});

test('NED → WGS84 → NED 往返（1 km 量级）', () => {
  const local = { x: 1200, y: -3400, z: -120 };
  const back = geodeticToLocalNed(localNedToGeodetic(local, SHANGHAI), SHANGHAI);
  assert.ok(Math.abs(back.x - local.x) < 1e-6);
  assert.ok(Math.abs(back.y - local.y) < 1e-6);
  assert.ok(Math.abs(back.z - local.z) < 1e-9);
});

test('基准校验：超纬度/经度/非有限数抛 RangeError', () => {
  assert.throws(() => createLocalDatum(MAX_ABSOLUTE_LATITUDE_DEG + 1, 0, 0), /纬度/);
  assert.throws(() => createLocalDatum(0, 181, 0), /经度/);
  assert.throws(() => createLocalDatum(Number.NaN, 0, 0), /有限数/);
  assert.throws(() => createLocalDatum(0, 0, Number.POSITIVE_INFINITY), /有限数/);
});

test('有效半径粗检：50 km 内/外', () => {
  assert.equal(isWithinDatumRange({ x: 30_000, y: 40_000, z: -100 }), true);
  assert.equal(isWithinDatumRange({ x: 30_000, y: 40_001, z: 0 }), false);
});