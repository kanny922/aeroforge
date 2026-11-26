import assert from 'node:assert/strict';
import { describe, it } from 'node:test';
import {
  FIELD_SIZE,
  GROUND_PIXELS_PER_METER,
  GROUND_REPEAT,
  GROUND_TILE_METERS,
  MARKING_PIXELS_PER_METER,
  MARKING_WINDOW_CENTER_NED,
  MARKING_WINDOW_SIZE,
  PAD_RADIUS_METERS,
  TEXTURE_PX,
  groundGridLinesPx,
  markingFeaturesInsideCanvas,
  metersToMarkingPx,
  nedToMarkingCanvas,
  nedToMarkingUv,
  padCenterPx,
  squareCourseRectPx,
} from './ground-markings.js';

describe('地面与标记贴图映射', () => {
  it('瓦片整数倍：120 m 场地 = 15 × 8 m 瓦片，1 m 网格正好落在整米', () => {
    assert.equal(GROUND_REPEAT, 15);
    assert.equal(GROUND_REPEAT * GROUND_TILE_METERS, FIELD_SIZE);
    assert.equal(GROUND_PIXELS_PER_METER, 64);
    assert.equal(Number.isInteger(FIELD_SIZE / 2), true, '场地边界在整数米，瓦片起点为 −60');
    const lines = groundGridLinesPx();
    assert.equal(lines.length, GROUND_TILE_METERS);
    assert.deepEqual(
      lines.map((line) => line % GROUND_PIXELS_PER_METER),
      lines.map(() => 0),
    );
  });

  it('窗口中心 NED(1.5, 1.5) 落在画布正中，且两轴同向不镜像', () => {
    const center = nedToMarkingCanvas(MARKING_WINDOW_CENTER_NED[0], MARKING_WINDOW_CENTER_NED[1]);
    assert.deepEqual(center, { x: TEXTURE_PX / 2, y: TEXTURE_PX / 2 });
    assert.equal(metersToMarkingPx(1), MARKING_PIXELS_PER_METER);
    const east = nedToMarkingCanvas(3, 1.5);
    const south = nedToMarkingCanvas(1.5, 3);
    assert.ok(east.x > center.x, '+x（北）沿画布 x 增大');
    assert.ok(south.y > center.y, '+y（东）沿画布 y 增大（flipY 后仍同向）');
  });

  it('画布与 uv 两种写法互逆（平面未绕 Y 旋转，threeX=nedX、threeZ=nedY）', () => {
    for (const [nedX, nedY] of [
      [0, 0],
      [4, 4],
      [-2, 6],
    ] as const) {
      const canvas = nedToMarkingCanvas(nedX, nedY);
      const uv = nedToMarkingUv(nedX, nedY);
      assert.ok(Math.abs(canvas.x - uv.x * TEXTURE_PX) < 1e-9, `${nedX},${nedY} 的 x 不一致`);
      assert.ok(Math.abs(canvas.y - (1 - uv.y) * TEXTURE_PX) < 1e-9, `${nedX},${nedY} 的 y 不一致`);
    }
  });

  it('原点停机坪与 4×4 m 方形航线框都在窗口内且尺寸正确', () => {
    const pad = padCenterPx();
    const windowWest = MARKING_WINDOW_CENTER_NED[0] - MARKING_WINDOW_SIZE / 2;
    assert.ok(Math.abs(pad.x - (0 - windowWest) * MARKING_PIXELS_PER_METER) < 1e-9);
    assert.ok(padCenterPx().y > 0);
    const rect = squareCourseRectPx();
    assert.equal(Math.round(rect.w), Math.round(4 * MARKING_PIXELS_PER_METER));
    assert.equal(Math.round(rect.h), Math.round(4 * MARKING_PIXELS_PER_METER));
    assert.equal(metersToMarkingPx(PAD_RADIUS_METERS), PAD_RADIUS_METERS * MARKING_PIXELS_PER_METER);
    assert.equal(markingFeaturesInsideCanvas(), true);
  });
});
