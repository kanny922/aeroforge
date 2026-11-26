/**
 * 场地贴图与标记的纯映射层（无 DOM / three 依赖，可在 node 下测）。
 * 含义：把 NED 场地坐标换算到「标记贴图」的画布像素，并给出停机坪、十字、
 * 方形航线虚线框的位置尺寸；地面瓦片只提供 1 m 网格的像素间距。
 * 映射约定（与 Terrain 的 PlaneGeometry.rotateX(−90°) 严格一致）：
 *   three u = (nedX − 窗口西界) / 窗口宽，three v = 1 − (nedY − 窗口北界) / 窗口宽，
 *   画布 y 向下且 CanvasTexture.flipY = true ⇒ canvasX = u·PX、canvasY = (1 − v)·PX，
 *   化简后 canvasY = (nedY − 窗口北界) / 窗口宽 · PX（即两轴同向，无镜像）。
 */

/** 场地物理尺寸（m），与 Terrain 的 TERRAIN_SIZE 一致 */
export const FIELD_SIZE = 120;
/** 地面瓦片覆盖的实地边长（m）：512 px ⇒ 64 px/m，网格线正好落在整米 */
export const GROUND_TILE_METERS = 8;
export const TEXTURE_PX = 512;
/** 120 / 8 = 15，整数倍保证网格跨瓦片连续 */
export const GROUND_REPEAT = FIELD_SIZE / GROUND_TILE_METERS;
export const GROUND_PIXELS_PER_METER = TEXTURE_PX / GROUND_TILE_METERS;

/** 标记窗口：既要罩住原点停机坪（半径 1.5 m），也要罩住 4×4 m 方形航线 */
export const MARKING_WINDOW_SIZE = 14;
export const MARKING_WINDOW_CENTER_NED: readonly [number, number] = [1.5, 1.5];
export const MARKING_PIXELS_PER_METER = TEXTURE_PX / MARKING_WINDOW_SIZE;

/** 方形航线（与 physics-worker 的 waypointsFor('square') 同源：0..4 × 0..4，z −2） */
export const SQUARE_COURSE_MIN = 0;
export const SQUARE_COURSE_MAX = 4;
export const SQUARE_COURSE_ALTITUDE = -2;

/** 停机坪：直径 3 m 圆环 + 中心 "AF" + 十字标记 */
export const PAD_RADIUS_METERS = 1.5;
export const PAD_RING_WIDTH_METERS = 0.09;
export const PAD_CROSS_HALF_METERS = 1.05;
export const PAD_CROSS_WIDTH_METERS = 0.05;
export const PAD_TEXT_HEIGHT_METERS = 0.62;

export interface CanvasPoint {
  readonly x: number;
  readonly y: number;
}

export interface CanvasRect {
  readonly x: number;
  readonly y: number;
  readonly w: number;
  readonly h: number;
}

function windowMinNed(): readonly [number, number] {
  return [MARKING_WINDOW_CENTER_NED[0] - MARKING_WINDOW_SIZE / 2, MARKING_WINDOW_CENTER_NED[1] - MARKING_WINDOW_SIZE / 2];
}

/** NED (x, y) → 标记画布像素 */
export function nedToMarkingCanvas(nedX: number, nedY: number): CanvasPoint {
  const [minX, minY] = windowMinNed();
  return {
    x: ((nedX - minX) / MARKING_WINDOW_SIZE) * TEXTURE_PX,
    y: ((nedY - minY) / MARKING_WINDOW_SIZE) * TEXTURE_PX,
  };
}

/** NED (x, y) → 标记平面 uv（供校验：与 nedToMarkingCanvas 必须互逆） */
export function nedToMarkingUv(nedX: number, nedY: number): CanvasPoint {
  const [minX, minY] = windowMinNed();
  return { x: (nedX - minX) / MARKING_WINDOW_SIZE, y: 1 - (nedY - minY) / MARKING_WINDOW_SIZE };
}

/** 标记平面的 three 位置（平面未绕 Y 旋转：threeX = nedX、threeZ = nedY） */
export const MARKING_PLANE_POSITION_NED: readonly [number, number] = MARKING_WINDOW_CENTER_NED;

/** 米 → 标记画布像素（线宽、虚线段长等） */
export function metersToMarkingPx(meters: number): number {
  return meters * MARKING_PIXELS_PER_METER;
}

/** 停机坪圆心（画布像素） */
export function padCenterPx(): CanvasPoint {
  return nedToMarkingCanvas(0, 0);
}

/** 方形航线虚线框（画布像素矩形） */
export function squareCourseRectPx(): CanvasRect {
  const min = nedToMarkingCanvas(SQUARE_COURSE_MIN, SQUARE_COURSE_MIN);
  const max = nedToMarkingCanvas(SQUARE_COURSE_MAX, SQUARE_COURSE_MAX);
  return { x: min.x, y: min.y, w: max.x - min.x, h: max.y - min.y };
}

/** 瓦片内 1 m 网格线的像素位置（0 与 512 同一条线，跨瓦片连续） */
export function groundGridLinesPx(): readonly number[] {
  const lines: number[] = [];
  for (let meter = 0; meter < GROUND_TILE_METERS; meter++) lines.push(meter * GROUND_PIXELS_PER_METER);
  return lines;
}

/** 标记特征是否全部落在画布内（越界即标记会被裁掉） */
export function markingFeaturesInsideCanvas(marginPx = 2): boolean {
  const pad = padCenterPx();
  const radius = metersToMarkingPx(PAD_RADIUS_METERS) + metersToMarkingPx(PAD_RING_WIDTH_METERS);
  const rect = squareCourseRectPx();
  return (
    pad.x - radius >= -marginPx &&
    pad.y - radius >= -marginPx &&
    pad.x + radius <= TEXTURE_PX + marginPx &&
    pad.y + radius <= TEXTURE_PX + marginPx &&
    rect.x >= 0 &&
    rect.y >= 0 &&
    rect.x + rect.w <= TEXTURE_PX &&
    rect.y + rect.h <= TEXTURE_PX
  );
}
