/**
 * 局部基准（datum）换算：NED ↔ WGS84 平面近似。
 *
 * 物理含义：以参考点 (lat0, lon0, alt0) 为局部原点，把内核的 NED 米制位移
 *   映射为 MAVLink 需要的经纬高（GLOBAL_POSITION_INT）。
 * 关键公式（NED：北/东/地向下为正）：
 *   lat = lat0 + north / (111320)
 *   lon = lon0 + east / (111320 · cos(lat0))
 *   alt = alt0 − down
 * 有效范围：距参考点 ≤ 50 km 且 |lat0| ≤ 75°。平面近似忽略地球曲率与经线收敛，
 *   本平台（单次飞行 < 5 km、高度 < 500 m）误差远小于 GPS 噪声；超出范围或
 *   接近极点时经度换算放大，故在 createLocalDatum 处直接拒绝。
 * 边界：NED↔WGS84 换算只允许出现在适配器层（宪法第 5 条）；内核/控制器只认 NED 米。
 * 参考：WGS84 纬度 1° ≈ 111 320 m 的一阶近似（PX4/MAVLink 局部原点常用量级）。
 */

import type { Vec3 } from '@aeroforge/sim-core';

/** 纬度 1° 对应的米数（WGS84 平均值的一阶近似） */
export const METERS_PER_DEGREE_LATITUDE = 111_320;

/** 平面近似有效半径，m */
export const MAX_REFERENCE_DISTANCE_METERS = 50_000;

/** 允许的参考点纬度上限（避免 cos(lat0) 过小导致经度误差放大） */
export const MAX_ABSOLUTE_LATITUDE_DEG = 75;

/** 局部基准点 */
export interface LocalDatum {
  readonly latitudeDeg: number;
  readonly longitudeDeg: number;
  readonly altitudeM: number;
}

/** 地理坐标（WGS84） */
export interface GeodeticPosition {
  readonly latitudeDeg: number;
  readonly longitudeDeg: number;
  readonly altitudeM: number;
}

function assertFinite(name: string, value: number): void {
  if (!Number.isFinite(value)) throw new RangeError(`基准点 ${name} 必须是有限数：${value}`);
}

/** 校验并创建基准点；纬度/经度越界或非有限数抛 RangeError */
export function createLocalDatum(
  latitudeDeg: number,
  longitudeDeg: number,
  altitudeM: number,
): LocalDatum {
  assertFinite('latitudeDeg', latitudeDeg);
  assertFinite('longitudeDeg', longitudeDeg);
  assertFinite('altitudeM', altitudeM);
  if (Math.abs(latitudeDeg) > MAX_ABSOLUTE_LATITUDE_DEG) {
    throw new RangeError(
      `基准纬度 ${latitudeDeg}° 超出平面近似有效范围 ±${MAX_ABSOLUTE_LATITUDE_DEG}°`,
    );
  }
  if (longitudeDeg < -180 || longitudeDeg > 180) {
    throw new RangeError(`基准经度 ${longitudeDeg}° 超出 [-180, 180]`);
  }
  return { latitudeDeg, longitudeDeg, altitudeM };
}

/** 局部 NED（m）→ 经纬高；北正、东正、下正 */
export function localNedToGeodetic(local: Vec3, datum: LocalDatum): GeodeticPosition {
  const latitudeDeg = datum.latitudeDeg + local.x / METERS_PER_DEGREE_LATITUDE;
  const metersPerDegreeLongitude =
    METERS_PER_DEGREE_LATITUDE * Math.cos((datum.latitudeDeg * Math.PI) / 180);
  return {
    latitudeDeg,
    longitudeDeg: datum.longitudeDeg + local.y / metersPerDegreeLongitude,
    altitudeM: datum.altitudeM - local.z,
  };
}

/** 经纬高 → 局部 NED（m），与 localNedToGeodetic 互逆 */
export function geodeticToLocalNed(geodetic: GeodeticPosition, datum: LocalDatum): Vec3 {
  const metersPerDegreeLongitude =
    METERS_PER_DEGREE_LATITUDE * Math.cos((datum.latitudeDeg * Math.PI) / 180);
  return {
    x: (geodetic.latitudeDeg - datum.latitudeDeg) * METERS_PER_DEGREE_LATITUDE,
    y: (geodetic.longitudeDeg - datum.longitudeDeg) * metersPerDegreeLongitude,
    z: datum.altitudeM - geodetic.altitudeM,
  };
}

/**
 * 参考点 ±50 km 的粗检（仅用于显式诊断；换算本身不做距离检查，
 * 因为每一帧都做球面距离校验会掩盖真实飞行范围问题且增加开销）。
 */
export function isWithinDatumRange(local: Vec3): boolean {
  return Math.hypot(local.x, local.y) <= MAX_REFERENCE_DISTANCE_METERS;
}