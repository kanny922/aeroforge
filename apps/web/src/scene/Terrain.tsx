/**
 * 视觉地形：平地训练场 / simplex fBm 起伏（只向下挖谷，物理仍为平地）。
 * 地面贴一张程序化瓦片（8 m / 512 px，repeat 15 铺满 120 m）：草地底色 + 两层明度噪声
 * + 1 m 细网格，取代原 gridHelper；起伏与平地共用同一张贴图，material.color 设白避免二次染色。
 * 场地标记（停机坪圆环 / "AF" / 十字 + 4×4 m 方形航线虚线框）单独一张 512 px / 14 m 贴图，
 * 顶点贴地形起伏 +2 cm，不投影、不参与物理。
 * 标记平面不绕 Y 旋转：PlaneGeometry 经 rotateX(−π/2) 后 u 沿 NED +x、v 沿 NED −y，
 * 与 core/ground-markings.ts 的 nedToMarkingUv 约定一致（该映射由 node 测试锁定）。
 */

import { useEffect, useMemo } from 'react';
import * as THREE from 'three';
import { createTerrainField } from '../core/terrain.js';
import { MARKING_WINDOW_CENTER_NED, MARKING_WINDOW_SIZE } from '../core/ground-markings.js';
import { getGroundTexture, getMarkingTexture } from './textures.js';
import type { TerrainMode } from '../state/store.js';

const TERRAIN_SIZE = 120;
const TERRAIN_SEGMENTS = 96;
const TERRAIN_AMPLITUDE = 4;
const MARKING_SEGMENTS = 16;
/** 标记层离地高度（m），沿用原 gridHelper 的 0.025 量级 */
const MARKING_LIFT = 0.02;
const MARKING_PLANE_CENTER = new THREE.Vector3(
  MARKING_WINDOW_CENTER_NED[0],
  0,
  MARKING_WINDOW_CENTER_NED[1],
);

let cachedField: ReturnType<typeof createTerrainField> | null = null;

/** 地形在 three 中的离地高度（m）；heightAt ∈ [−4, 0] 故取负号 */
function groundLift(mode: TerrainMode, x: number, z: number): number {
  if (mode === 'flat') return 0;
  cachedField ??= createTerrainField(20261125, TERRAIN_AMPLITUDE);
  return -cachedField.heightAt(x, z);
}

/** 就地抬升水平面的顶点（局部坐标 = 世界坐标 − 平移量） */
function displacePlane(
  geometry: THREE.PlaneGeometry,
  lift: (localX: number, localZ: number) => number,
): THREE.PlaneGeometry {
  geometry.rotateX(-Math.PI / 2);
  const positions = geometry.attributes.position as THREE.BufferAttribute;
  for (let i = 0; i < positions.count; i++) {
    positions.setY(i, lift(positions.getX(i), positions.getZ(i)));
  }
  positions.needsUpdate = true;
  return geometry;
}

function createTerrainGeometry(mode: TerrainMode): THREE.PlaneGeometry {
  const segments = mode === 'flat' ? 1 : TERRAIN_SEGMENTS;
  const geometry = new THREE.PlaneGeometry(TERRAIN_SIZE, TERRAIN_SIZE, segments, segments);
  displacePlane(geometry, (x, z) => groundLift(mode, x, z));
  geometry.computeVertexNormals();
  return geometry;
}

function createMarkingGeometry(mode: TerrainMode): THREE.PlaneGeometry {
  const geometry = new THREE.PlaneGeometry(
    MARKING_WINDOW_SIZE,
    MARKING_WINDOW_SIZE,
    MARKING_SEGMENTS,
    MARKING_SEGMENTS,
  );
  displacePlane(geometry, (x, z) => groundLift(mode, x + MARKING_PLANE_CENTER.x, z + MARKING_PLANE_CENTER.z) + MARKING_LIFT);
  geometry.translate(MARKING_PLANE_CENTER.x, MARKING_PLANE_CENTER.y, MARKING_PLANE_CENTER.z);
  geometry.computeVertexNormals();
  return geometry;
}

export function Terrain({ mode }: { readonly mode: TerrainMode }) {
  const terrainGeometry = useMemo(() => createTerrainGeometry(mode), [mode]);
  const markingGeometry = useMemo(() => createMarkingGeometry(mode), [mode]);
  useEffect(() => () => terrainGeometry.dispose(), [terrainGeometry]);
  useEffect(() => () => markingGeometry.dispose(), [markingGeometry]);

  return (
    <group>
      <mesh geometry={terrainGeometry} receiveShadow>
        <meshStandardMaterial map={getGroundTexture()} roughness={1} metalness={0} />
      </mesh>
      <mesh geometry={markingGeometry}>
        <meshStandardMaterial
          map={getMarkingTexture()}
          transparent
          depthWrite={false}
          roughness={0.9}
          metalness={0}
        />
      </mesh>
    </group>
  );
}
