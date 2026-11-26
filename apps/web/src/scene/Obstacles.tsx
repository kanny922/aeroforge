/**
 * 障碍渲染：按构件批合批（12 个 InstancedMesh），几何来源仍是 core/obstacles.ts 的 AABB，
 * 细分构件由 core/obstacle-visuals.ts 派生并保证视觉包围盒不越出 AABB（有 node 测试锁定），
 * 因此相机 Worker 的深度图与画面一致。
 * 材质：金属件 roughness 0.4–0.6 / metalness 0.6–0.9，各类型给轻微色相差；
 * 只有主体件投影（castShadow），圆箍/条纹梁/警示灯/发光条不投影省性能。
 */

import { useLayoutEffect, useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import * as THREE from 'three';
import { toThreePosition } from '../core/frame.js';
import {
  groupVisualParts,
  type PartAxis,
  type PartBatch,
  type PartGroup,
  type PartShape,
  type VisualPart,
} from '../core/obstacle-visuals.js';
import { getHazardTexture } from './textures.js';

interface BatchStyle {
  readonly color: string;
  readonly metalness: number;
  readonly roughness: number;
  readonly emissive?: string;
  readonly emissiveIntensity?: number;
  readonly hazard?: boolean;
  readonly tints?: readonly string[];
  readonly shadow: boolean;
}

const STYLES: Record<PartBatch, BatchStyle> = {
  shelfPost: { color: '#9aa1a6', metalness: 0.85, roughness: 0.45, shadow: true },
  shelfBoard: { color: '#7f8a93', metalness: 0.7, roughness: 0.55, shadow: true },
  shelfCrate: {
    color: '#ffffff',
    metalness: 0.05,
    roughness: 0.55,
    tints: ['#b9884f', '#a3763f', '#c99f6b'],
    shadow: false,
  },
  towerRib: { color: '#5c666e', metalness: 0.8, roughness: 0.5, shadow: true },
  towerBand: { color: '#454e55', metalness: 0.75, roughness: 0.5, shadow: false },
  towerBeacon: {
    color: '#3a0f0c',
    metalness: 0.1,
    roughness: 0.35,
    emissive: '#ff3b30',
    emissiveIntensity: 1.2,
    shadow: false,
  },
  pipeBody: { color: '#98a3ac', metalness: 0.85, roughness: 0.4, shadow: true },
  pipeFlange: { color: '#6b7278', metalness: 0.8, roughness: 0.5, shadow: false },
  pipeHoop: { color: '#3f464b', metalness: 0.7, roughness: 0.55, shadow: false },
  gatePost: { color: '#8f9aa1', metalness: 0.8, roughness: 0.45, shadow: true },
  gateLintel: { color: '#ffffff', metalness: 0.35, roughness: 0.5, hazard: true, shadow: false },
  gateGlow: {
    color: '#0c2a28',
    metalness: 0.2,
    roughness: 0.4,
    emissive: '#7ff0e0',
    emissiveIntensity: 1.5,
    shadow: false,
  },
};

const unitGeometries = new Map<PartShape, THREE.BufferGeometry>();

function geometryFor(shape: PartShape): THREE.BufferGeometry {
  const cached = unitGeometries.get(shape);
  if (cached) return cached;
  const geometry =
    shape === 'box'
      ? new THREE.BoxGeometry(1, 1, 1)
      : shape === 'cylinder'
        ? new THREE.CylinderGeometry(0.5, 0.5, 1, 20, 1)
        : new THREE.SphereGeometry(0.5, 12, 8);
  unitGeometries.set(shape, geometry);
  return geometry;
}

const materials = new Map<PartBatch, THREE.MeshStandardMaterial>();

function materialFor(batch: PartBatch): THREE.MeshStandardMaterial {
  const cached = materials.get(batch);
  if (cached) return cached;
  const style = STYLES[batch];
  const material = new THREE.MeshStandardMaterial({
    color: new THREE.Color(style.color),
    metalness: style.metalness,
    roughness: style.roughness,
    emissive: new THREE.Color(style.emissive ?? '#000000'),
    emissiveIntensity: style.emissiveIntensity ?? 1,
  });
  if (style.hazard) material.map = getHazardTexture();
  materials.set(batch, material);
  return material;
}

/** 圆柱局部 +Y（轴向）→ three 轴：NED x→three X、y→three Z、z→three −Y */
function quaternionForAxis(axis: PartAxis): THREE.Quaternion {
  if (axis === 'x') return new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), -Math.PI / 2);
  if (axis === 'y') return new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2);
  return new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI);
}

/** NED 全长 → 局部缩放（three 轴序 x=北、y=上=−NED z、z=东=−NED y 的映射见 core/frame.ts） */
function scaleOf(part: VisualPart): THREE.Vector3 {
  const { x, y, z } = part.size;
  if (part.shape !== 'cylinder') return new THREE.Vector3(x, z, y);
  const axis = part.axis ?? 'z';
  if (axis === 'x') return new THREE.Vector3(z, x, y);
  if (axis === 'y') return new THREE.Vector3(x, y, z);
  return new THREE.Vector3(x, z, y);
}

function matrixOf(part: VisualPart): THREE.Matrix4 {
  const [px, py, pz] = toThreePosition(part.center);
  const rotation = part.shape === 'cylinder' ? quaternionForAxis(part.axis ?? 'z') : new THREE.Quaternion();
  return new THREE.Matrix4().compose(new THREE.Vector3(px, py, pz), rotation, scaleOf(part));
}

function writeInstances(mesh: THREE.InstancedMesh, group: PartGroup): void {
  const tints = STYLES[group.batch].tints;
  group.parts.forEach((part, index) => {
    mesh.setMatrixAt(index, matrixOf(part));
    if (tints) mesh.setColorAt(index, new THREE.Color(tints[(part.tint ?? 0) % tints.length]!));
  });
  mesh.instanceMatrix.needsUpdate = true;
  if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true;
  mesh.computeBoundingSphere();
}

function BatchMesh({ group }: { readonly group: PartGroup }) {
  const meshRef = useRef<THREE.InstancedMesh>(null);
  const geometry = useMemo(() => geometryFor(group.shape), [group.shape]);
  const material = useMemo(() => materialFor(group.batch), [group.batch]);

  useLayoutEffect(() => {
    const mesh = meshRef.current;
    if (mesh) writeInstances(mesh, group);
  }, [group]);

  const shadow = STYLES[group.batch].shadow;
  return (
    <instancedMesh
      ref={meshRef}
      args={[geometry, material, group.parts.length]}
      castShadow={shadow}
      receiveShadow={shadow}
    />
  );
}

export function Obstacles() {
  const groups = useMemo(() => groupVisualParts(), []);

  // 塔顶警示灯慢闪（约 5.7 s 一亮一暗），只改共享材质，不重编译着色器
  useFrame((state) => {
    const beacon = materialFor('towerBeacon');
    beacon.emissiveIntensity = 0.5 + 0.9 * (0.5 + 0.5 * Math.sin(state.clock.elapsedTime * 1.1));
  });

  return (
    <group>
      {groups.map((group) => (
        <BatchMesh key={group.batch} group={group} />
      ))}
    </group>
  );
}
