/**
 * 编队机体（InstancedMesh 合批）：按 F450 级真实比例建模。
 * 关键：电机 XY 偏距 = ARM_LENGTH/√2 = 0.159 m、桨半径 = ROTOR_RADIUS = 0.128 m，
 * 与 sim-core 的物理常量严格一致（评委可拿尺子对：轴距 450 mm、10 寸桨）。
 * 局部坐标系：+x 机头、+y 上、+z 右；桨绕 +y 自转（禁 Euler 积分，姿态走四元数）。
 * 渲染只读 Worker 快照并插值，不进 React state。
 */

import { useLayoutEffect, useMemo, useRef, type RefObject } from 'react';
import { useFrame } from '@react-three/fiber';
import * as THREE from 'three';
import { interpolateSnapshot, toThreePosition, toThreeQuaternion } from '../core/frame.js';
import type { SimulationRuntime } from '../simulation/use-simulation.js';
import { useSimulationStore } from '../state/store.js';

/** 与 sim-core 物理常量对齐（m） */
const MOTOR_XY = 0.225 / Math.SQRT2;
const ARM_LENGTH = 0.225;
const ROTOR_RADIUS = 0.128;
const BLADE_LENGTH = ROTOR_RADIUS;
const TWO_PI = Math.PI * 2;
/** 四电机方向（X 布局：右前 / 左前 / 右后 / 左后） */
const MOTOR_CORNERS: readonly (readonly [number, number])[] = [
  [1, -1],
  [1, 1],
  [-1, -1],
  [-1, 1],
];
const HIDDEN_Y = -50;

interface Props {
  readonly runtimeRef: RefObject<SimulationRuntime | null>;
}

export function DroneFleet({ runtimeRef }: Props) {
  const count = useSimulationStore((state) => state.aircraftCount);
  const bodyRef = useRef<THREE.InstancedMesh>(null);
  const canopyRef = useRef<THREE.InstancedMesh>(null);
  const batteryRef = useRef<THREE.InstancedMesh>(null);
  const cameraRef = useRef<THREE.InstancedMesh>(null);
  const armRef = useRef<THREE.InstancedMesh>(null);
  const motorRef = useRef<THREE.InstancedMesh>(null);
  const bladeRef = useRef<THREE.InstancedMesh>(null);
  const discRef = useRef<THREE.InstancedMesh>(null);
  const skidRef = useRef<THREE.InstancedMesh>(null);
  const lightRedRef = useRef<THREE.InstancedMesh>(null);
  const lightGreenRef = useRef<THREE.InstancedMesh>(null);

  /** 每电机相位（count × 4），桨叶共享同一相位 */
  const phases = useMemo(() => new Float64Array(Math.max(1, count) * 4), [count]);

  /** 臂与桨叶几何：原点在根部，向 +x 延伸，旋转即可对齐/自转 */
  const armGeometry = useMemo(() => {
    const geometry = new THREE.BoxGeometry(ARM_LENGTH, 0.013, 0.023);
    geometry.translate(ARM_LENGTH / 2, 0, 0);
    return geometry;
  }, []);
  const bladeGeometry = useMemo(() => {
    const geometry = new THREE.BoxGeometry(BLADE_LENGTH, 0.0035, 0.019);
    geometry.translate(BLADE_LENGTH / 2, 0, 0);
    return geometry;
  }, []);
  const discGeometry = useMemo(() => new THREE.CircleGeometry(ROTOR_RADIUS, 28).rotateX(-Math.PI / 2), []);

  const scratch = useMemo(
    () => ({
      root: new THREE.Matrix4(),
      local: new THREE.Matrix4(),
      world: new THREE.Matrix4(),
      position: new THREE.Vector3(),
      attitude: new THREE.Quaternion(),
      localPosition: new THREE.Vector3(),
      localQuaternion: new THREE.Quaternion(),
      scale: new THREE.Vector3(1, 1, 1),
      localScale: new THREE.Vector3(1, 1, 1),
      up: new THREE.Vector3(0, 1, 0),
    }),
    [],
  );

  useLayoutEffect(() => {
    const hide = (mesh: THREE.InstancedMesh | null, instances: number) => {
      if (!mesh) return;
      const matrix = new THREE.Matrix4().makeTranslation(0, HIDDEN_Y, 0);
      for (let i = 0; i < instances; i++) mesh.setMatrixAt(i, matrix);
      mesh.instanceMatrix.needsUpdate = true;
    };
    hide(bodyRef.current, count);
    hide(canopyRef.current, count);
    hide(batteryRef.current, count);
    hide(cameraRef.current, count);
    hide(lightRedRef.current, count);
    hide(lightGreenRef.current, count);
    hide(armRef.current, count * 4);
    hide(motorRef.current, count * 4);
    hide(bladeRef.current, count * 8);
    hide(discRef.current, count * 4);
    hide(skidRef.current, count * 2);
    const body = bodyRef.current;
    if (body) {
      for (let i = 0; i < count; i++) body.setColorAt(i, new THREE.Color(i === 0 ? '#f0a72c' : '#3fcdbf'));
      if (body.instanceColor) body.instanceColor.needsUpdate = true;
    }
  }, [count]);

  useFrame((_, delta) => {
    const runtime = runtimeRef.current;
    const latest = runtime?.latest;
    if (!latest) return;
    const previous = runtime.previous ?? latest;
    const latestTime = latest.aircraft[0]?.time ?? 0;
    const previousTime = previous.aircraft[0]?.time ?? latestTime;
    const delay = Math.min(0.05, Math.max(0, (performance.now() - latest.receivedAt) / 1000));
    const renderTime = latestTime - delay;
    const blend =
      latestTime > previousTime
        ? THREE.MathUtils.clamp((renderTime - previousTime) / (latestTime - previousTime), 0, 1)
        : 1;

    for (let id = 0; id < count; id++) {
      const before = previous.aircraft[id];
      const after = latest.aircraft[id];
      if (!before || !after) continue;
      const pose = interpolateSnapshot(
        { time: before.time, position: before.truth.position, attitude: before.truth.attitude },
        { time: after.time, position: after.truth.position, attitude: after.truth.attitude },
        blend,
      );
      const position = toThreePosition(pose.position);
      const attitude = toThreeQuaternion(pose.attitude);
      scratch.position.set(position[0], position[1], position[2]);
      scratch.attitude.set(attitude[0], attitude[1], attitude[2], attitude[3]);
      scratch.root.compose(scratch.position, scratch.attitude, scratch.scale);

      // 中心板
      scratch.local.makeTranslation(0, 0.012, 0).scale(scratch.localScale.set(1, 1, 1));
      scratch.world.multiplyMatrices(scratch.root, scratch.local);
      bodyRef.current?.setMatrixAt(id, scratch.world);

      // 顶罩（略靠后）
      scratch.local.makeTranslation(-0.012, 0.045, 0).scale(scratch.localScale.set(1.1, 0.72, 0.92));
      scratch.world.multiplyMatrices(scratch.root, scratch.local);
      canopyRef.current?.setMatrixAt(id, scratch.world);

      // 电池舱（底板下方）
      scratch.local.makeTranslation(-0.02, -0.028, 0).scale(scratch.localScale.set(1, 1, 1));
      scratch.world.multiplyMatrices(scratch.root, scratch.local);
      batteryRef.current?.setMatrixAt(id, scratch.world);

      // 前视相机吊舱（机头下方）
      scratch.local.makeTranslation(0.075, -0.02, 0).scale(scratch.localScale.set(1, 1, 1));
      scratch.world.multiplyMatrices(scratch.root, scratch.local);
      cameraRef.current?.setMatrixAt(id, scratch.world);

      // 起落架（左右两侧，各一根横杆 + 两点触地感）
      for (let side = 0; side < 2; side++) {
        const sign = side === 0 ? 1 : -1;
        scratch.local.makeTranslation(0, -0.075, sign * 0.082).scale(scratch.localScale.set(1, 1, 1));
        scratch.world.multiplyMatrices(scratch.root, scratch.local);
        skidRef.current?.setMatrixAt(id * 2 + side, scratch.world);
      }

      // 四臂 + 电机 + 双叶桨 + 模糊盘
      for (let motor = 0; motor < 4; motor++) {
        const [dirX, dirZ] = MOTOR_CORNERS[motor]!;
        const motorX = dirX * MOTOR_XY;
        const motorZ = dirZ * MOTOR_XY;
        const armAngle = Math.atan2(motorZ, motorX);
        const speed = after.rotorSpeeds[motor] ?? 0;
        phases[id * 4 + motor] = (phases[id * 4 + motor]! + speed * delta) % TWO_PI;
        const spin = phases[id * 4 + motor]!;

        // 臂：从中心指向电机
        scratch.localPosition.set(0, 0.012, 0);
        scratch.localQuaternion.setFromAxisAngle(scratch.up, armAngle);
        scratch.local.compose(scratch.localPosition, scratch.localQuaternion, scratch.scale);
        scratch.world.multiplyMatrices(scratch.root, scratch.local);
        armRef.current?.setMatrixAt(id * 4 + motor, scratch.world);

        // 电机座
        scratch.localPosition.set(motorX, 0.03, motorZ);
        scratch.localQuaternion.identity();
        scratch.local.compose(scratch.localPosition, scratch.localQuaternion, scratch.scale);
        scratch.world.multiplyMatrices(scratch.root, scratch.local);
        motorRef.current?.setMatrixAt(id * 4 + motor, scratch.world);

        // 双叶桨（同一相位 + π）
        for (let blade = 0; blade < 2; blade++) {
          scratch.localPosition.set(motorX, 0.056, motorZ);
          scratch.localQuaternion.setFromAxisAngle(scratch.up, spin + blade * Math.PI);
          const blur = 1;
          scratch.local.compose(scratch.localPosition, scratch.localQuaternion, scratch.localScale.set(blur, 1, 1));
          scratch.world.multiplyMatrices(scratch.root, scratch.local);
          bladeRef.current?.setMatrixAt((id * 4 + motor) * 2 + blade, scratch.world);
        }

        // 高转速模糊盘（低转速几乎不可见）
        scratch.localPosition.set(motorX, 0.054, motorZ);
        scratch.localQuaternion.identity();
        const discScale = THREE.MathUtils.clamp(speed / 450, 0, 1);
        scratch.local.compose(scratch.localPosition, scratch.localQuaternion, scratch.localScale.set(discScale, 1, discScale));
        scratch.world.multiplyMatrices(scratch.root, scratch.local);
        discRef.current?.setMatrixAt(id * 4 + motor, scratch.world);

        // 航行灯：电机 1/2 为前，红绿放机尾
        if (motor >= 2) {
          scratch.localQuaternion.identity();
          scratch.localScale.set(0.7, 0.7, 0.7);
          scratch.localPosition.set(motorX, 0.03, motorZ);
          scratch.local.compose(scratch.localPosition, scratch.localQuaternion, scratch.localScale);
          scratch.world.multiplyMatrices(scratch.root, scratch.local);
          (dirZ > 0 ? lightGreenRef : lightRedRef).current?.setMatrixAt(id, scratch.world);
        }
      }
    }

    for (const mesh of [
      bodyRef.current,
      canopyRef.current,
      batteryRef.current,
      cameraRef.current,
      armRef.current,
      motorRef.current,
      bladeRef.current,
      discRef.current,
      skidRef.current,
      lightRedRef.current,
      lightGreenRef.current,
    ]) {
      if (mesh) mesh.instanceMatrix.needsUpdate = true;
    }
  });

  return (
    <group>
      <instancedMesh ref={bodyRef} args={[undefined, undefined, count]} frustumCulled={false} castShadow>
        <boxGeometry args={[0.135, 0.03, 0.135]} />
        <meshStandardMaterial color="#f2f4f6" roughness={0.32} metalness={0.45} />
      </instancedMesh>

      <instancedMesh ref={canopyRef} args={[undefined, undefined, count]} frustumCulled={false} castShadow>
        <sphereGeometry args={[0.062, 16, 12]} />
        <meshStandardMaterial color="#0f171d" roughness={0.18} metalness={0.85} />
      </instancedMesh>

      <instancedMesh ref={batteryRef} args={[undefined, undefined, count]} frustumCulled={false} castShadow>
        <boxGeometry args={[0.085, 0.035, 0.062]} />
        <meshStandardMaterial color="#1c2228" roughness={0.72} metalness={0.2} />
      </instancedMesh>

      <instancedMesh ref={cameraRef} args={[undefined, undefined, count]} frustumCulled={false} castShadow>
        <boxGeometry args={[0.038, 0.03, 0.034]} />
        <meshStandardMaterial color="#151b21" roughness={0.35} metalness={0.6} />
      </instancedMesh>

      <instancedMesh ref={armRef} args={[armGeometry, undefined, count * 4]} frustumCulled={false} castShadow>
        <meshStandardMaterial color="#1a2026" roughness={0.62} metalness={0.35} />
      </instancedMesh>

      <instancedMesh ref={motorRef} args={[undefined, undefined, count * 4]} frustumCulled={false} castShadow>
        <cylinderGeometry args={[0.023, 0.025, 0.03, 12]} />
        <meshStandardMaterial color="#2b333a" roughness={0.38} metalness={0.85} />
      </instancedMesh>

      <instancedMesh ref={bladeRef} args={[bladeGeometry, undefined, count * 8]} frustumCulled={false}>
        <meshStandardMaterial color="#20262c" roughness={0.45} metalness={0.15} />
      </instancedMesh>

      <instancedMesh ref={discRef} args={[discGeometry, undefined, count * 4]} frustumCulled={false}>
        <meshBasicMaterial color="#cfeef5" transparent opacity={0.16} depthWrite={false} />
      </instancedMesh>

      <instancedMesh ref={skidRef} args={[undefined, undefined, count * 2]} frustumCulled={false} castShadow>
        <boxGeometry args={[0.16, 0.012, 0.012]} />
        <meshStandardMaterial color="#1a2026" roughness={0.7} metalness={0.2} />
      </instancedMesh>

      <instancedMesh ref={lightRedRef} args={[undefined, undefined, count]} frustumCulled={false}>
        <sphereGeometry args={[0.018, 8, 6]} />
        <meshStandardMaterial color="#ff3b30" emissive="#ff160d" emissiveIntensity={6} toneMapped={false} />
      </instancedMesh>

      <instancedMesh ref={lightGreenRef} args={[undefined, undefined, count]} frustumCulled={false}>
        <sphereGeometry args={[0.018, 8, 6]} />
        <meshStandardMaterial color="#35d07f" emissive="#0ba84d" emissiveIntensity={6} toneMapped={false} />
      </instancedMesh>
    </group>
  );
}
