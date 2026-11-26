/** R3F 主场景（React.lazy 后置加载 three chunk，缩短首屏 LCP）。 */

import { memo, useMemo, type RefObject } from 'react';
import { Canvas } from '@react-three/fiber';
import * as THREE from 'three';
import { toThreePosition } from '../core/frame.js';
import type { SimulationRuntime } from '../simulation/use-simulation.js';
import { useSimulationStore } from '../state/store.js';
import { Atmosphere } from './Atmosphere.js';
import { CameraRig } from './CameraRig.js';
import { DroneFleet } from './DroneFleet.js';
import { Obstacles } from './Obstacles.js';
import { Terrain } from './Terrain.js';

function PlannedPath() {
  const course = useSimulationStore((state) => state.course);
  const points = useMemo(() => {
    const waypoints = course === 'square'
      ? [[0, 0, -2], [4, 0, -2], [4, 4, -2], [0, 4, -2], [0, 0, -2]]
      : [[0, 0, -2], [18, 0, -2]];
    return waypoints.map((point) => {
      const mapped = toThreePosition({ x: point[0]!, y: point[1]!, z: point[2]! });
      return new THREE.Vector3(mapped[0], mapped[1], mapped[2]);
    });
  }, [course]);
  return (
    <line>
      <bufferGeometry>
        <float32BufferAttribute attach="attributes-position" args={[new Float32Array(points.flatMap((point) => point.toArray())), 3]} />
      </bufferGeometry>
      <lineBasicMaterial color="#58e0c9" transparent opacity={0.5} depthWrite={false} />
    </line>
  );
}

interface Props {
  readonly runtimeRef: RefObject<SimulationRuntime | null>;
}

export const SceneCanvas = memo(function SceneCanvas({ runtimeRef }: Props) {
  const aircraftCount = useSimulationStore((state) => state.aircraftCount);
  const terrainMode = useSimulationStore((state) => state.terrainMode);
  const timeOfDay = useSimulationStore((state) => state.timeOfDay);

  return (
    <Canvas
      shadows
      dpr={[1, 1.5]}
      camera={{ position: [10, 7, 12], fov: 52, near: 0.05, far: 2000 }}
      gl={{ antialias: false, powerPreference: 'high-performance' }}
    >
      <color attach="background" args={[timeOfDay === 'night' ? '#07131f' : '#9ab8b4']} />
      <Atmosphere />
      <CameraRig runtimeRef={runtimeRef} />
      <Terrain mode={terrainMode} />
      <Obstacles />
      <DroneFleet key={aircraftCount} runtimeRef={runtimeRef} />
      <PlannedPath />
    </Canvas>
  );
});
