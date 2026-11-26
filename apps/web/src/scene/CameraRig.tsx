/** 三种相机：跟随领机 / 自由 OrbitControls / 机头第一视角。 */

import { useEffect, useMemo, useRef, type RefObject } from 'react';
import { useFrame, useThree } from '@react-three/fiber';
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { toThreePosition, toThreeQuaternion } from '../core/frame.js';
import type { SimulationRuntime } from '../simulation/use-simulation.js';
import { useSimulationStore } from '../state/store.js';

export function CameraRig({ runtimeRef }: { readonly runtimeRef: RefObject<SimulationRuntime | null> }) {
  const mode = useSimulationStore((state) => state.cameraMode);
  const { camera, gl } = useThree();
  const controlsRef = useRef<OrbitControls | null>(null);
  const targetRef = useRef(new THREE.Vector3(0, 1, 0));
  const scratch = useMemo(
    () => ({
      position: new THREE.Vector3(),
      desired: new THREE.Vector3(),
      target: new THREE.Vector3(),
      forward: new THREE.Vector3(),
      up: new THREE.Vector3(),
      quaternion: new THREE.Quaternion(),
    }),
    [],
  );

  useEffect(() => {
    const controls = new OrbitControls(camera, gl.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.minDistance = 1.5;
    controls.maxDistance = 80;
    controls.maxPolarAngle = Math.PI * 0.495;
    controls.enabled = mode === 'free';
    controlsRef.current = controls;
    return () => {
      controls.dispose();
      controlsRef.current = null;
    };
  }, [camera, gl]);

  useEffect(() => {
    const controls = controlsRef.current;
    if (!controls) return;
    controls.enabled = mode === 'free';
    if (mode === 'free') {
      camera.getWorldDirection(scratch.forward);
      controls.target.copy(camera.position).addScaledVector(scratch.forward, 6);
      controls.update();
    } else {
      camera.up.set(0, 1, 0);
    }
  }, [mode, camera, scratch]);

  useFrame((_, delta) => {
    const controls = controlsRef.current;
    if (mode === 'free' && controls) {
      controls.update();
      return;
    }
    const leader = runtimeRef.current?.latest?.aircraft[0];
    if (!leader) return;
    const position = toThreePosition(leader.truth.position);
    const attitude = toThreeQuaternion(leader.truth.attitude);
    scratch.position.set(position[0], position[1], position[2]);
    scratch.quaternion.set(attitude[0], attitude[1], attitude[2], attitude[3]);
    scratch.forward.set(1, 0, 0).applyQuaternion(scratch.quaternion);
    scratch.up.set(0, 1, 0).applyQuaternion(scratch.quaternion);
    if (mode === 'nose') {
      camera.position.copy(scratch.position).addScaledVector(scratch.forward, 0.28).addScaledVector(scratch.up, 0.1);
      camera.up.copy(scratch.up);
      scratch.target.copy(scratch.position).addScaledVector(scratch.forward, 8);
      camera.lookAt(scratch.target);
      return;
    }
    camera.up.set(0, 1, 0);
    scratch.target.copy(scratch.position).add(new THREE.Vector3(0, 0.06, 0));
    scratch.desired.copy(scratch.target).add(new THREE.Vector3(-1.5, 1.05, 1.9));
    const blend = 1 - Math.exp(-delta * 3.5);
    camera.position.lerp(scratch.desired, blend);
    targetRef.current.lerp(scratch.target, blend);
    camera.lookAt(targetRef.current);
  });

  return null;
}
