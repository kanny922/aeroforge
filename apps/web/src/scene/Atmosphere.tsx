/**
 * 昼夜光照 + Sky shader + 雾 + three 自带 bloom 后期（无额外 UI/后期依赖）。
 * EffectComposer 接管渲染（useFrame priority=1）；导航灯 emissive 触发 bloom。
 * gl.info 手动 reset 以统计整帧真实 draw calls（含阴影与后期）。
 */

import { useEffect, useMemo, useRef } from 'react';
import { useFrame, useThree } from '@react-three/fiber';
import * as THREE from 'three';
import { Sky } from 'three/addons/objects/Sky.js';
import { EffectComposer } from 'three/addons/postprocessing/EffectComposer.js';
import { RenderPass } from 'three/addons/postprocessing/RenderPass.js';
import { UnrealBloomPass } from 'three/addons/postprocessing/UnrealBloomPass.js';
import { OutputPass } from 'three/addons/postprocessing/OutputPass.js';
import { useSimulationStore } from '../state/store.js';

const DAY_SUN = new THREE.Vector3(40, 30, -20);
const NIGHT_SUN = new THREE.Vector3(-30, 18, 24);

export function Atmosphere() {
  const timeOfDay = useSimulationStore((state) => state.timeOfDay);
  const { gl, scene, camera, size } = useThree();
  const sky = useMemo(() => new Sky(), []);
  const bloomRef = useRef<UnrealBloomPass | null>(null);
  const statsStartRef = useRef(0);

  const composer = useMemo(() => {
    const target = new THREE.WebGLRenderTarget(size.width, size.height, { type: THREE.HalfFloatType });
    const instance = new EffectComposer(gl, target);
    instance.addPass(new RenderPass(scene, camera));
    const bloom = new UnrealBloomPass(new THREE.Vector2(size.width, size.height), 0.35, 0.35, 0.85);
    instance.addPass(bloom);
    instance.addPass(new OutputPass());
    bloomRef.current = bloom;
    return instance;
  }, [gl, scene, camera]);

  useEffect(() => {
    sky.scale.setScalar(1000);
    const uniforms = sky.material.uniforms;
    uniforms.turbidity!.value = timeOfDay === 'day' ? 6 : 10;
    uniforms.rayleigh!.value = timeOfDay === 'day' ? 2 : 0.25;
    uniforms.mieCoefficient!.value = 0.005;
    uniforms.mieDirectionalG!.value = 0.8;
    uniforms.sunPosition!.value.copy(timeOfDay === 'day' ? DAY_SUN : NIGHT_SUN);
    const night = timeOfDay === 'night';
    scene.fog = new THREE.FogExp2(night ? '#07131f' : '#b9d6d2', night ? 0.008 : 0.0016);
    gl.toneMapping = THREE.ACESFilmicToneMapping;
    gl.toneMappingExposure = night ? 1.0 : 1.5;
    gl.info.autoReset = false;
    if (bloomRef.current) bloomRef.current.strength = night ? 0.65 : 0.22;
    return () => {
      scene.fog = null;
      gl.info.autoReset = true;
    };
  }, [timeOfDay, sky, scene, gl]);

  useEffect(() => {
    composer.setSize(size.width, size.height);
  }, [composer, size.width, size.height]);

  useEffect(() => () => composer.dispose(), [composer]);

  useFrame((_, delta) => {
    gl.info.reset();
    composer.render(delta);
    const now = performance.now();
    if (statsStartRef.current === 0) statsStartRef.current = now;
    if (now - statsStartRef.current >= 500) {
      useSimulationStore.getState().setStats({ drawCalls: gl.info.render.calls });
      statsStartRef.current = now;
    }
  }, 1);

  const night = timeOfDay === 'night';
  return (
    <>
      <primitive object={sky} />
      <hemisphereLight args={[night ? '#2f5c8a' : '#d8eeff', '#22301f', night ? 0.9 : 2.4]} />
      <directionalLight
        position={night ? [-20, 14, 18] : [30, 40, -15]}
        color={night ? '#8fb6ff' : '#fff2d6'}
        intensity={night ? 0.6 : 3.6}
        castShadow
        shadow-mapSize-width={1024}
        shadow-mapSize-height={1024}
        shadow-camera-left={-30}
        shadow-camera-right={30}
        shadow-camera-top={30}
        shadow-camera-bottom={-30}
        shadow-camera-near={1}
        shadow-camera-far={120}
        shadow-bias={-0.0003}
      />
    </>
  );
}
