// 风扰航线手动测试脚本（原 src/_debug-course.ts 迁入）。
// 用法（先 pnpm --filter @aeroforge/control build）：
//   node packages/control/scripts/wind-course.mjs <seed> [风速m/s]
// 风速 >0 时注入沿 +x 常值风（湍流强度 1.5），输出轨迹采样与最大偏差。

import { DEFAULT_WIND_CONFIG, vec3 } from '@aeroforge/sim-core';
import { Ekf } from '@aeroforge/estimation';
import {
  buildModel,
  buildSensorRig,
  CascadePidController,
  hoverInitialState,
  minSnapReference,
  runClosedLoop,
  squareCourseTrajectory,
} from '../dist/index.js';

const seed = Number(process.argv[2] ?? 102);
const windSpeed = Number(process.argv[3] ?? 0);

const trajectory = squareCourseTrajectory();
const windConfig =
  windSpeed > 0
    ? { ...DEFAULT_WIND_CONFIG, meanWind: vec3.vec3(windSpeed, 0, 0), turbulenceIntensity: 1.5 }
    : undefined;
const model = buildModel(seed, windConfig);
const result = runClosedLoop({
  controller: new CascadePidController(),
  estimator: new Ekf({ initialPosition: vec3.vec3(0, 0, -2) }),
  truthBypass: false,
  referenceOf: minSnapReference(trajectory),
  model,
  rig: buildSensorRig(seed, model),
  initialState: hoverInitialState(),
  duration: trajectory.duration,
});

console.log(`风速=${windSpeed}m/s seed=${seed}`);
let maxDev = 0;
let maxAt = 0;
for (const s of result.samples) {
  if (s.deviation > maxDev) {
    maxDev = s.deviation;
    maxAt = s.time;
  }
  if (Math.round(s.time * 4) % 4 === 0) {
    console.log(
      `t=${s.time.toFixed(1)} 真=(${s.truth.x.toFixed(2)},${s.truth.y.toFixed(2)},${s.truth.z.toFixed(2)}) 参考=(${s.reference.x.toFixed(2)},${s.reference.y.toFixed(2)}) 偏差=${s.deviation.toFixed(3)}`,
    );
  }
}
console.log(`最大偏差=${maxDev.toFixed(4)}m @t=${maxAt.toFixed(2)}s 总耗时=${trajectory.duration.toFixed(2)}s`);
