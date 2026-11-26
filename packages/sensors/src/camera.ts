/**
 * 相机（30 Hz）：640×480 RGB + 深度缓冲 + 语义分割 mask（真值，无噪声）。
 * 实现：针孔模型逐像素射线求交（复用 sim-core world.raycast），
 * 相机沿机体 +z 轴（水平姿态时垂直向下）。
 * 内参：fx = fy = W/(2·tan(FOV_h/2))，主点取像素中心。
 * 语义类别：0 = 天空，1 = 地面，2 = 障碍；深度为射线欧氏距离，m，
 * 未命中 Infinity。RGB 按类别基色 × 朗伯着色（太阳方向 NED (0.3,0.2,−1)）。
 * 参考：Hartley & Zisserman 2003（针孔模型）；光线追踪语义真值同 AirSim。
 */

import {
  quat,
  raycast,
  vec3,
  type Prng,
  type SimState,
  type World,
} from '@aeroforge/sim-core';
import { Sensor } from './sensor.js';
import {
  CAMERA_FREQUENCY_HZ,
  CAMERA_HEIGHT,
  CAMERA_HORIZONTAL_FOV,
  CAMERA_MAX_DEPTH,
  CAMERA_WIDTH,
} from './constants.js';

export interface CameraMeasurement {
  readonly time: number;
  readonly width: number;
  readonly height: number;
  /** RGB 行优先，长度 3·W·H */
  readonly rgb: Uint8ClampedArray;
  /** 深度（射线距离），m；Infinity = 天空 */
  readonly depth: Float64Array;
  /** 语义 mask：0 天空 / 1 地面 / 2 障碍 */
  readonly semantic: Uint8Array;
}

export interface CameraOptions {
  readonly prng: Prng;
  readonly world: World;
  readonly width?: number;
  readonly height?: number;
  readonly startTime?: number;
}

const SKY_RGB: readonly [number, number, number] = [135, 206, 235];
const GROUND_RGB: readonly [number, number, number] = [60, 120, 60];
const OBSTACLE_RGB: readonly [number, number, number] = [140, 140, 140];
const SUN_DIRECTION = vec3.normalize(vec3.vec3(0.3, 0.2, -1));

export class Camera extends Sensor<CameraMeasurement> {
  private readonly world: World;
  readonly width: number;
  readonly height: number;
  private readonly focalLength: number;
  private readonly centerX: number;
  private readonly centerY: number;

  constructor(options: CameraOptions) {
    super(options.prng, CAMERA_FREQUENCY_HZ, options.startTime ?? 0);
    this.world = options.world;
    this.width = options.width ?? CAMERA_WIDTH;
    this.height = options.height ?? CAMERA_HEIGHT;
    this.focalLength = this.width / (2 * Math.tan(CAMERA_HORIZONTAL_FOV / 2));
    this.centerX = (this.width - 1) / 2;
    this.centerY = (this.height - 1) / 2;
  }

  protected measure(trueState: SimState, t: number): CameraMeasurement {
    const pixelCount = this.width * this.height;
    const rgb = new Uint8ClampedArray(pixelCount * 3);
    const depth = new Float64Array(pixelCount);
    const semantic = new Uint8Array(pixelCount);
    for (let v = 0; v < this.height; v++) {
      for (let u = 0; u < this.width; u++) {
        const index = v * this.width + u;
        const directionBody = vec3.normalize(
          vec3.vec3((u - this.centerX) / this.focalLength, (v - this.centerY) / this.focalLength, 1),
        );
        const directionNed = quat.rotateVector(trueState.attitude, directionBody);
        const hit = raycast(this.world, trueState.position, directionNed, CAMERA_MAX_DEPTH);
        const category = hit === null ? 0 : hit.obstacleIndex === -1 ? 1 : 2;
        semantic[index] = category;
        depth[index] = hit === null ? Infinity : hit.distance;
        const base = category === 0 ? SKY_RGB : category === 1 ? GROUND_RGB : OBSTACLE_RGB;
        const shade =
          hit === null ? 1 : 0.5 + 0.5 * Math.max(0, vec3.dot(hit.normal, SUN_DIRECTION));
        rgb[index * 3] = base[0] * shade;
        rgb[index * 3 + 1] = base[1] * shade;
        rgb[index * 3 + 2] = base[2] * shade;
      }
    }
    return { time: t, width: this.width, height: this.height, rgb, depth, semantic };
  }
}