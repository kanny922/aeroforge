/**
 * NED ↔ three 坐标与姿态转换 + 快照插值（渲染层数学，纯函数零依赖）。
 * 坐标约定（宪法第 5 条）：核心全链路 NED（x 北、y 东、z 向下），
 * three 场景取 y 向上，映射 three = R_x(+90°)·NED，即
 *   threeX = nedX（北）、threeY = −nedZ（上）、threeZ = nedY（东）。
 * 姿态：sim 四元数 (w,x,y,z) body→NED；three 四元数 (x,y,z,w)；
 *   q_three = q_M ⊗ q_ned ⊗ q_M*（共轭映射），化简后 = (w, x, −z, y)。
 * 欧拉角只在此处做**显示层**提取（人工地平仪），禁止用于积分（宪法第 6 条）。
 * 插值：位置线性、姿态 slerp——渲染只读快照的插值读取（宪法第 4 条）。
 */

export interface QuatWxyz {
  readonly w: number;
  readonly x: number;
  readonly y: number;
  readonly z: number;
}

export interface Vec3Ned {
  readonly x: number;
  readonly y: number;
  readonly z: number;
}

export type ThreeVector = readonly [number, number, number];
export type ThreeQuaternion = readonly [number, number, number, number];

/** NED 向量 → three 向量：(x 北, y 东, z 下) → (北, 上, 东) */
export function toThreePosition(position: Vec3Ned): ThreeVector {
  return [position.x, -position.z, position.y];
}

/** NED 速度/加速度等自由向量 → three 向量（同映射） */
export function toThreeDirection(vector: Vec3Ned): ThreeVector {
  return [vector.x, -vector.z, vector.y];
}

/** sim 四元数 (w,x,y,z) body→NED → three 四元数 (x,y,z,w) */
export function toThreeQuaternion(q: QuatWxyz): ThreeQuaternion {
  // q_three = q_M ⊗ q_ned ⊗ q_M*（共轭映射），q_M = 绕 x +90°。
  // 代入化简后恰为轴置换：(w,x,y,z) → (w,x,−z,y)，即 three (x,−z,y,w)。
  const minusZ = q.z === 0 ? 0 : -q.z; // 归一化符号零（deepStrictEqual 区分 −0）
  return [q.x, minusZ, q.y, q.w];
}

/** 四元数 (w,x,y,z) → 3×3 旋转矩阵（行主序，body→NED） */
export function quaternionToMatrix(q: QuatWxyz): readonly (readonly number[])[] {
  const { w, x, y, z } = q;
  const xx = x * x;
  const yy = y * y;
  const zz = z * z;
  return [
    [1 - 2 * (yy + zz), 2 * (x * y - w * z), 2 * (x * z + w * y)],
    [2 * (x * y + w * z), 1 - 2 * (xx + zz), 2 * (y * z - w * x)],
    [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (xx + yy)],
  ];
}

/**
 * 显示层欧拉角（ZYX 航空序，弧度；与 sim-core quat.fromEuler 同约定）：
 * yaw 北偏东为正、pitch 抬头为正、roll 右滚为正。
 * 提取式（sim 矩阵为行主序 flat，m[0..8]）：
 *   yaw = atan2(m[3], m[0])，pitch = asin(−m[6])，roll = atan2(m[7], m[8])。
 */
export function eulerForDisplay(q: QuatWxyz): { yaw: number; pitch: number; roll: number } {
  const rotation = quaternionToMatrix(q);
  const yaw = Math.atan2(rotation[1]![0]!, rotation[0]![0]!);
  const pitch = Math.asin(Math.min(1, Math.max(-1, -rotation[2]![0]!)));
  const roll = Math.atan2(rotation[2]![1]!, rotation[2]![2]!);
  return { yaw, pitch, roll };
}

function slerpQuaternion(a: QuatWxyz, b: QuatWxyz, t: number): QuatWxyz {
  let dot = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
  let sign = 1;
  if (dot < 0) {
    dot = -dot;
    sign = -1;
  }
  const bw = sign * b.w;
  const bx = sign * b.x;
  const by = sign * b.y;
  const bz = sign * b.z;
  if (dot > 0.9995) {
    const x = a.x + (bx - a.x) * t;
    const y = a.y + (by - a.y) * t;
    const z = a.z + (bz - a.z) * t;
    const w = a.w + (bw - a.w) * t;
    const length = Math.hypot(w, x, y, z);
    return { w: w / length, x: x / length, y: y / length, z: z / length };
  }
  const halfAngle = Math.acos(dot);
  const sinHalf = Math.sin(halfAngle);
  const weightA = Math.sin((1 - t) * halfAngle) / sinHalf;
  const weightB = Math.sin(t * halfAngle) / sinHalf;
  return {
    w: weightA * a.w + weightB * bw,
    x: weightA * a.x + weightB * bx,
    y: weightA * a.y + weightB * by,
    z: weightA * a.z + weightB * bz,
  };
}

/** 可插值快照（位置 + 姿态），渲染在两帧快照间插值读取 */
export interface InterpolableSnapshot {
  readonly time: number;
  readonly position: Vec3Ned;
  readonly attitude: QuatWxyz;
}

/** 位置线性 + 姿态 slerp；t 为两快照时间内的归一化位置（外部负责钳制） */
export function interpolateSnapshot(
  before: InterpolableSnapshot,
  after: InterpolableSnapshot,
  t: number,
): InterpolableSnapshot {
  const position = {
    x: before.position.x + (after.position.x - before.position.x) * t,
    y: before.position.y + (after.position.y - before.position.y) * t,
    z: before.position.z + (after.position.z - before.position.z) * t,
  };
  return {
    time: before.time + (after.time - before.time) * t,
    position,
    attitude: slerpQuaternion(before.attitude, after.attitude, t),
  };
}
