import { test } from 'node:test';
import assert from 'node:assert/strict';
import { vec3, type Vec3 } from '@aeroforge/sim-core';
import { planMinSnap, type MinSnapTrajectory } from './minsnap.js';

function snapAt(trajectory: MinSnapTrajectory, time: number, h: number): Vec3 {
  const before = trajectory.evaluate(time - h).jerk;
  const after = trajectory.evaluate(time + h).jerk;
  return vec3.scale(vec3.subtract(after, before), 1 / (2 * h));
}

test('直线三航点：端点位置/速度/加速度正确，内部航点 C0–C4 连续', () => {
  const waypoints = [vec3.vec3(0, 0, -2), vec3.vec3(4, 0, -2), vec3.vec3(8, 0, -2)];
  const trajectory = planMinSnap(waypoints);
  const start = trajectory.evaluate(0);
  const end = trajectory.evaluate(trajectory.duration);
  assert.ok(vec3.length(vec3.subtract(start.position, waypoints[0]!)) < 1e-6);
  assert.ok(vec3.length(start.velocity) < 1e-6);
  assert.ok(vec3.length(start.acceleration) < 1e-6);
  assert.ok(vec3.length(vec3.subtract(end.position, waypoints[2]!)) < 1e-6);
  assert.ok(vec3.length(end.velocity) < 1e-6);
  assert.ok(vec3.length(end.acceleration) < 1e-6);
  const knotTime = trajectory.segmentTimes[0]!;
  const epsilon = 1e-4;
  const atKnot = trajectory.evaluate(knotTime);
  const left = trajectory.evaluate(knotTime - epsilon);
  const right = trajectory.evaluate(knotTime + epsilon);
  assert.ok(vec3.length(vec3.subtract(atKnot.position, waypoints[1]!)) < 1e-6, '航点位置');
  // C0：两侧 ε 处都收敛到 knot 点（允许 O(|v|·ε)≈3e-4 采样偏差）
  assert.ok(vec3.length(vec3.subtract(left.position, atKnot.position)) < 5e-4, 'C0 左');
  assert.ok(vec3.length(vec3.subtract(right.position, atKnot.position)) < 5e-4, 'C0 右');
  assert.ok(vec3.length(vec3.subtract(left.velocity, right.velocity)) < 1e-3, 'C1');
  assert.ok(vec3.length(vec3.subtract(left.acceleration, right.acceleration)) < 1e-2, 'C2');
  assert.ok(vec3.length(vec3.subtract(left.jerk, right.jerk)) < 1e-1, 'C3');
  assert.ok(vec3.length(vec3.subtract(snapAt(trajectory, knotTime - epsilon, epsilon), snapAt(trajectory, knotTime + epsilon, epsilon))) < 1, 'C4');
});

test('直角航点：拐点位置精确、速度连续、轨迹时间按梯形启发式', () => {
  const waypoints = [vec3.vec3(0, 0, -2), vec3.vec3(4, 0, -2), vec3.vec3(4, 4, -2)];
  const trajectory = planMinSnap(waypoints, { velocityMax: 2, accelerationMax: 3 });
  const knotTime = trajectory.segmentTimes[0]!;
  const atKnot = trajectory.evaluate(knotTime);
  assert.ok(vec3.length(vec3.subtract(atKnot.position, waypoints[1]!)) < 1e-6);
  // d=4 > vMax²/aMax=4/3 → T = d/vMax + vMax/aMax = 2 + 2/3
  assert.ok(Math.abs(knotTime - (4 / 2 + 2 / 3)) < 1e-9);
  // 拐点处速度方向已开始转向第二段（非对称转弯），但速度连续（两侧 ε 处无跳变）
  assert.ok(atKnot.velocity.x > 0.5);
  const before = trajectory.evaluate(knotTime - 1e-4);
  const after = trajectory.evaluate(knotTime + 1e-4);
  assert.ok(vec3.length(vec3.subtract(before.velocity, after.velocity)) < 1e-2, '拐点速度连续');
});

test('对称性：直线轨迹 v(t) 关于中点镜像对称', () => {
  const waypoints = [vec3.vec3(0, 0, -2), vec3.vec3(4, 0, -2), vec3.vec3(8, 0, -2)];
  const trajectory = planMinSnap(waypoints);
  for (const fraction of [0.1, 0.25, 0.4]) {
    const t1 = fraction * trajectory.duration;
    const t2 = trajectory.duration - t1;
    const v1 = trajectory.evaluate(t1).velocity;
    const v2 = trajectory.evaluate(t2).velocity;
    assert.ok(Math.abs(v1.x - v2.x) < 1e-6, `vx 镜像 @f=${fraction}`);
  }
});

test('jerk 峰值对比：min-snap 比直线插值低 40% 以上', () => {
  const waypoints = [vec3.vec3(0, 0, -2), vec3.vec3(4, 0, -2), vec3.vec3(4, 4, -2)];
  const trajectory = planMinSnap(waypoints, { velocityMax: 2, accelerationMax: 3 });
  const h = 1 / 400;
  const times: number[] = [];
  for (let t = 0.5 * h; t < trajectory.duration; t += h) times.push(t);
  const maxJerkMinSnap = Math.max(...times.map((t) => vec3.length(trajectory.evaluate(t).jerk)));
  // 直线插值基线：每段常速 v_i = Δw_i/T_i，拐点速度跳变 ⇒ jerk 冲激，采样值 = |Δv|/4h²
  const segmentTimes = [...trajectory.segmentTimes];
  const deltaV = vec3.subtract(
    vec3.scale(vec3.subtract(waypoints[2]!, waypoints[1]!), 1 / segmentTimes[1]!),
    vec3.scale(vec3.subtract(waypoints[1]!, waypoints[0]!), 1 / segmentTimes[0]!),
  );
  const maxJerkLinear = vec3.length(deltaV) / (4 * h * h);
  const ratio = maxJerkMinSnap / maxJerkLinear;
  assert.ok(ratio < 0.6, `jerk 峰比=${ratio}（min-snap=${maxJerkMinSnap}，直线=${maxJerkLinear}）`);
});

test('确定性：两次规划求值逐位一致', () => {
  const waypoints = [vec3.vec3(0, 0, -2), vec3.vec3(3, 1, -2.5), vec3.vec3(5, -1, -2)];
  const first = planMinSnap(waypoints);
  const second = planMinSnap(waypoints);
  for (let i = 0; i <= 40; i++) {
    const t = (first.duration * i) / 40;
    assert.deepStrictEqual(first.evaluate(t), second.evaluate(t));
  }
});

test('航点不足 2 个 → 抛错', () => {
  assert.throws(() => planMinSnap([vec3.vec3(0, 0, -2)]));
});
