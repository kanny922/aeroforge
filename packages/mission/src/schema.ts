/**
 * LevelSpec 校验器（零依赖实现，等价 zod 的「汇总全部问题 + 完整字段路径」口径）。
 * 本轮约束禁止引入新依赖，故未使用 zod；接口保持 zod 风格：
 * parseLevelSpec(unknown) → LevelSpec，失败抛 LevelValidationError（issues[i].path 如
 * wind.mean[1]、scoring.weights.time）。
 * 校验要点：未知字段拒绝（防拼写错误静默忽略）、gusts ≤ 1（内核单阵风）、
 * ringGate 固定几何（不接受 size）、course=waypoints 至少 2 个航点。
 */

import {
  COURSE_KINDS,
  OBSTACLE_KINDS,
  LevelValidationError,
  type CourseKind,
  type GustSpec,
  type LevelIssue,
  type LevelSpec,
  type ObstacleKind,
  type ObstacleSpec,
  type ScoringWeights,
  type Vec3Tuple,
  type WaypointSpec,
  type WeightKey,
} from './types.js';

interface Context {
  readonly issues: LevelIssue[];
}

function typeName(value: unknown): string {
  if (value === null) return 'null';
  if (Array.isArray(value)) return 'array';
  return typeof value;
}

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null && !Array.isArray(value);
}

function recordAt(
  value: unknown,
  path: string,
  ctx: Context,
  required: readonly string[],
  optional: readonly string[],
): Record<string, unknown> {
  if (!isRecord(value)) {
    ctx.issues.push({ path, message: `期望对象，实际 ${typeName(value)}` });
    return {};
  }
  for (const key of Object.keys(value)) {
    if (!required.includes(key) && !optional.includes(key)) {
      ctx.issues.push({ path: `${path}.${key}`, message: '未知字段' });
    }
  }
  for (const key of required) {
    if (!(key in value)) ctx.issues.push({ path: `${path}.${key}`, message: '缺少必填字段' });
  }
  return value;
}

function numberAt(
  value: unknown,
  path: string,
  ctx: Context,
  options: { readonly min?: number; readonly max?: number; readonly integer?: boolean },
): number {
  if (typeof value !== 'number' || !Number.isFinite(value)) {
    ctx.issues.push({ path, message: `期望有限数字，实际 ${typeName(value)}` });
    return 0;
  }
  if (options.integer && !Number.isInteger(value)) {
    ctx.issues.push({ path, message: `期望整数，实际 ${value}` });
  }
  if (options.min !== undefined && value < options.min) {
    ctx.issues.push({ path, message: `低于下限 ${options.min}，实际 ${value}` });
  }
  if (options.max !== undefined && value > options.max) {
    ctx.issues.push({ path, message: `超过上限 ${options.max}，实际 ${value}` });
  }
  return value;
}

function stringAt(value: unknown, path: string, ctx: Context, maxLength = 120): string {
  if (typeof value !== 'string' || value.length === 0) {
    ctx.issues.push({ path, message: `期望非空字符串，实际 ${typeName(value)}` });
    return '';
  }
  if (value.length > maxLength) ctx.issues.push({ path, message: `长度超过 ${maxLength}` });
  return value;
}

function vec3At(value: unknown, path: string, ctx: Context, bound: number): Vec3Tuple {
  if (!Array.isArray(value) || value.length !== 3) {
    ctx.issues.push({ path, message: `期望长度 3 的数组，实际 ${typeName(value)}` });
    return [0, 0, 0];
  }
  const components = value.map((component, index) =>
    numberAt(component, `${path}[${index}]`, ctx, { min: -bound, max: bound }),
  );
  return [components[0]!, components[1]!, components[2]!];
}

function arrayAt(value: unknown, path: string, ctx: Context): readonly unknown[] {
  if (!Array.isArray(value)) {
    ctx.issues.push({ path, message: `期望数组，实际 ${typeName(value)}` });
    return [];
  }
  return value;
}

function parseGust(value: unknown, path: string, ctx: Context): GustSpec {
  const record = recordAt(value, path, ctx, ['t0', 'duration', 'amplitude', 'direction'], []);
  const direction = vec3At(record.direction, `${path}.direction`, ctx, 1);
  if (direction.every((component) => component === 0)) {
    ctx.issues.push({ path: `${path}.direction`, message: '方向向量不能为零向量' });
  }
  return {
    t0: numberAt(record.t0, `${path}.t0`, ctx, { min: 0, max: 3600 }),
    duration: numberAt(record.duration, `${path}.duration`, ctx, { min: 0.1, max: 120 }),
    amplitude: numberAt(record.amplitude, `${path}.amplitude`, ctx, { min: 0, max: 20 }),
    direction,
  };
}

function parseObstacle(value: unknown, path: string, ctx: Context): ObstacleSpec {
  const record = recordAt(value, path, ctx, ['kind', 'center'], ['size']);
  const kind = stringAt(record.kind, `${path}.kind`, ctx) as ObstacleKind;
  if (!OBSTACLE_KINDS.includes(kind)) {
    ctx.issues.push({ path: `${path}.kind`, message: `不受支持（支持：${OBSTACLE_KINDS.join(' / ')}）` });
  }
  const centerValue = record.center;
  if (!Array.isArray(centerValue) || centerValue.length !== 2) {
    ctx.issues.push({ path: `${path}.center`, message: '期望长度 2 的数组 [x, y]' });
  }
  const center: Vec3Tuple = Array.isArray(centerValue) && centerValue.length === 2
    ? [
        numberAt(centerValue[0], `${path}.center[0]`, ctx, { min: -500, max: 500 }),
        numberAt(centerValue[1], `${path}.center[1]`, ctx, { min: -500, max: 500 }),
        0,
      ]
    : [0, 0, 0];
  if (record.size !== undefined && kind === 'ringGate') {
    ctx.issues.push({ path: `${path}.size`, message: 'ringGate 使用固定门洞几何，不支持 size' });
  }
  return {
    kind,
    center: [center[0], center[1]],
    ...(record.size !== undefined ? { size: vec3At(record.size, `${path}.size`, ctx, 100) } : {}),
  };
}

function parseWaypoint(value: unknown, path: string, ctx: Context): WaypointSpec {
  const record = recordAt(value, path, ctx, ['p'], ['yaw', 'holdTime', 'action']);
  return {
    p: vec3At(record.p, `${path}.p`, ctx, 1000),
    ...(record.yaw !== undefined
      ? { yaw: numberAt(record.yaw, `${path}.yaw`, ctx, { min: -Math.PI, max: Math.PI }) }
      : {}),
    ...(record.holdTime !== undefined
      ? { holdTime: numberAt(record.holdTime, `${path}.holdTime`, ctx, { min: 0, max: 120 }) }
      : {}),
    ...(record.action !== undefined
      ? { action: stringAt(record.action, `${path}.action`, ctx, 40) }
      : {}),
  };
}

function parseWeights(value: unknown, path: string, ctx: Context): Partial<ScoringWeights> {
  const record = recordAt(value, path, ctx, [], ['time', 'deviation', 'energy', 'collision', 'smooth']);
  const keys: readonly WeightKey[] = ['time', 'deviation', 'energy', 'collision', 'smooth'];
  const weights: Record<string, number> = {};
  let total = 0;
  for (const key of keys) {
    if (record[key] === undefined) continue;
    const weight = numberAt(record[key], `${path}.${key}`, ctx, { min: 0, max: 1 });
    weights[key] = weight;
    total += weight;
  }
  if (total <= 0) ctx.issues.push({ path, message: '权重之和必须大于 0' });
  return weights as Partial<ScoringWeights>;
}

/** 解析并校验关卡（传入 JSON.parse 结果）；不合法抛 LevelValidationError */
export function parseLevelSpec(input: unknown): LevelSpec {
  const ctx: Context = { issues: [] };
  const root = recordAt(
    input,
    '(根)',
    ctx,
    ['id', 'name', 'difficulty', 'course', 'durationSeconds', 'drone', 'wind', 'obstacles', 'scoring'],
    ['waypoints', 'formation'],
  );
  const id = stringAt(root.id, 'id', ctx, 60);
  const course = stringAt(root.course, 'course', ctx) as CourseKind;
  if (!COURSE_KINDS.includes(course)) {
    ctx.issues.push({ path: 'course', message: `不受支持（支持：${COURSE_KINDS.join(' / ')}）` });
  }
  const drone = recordAt(root.drone, 'drone', ctx, [], ['mass', 'batteryMah']);
  const wind = recordAt(root.wind, 'wind', ctx, ['mean', 'turbulenceSigma'], ['gusts']);
  const gusts = wind.gusts === undefined ? [] : arrayAt(wind.gusts, 'wind.gusts', ctx);
  if (gusts.length > 1) {
    ctx.issues.push({ path: 'wind.gusts', message: '当前内核 WindConfig 只支持单个阵风，gusts 最多 1 条' });
  }
  const obstacles = arrayAt(root.obstacles, 'obstacles', ctx);
  const waypoints = root.waypoints === undefined ? undefined : arrayAt(root.waypoints, 'waypoints', ctx);
  if (course === 'waypoints' && (waypoints?.length ?? 0) < 2) {
    ctx.issues.push({ path: 'waypoints', message: 'course=waypoints 需要至少 2 个航点' });
  }
  const scoring = recordAt(root.scoring, 'scoring', ctx, ['weights'], ['energyBudgetMah']);
  const formation =
    root.formation === undefined
      ? undefined
      : recordAt(root.formation, 'formation', ctx, ['count', 'spacing'], []);
  const level: LevelSpec = {
    id,
    name: stringAt(root.name, 'name', ctx),
    difficulty: numberAt(root.difficulty, 'difficulty', ctx, { min: 1, max: 5, integer: true }),
    course,
    durationSeconds: numberAt(root.durationSeconds, 'durationSeconds', ctx, { min: 1, max: 600 }),
    drone: {
      ...(drone.mass !== undefined
        ? { mass: numberAt(drone.mass, 'drone.mass', ctx, { min: 0.2, max: 20 }) }
        : {}),
      ...(drone.batteryMah !== undefined
        ? { batteryMah: numberAt(drone.batteryMah, 'drone.batteryMah', ctx, { min: 500, max: 20000 }) }
        : {}),
    },
    wind: {
      mean: vec3At(wind.mean, 'wind.mean', ctx, 20),
      turbulenceSigma: numberAt(wind.turbulenceSigma, 'wind.turbulenceSigma', ctx, { min: 0, max: 10 }),
      ...(wind.gusts !== undefined
        ? { gusts: gusts.map((gust, index) => parseGust(gust, `wind.gusts[${index}]`, ctx)) }
        : {}),
    },
    obstacles: obstacles.map((obstacle, index) => parseObstacle(obstacle, `obstacles[${index}]`, ctx)),
    ...(waypoints !== undefined
      ? {
          waypoints: waypoints.map((waypoint, index) => parseWaypoint(waypoint, `waypoints[${index}]`, ctx)),
        }
      : {}),
    ...(formation !== undefined
      ? {
          formation: {
            count: numberAt(formation.count, 'formation.count', ctx, { min: 1, max: 10, integer: true }),
            spacing: numberAt(formation.spacing, 'formation.spacing', ctx, { min: 0, max: 20 }),
          },
        }
      : {}),
    scoring: {
      weights: parseWeights(scoring.weights, 'scoring.weights', ctx),
      ...(scoring.energyBudgetMah !== undefined
        ? { energyBudgetMah: numberAt(scoring.energyBudgetMah, 'scoring.energyBudgetMah', ctx, { min: 0, max: 50000 }) }
        : {}),
    },
  };
  if (ctx.issues.length > 0) throw new LevelValidationError(ctx.issues);
  return level;
}