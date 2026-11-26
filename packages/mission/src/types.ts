/**
 * 关卡 DSL 类型定义（LevelSpec）与校验错误。
 * 物理含义：关卡 = 场景声明（风/障碍/编队）+ 评分口径（权重/时长预算）。
 * 单位：SI（m、s、m/s、mAh），角度用弧度；NED（z 向下，地面 z = 0）。
 * 约束：当前内核 WindConfig 仅支持单个阵风，故 gusts 最多 1 条（见 schema 校验）。
 */

export const COURSE_KINDS = ['hover', 'square', 'gate', 'waypoints'] as const;
export type CourseKind = (typeof COURSE_KINDS)[number];

export const OBSTACLE_KINDS = ['shelf', 'tower', 'ringGate', 'pipe'] as const;
export type ObstacleKind = (typeof OBSTACLE_KINDS)[number];

export type Vec3Tuple = readonly [number, number, number];

export interface GustSpec {
  /** 阵风起始时刻，s */
  readonly t0: number;
  /** 阵风持续时间，s（1−cos 包络） */
  readonly duration: number;
  /** 阵风峰值幅值，m/s */
  readonly amplitude: number;
  /** 阵风方向（无需归一化，运行器归一化） */
  readonly direction: Vec3Tuple;
}

export interface ObstacleSpec {
  readonly kind: ObstacleKind;
  /** 水平中心 [x, y]，m */
  readonly center: readonly [number, number];
  /** 整体尺寸 [x, y, z]，m；缺省按类型取内置尺寸（ringGate 固定几何） */
  readonly size?: Vec3Tuple;
}

export interface WaypointSpec {
  /** 位置 [x, y, z]，NED，m */
  readonly p: Vec3Tuple;
  /** 参考偏航角，rad（缺省沿速度方向） */
  readonly yaw?: number;
  /** 到达后悬停时长，s（拍照点） */
  readonly holdTime?: number;
  /** 动作标签（如 photo），仅记录用途 */
  readonly action?: string;
}

export interface ScoringWeights {
  readonly time: number;
  readonly deviation: number;
  readonly energy: number;
  readonly collision: number;
  readonly smooth: number;
}

export type WeightKey = keyof ScoringWeights;

export interface LevelSpec {
  readonly id: string;
  readonly name: string;
  /** 难度 1–5 */
  readonly difficulty: number;
  readonly course: CourseKind;
  /** 参考完成时长，s（s_time 的 1 分基准） */
  readonly durationSeconds: number;
  readonly drone: { readonly mass?: number; readonly batteryMah?: number };
  readonly wind: {
    readonly mean: Vec3Tuple;
    readonly turbulenceSigma: number;
    readonly gusts?: readonly GustSpec[];
  };
  readonly obstacles: readonly ObstacleSpec[];
  readonly waypoints?: readonly WaypointSpec[];
  /** 多机编队（沿 x 一字排开，间距 spacing）；缺省单机 */
  readonly formation?: { readonly count: number; readonly spacing: number };
  readonly scoring: {
    readonly weights: Partial<ScoringWeights>;
    /** 能耗预算，mAh；缺省按悬停功率 × durationSeconds 估算 */
    readonly energyBudgetMah?: number;
  };
}

export interface LevelIssue {
  readonly path: string;
  readonly message: string;
}

/** 关卡校验失败：携带全部问题（含完整字段路径） */
export class LevelValidationError extends Error {
  readonly issues: readonly LevelIssue[];
  constructor(issues: readonly LevelIssue[]) {
    super(
      `关卡校验失败（${issues.length} 处）：\n${issues
        .map((issue) => `  ${issue.path}: ${issue.message}`)
        .join('\n')}`,
    );
    this.name = 'LevelValidationError';
    this.issues = issues;
  }
}