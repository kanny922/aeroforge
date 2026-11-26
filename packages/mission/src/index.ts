// 任务层对外契约：关卡 DSL（LevelSpec）、障碍几何、参考轨迹、评分引擎、内置关卡与 LLM 生成。
// 纯逻辑包（仅依赖 sim-core 与 planning），仿真运行由 CLI 负责。详见 docs/spec.md §11。

export * from './types.js';
export { parseLevelSpec } from './schema.js';
export {
  OBSTACLE_DEFAULT_SIZE,
  GATE_OPENING_WIDTH,
  GATE_OPENING_HEIGHT,
  GATE_CENTER_Z,
  obstacleBoxes,
  levelObstacleAabbs,
  createLevelWorld,
} from './geometry.js';
export {
  createMissionReference,
  referenceForAircraft,
  missionStartPosition,
  formationOffset,
  aircraftCount,
  hoverReference,
  type MissionReference,
  type MissionReferenceSample,
  type ReferenceWindow,
} from './reference.js';
export {
  DEFAULT_WEIGHTS,
  CRASH_IMPACT_SPEED,
  SCRAPE_PENALTY,
  DEVIATION_FULL_SCORE,
  DEVIATION_ZERO_SCORE,
  SMOOTH_REFERENCE_FLOOR,
  defaultEnergyBudgetMah,
  resolveWeights,
  scoreMission,
  averageFormationScore,
  standardDeviation,
  type MissionRunRecord,
  type MissionRunSample,
  type MissionScore,
  type ScoreComponents,
  type FailureEvent,
  type FailureKind,
} from './scoring.js';
export {
  BUILTIN_LEVELS_DIR,
  loadLevelFile,
  loadLevelsFromDirectory,
  loadBuiltinLevels,
  loadBuiltinLevel,
  fallbackLevel,
} from './levels.js';
export {
  generateLevel,
  missionToolSchema,
  LevelGenerationError,
  type GeneratedLevel,
  type GenerateLevelOptions,
  type LlmTransport,
  type LlmTransportRequest,
} from './llm-gen.js';