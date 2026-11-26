// 规划层对外契约：全局路径（A* / RRT*）、局部避障（VO）、
// 最小 snap 轨迹与跟踪器。详见 docs/spec.md 第 10 章。

export { astarPlan, type AstarOptions, type AstarResult, type GridWorld } from './astar.js';
export { rrtStarPlan, type RrtStarOptions } from './rrtstar.js';
export { computeSafeVelocity, spheresFromAabbs, type MovingObstacle, type VelocityObstacleOptions } from './vo.js';
export { planMinSnap, type MinSnapOptions, type MinSnapTrajectory, type TrajectoryEvaluation } from './minsnap.js';
export { createTracker, type ReferenceState, type Tracker, type TrackerOptions } from './tracker.js';
export { luFactor, luSolve, type LuFactors } from './linear-solve.js';
