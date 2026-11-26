// 适配层对外契约：NED ↔ WGS84 局部基准换算（仅本层允许坐标系换算）。
// PX4 SITL / WebSocket 桥接在 apps/server，详见 docs/spec.md 第 12 章、
// docs/px4-integration.md。

export * from './datum.js';