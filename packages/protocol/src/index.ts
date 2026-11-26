// 通信协议对外契约：手写 MAVLink v2 编解码（零第三方依赖）。
// 帧格式/CRC/x25/静态 CRC_EXTRA → mavlink.ts、frame.ts；十类消息 → messages.ts。
// WebSocket 遥测帧与 PX4 SITL 桥接消费本包，详见 docs/spec.md 第 12 章
// 与 docs/px4-integration.md。

export * from './mavlink.js';
export * from './messages.js';
export * from './encode.js';
export * from './decode.js';
export * from './frame.js';
export * from './payload.js';