/**
 * UDP 端到端测试（Node dgram，无第三方 MAVLink 库）：
 * GCS HEARTBEAT → 仿真 HEARTBEAT；COMMAND_LONG ARM → ACK；Mode B GLOBAL_POSITION_INT。
 * 真实 pymavlink 交叉验证由验收脚本单独运行（端口 14550）。
 */

import assert from 'node:assert/strict';
import { createSocket, type Socket } from 'node:dgram';
import { test } from 'node:test';
import { loadBuiltinLevel } from '@aeroforge/mission';
import {
  GCS_COMPONENT_ID,
  GCS_SYSTEM_ID,
  encodeMessage,
  MavlinkStreamParser,
  type CommandAckMessage,
  type CommandLongMessage,
  type GlobalPositionIntMessage,
  type HeartbeatMessage,
  type MavlinkMessage,
} from '@aeroforge/protocol';
import { Px4Bridge } from './bridge.js';
import { SimulationSession } from './session.js';

function waitForMessage(
  socket: Socket,
  predicate: (message: MavlinkMessage) => boolean,
  timeoutMs = 2000,
): Promise<MavlinkMessage> {
  return new Promise((resolve, reject) => {
    const parser = new MavlinkStreamParser();
    const timer = setTimeout(() => {
      socket.off('message', onMessage);
      reject(new Error(`等待 MAVLink 消息超时（${timeoutMs}ms）`));
    }, timeoutMs);
    const onMessage = (message: Buffer): void => {
      const parsed = parser.push(message);
      for (const item of parsed) {
        if (item.message && predicate(item.message)) {
          clearTimeout(timer);
          socket.off('message', onMessage);
          resolve(item.message);
          return;
        }
      }
    };
    socket.on('message', onMessage);
  });
}

function send(socket: Socket, port: number, message: MavlinkMessage): void {
  socket.send(encodeMessage(message, { sequence: 0, systemId: GCS_SYSTEM_ID, componentId: GCS_COMPONENT_ID }), port, '127.0.0.1');
}

test('UDP 桥接：心跳、ARM ACK、Mode B 全球位置', { timeout: 6000 }, async () => {
  const session = new SimulationSession(loadBuiltinLevel('hover-01'), 1);
  const bridge = new Px4Bridge({ mode: 'b', port: 0, session, log: () => undefined });
  const client = createSocket('udp4');
  await bridge.start();
  try {
    const address = bridge.address();
    assert.ok(address);
    const gcsHeartbeat: HeartbeatMessage = {
      name: 'HEARTBEAT',
      type: 2,
      autopilot: 12,
      baseMode: 0,
      customMode: 0,
      systemStatus: 3,
      mavlinkVersion: 3,
    };
    const heartbeatPromise = waitForMessage(client, (message) => message.name === 'HEARTBEAT');
    send(client, address.port, gcsHeartbeat);
    const heartbeat = (await heartbeatPromise) as HeartbeatMessage;
    assert.equal(heartbeat.type, 2);
    assert.equal(heartbeat.autopilot, 12);
    assert.equal(heartbeat.mavlinkVersion, 3);

    const arm: CommandLongMessage = {
      name: 'COMMAND_LONG',
      targetSystem: 1,
      targetComponent: 1,
      command: 400,
      confirmation: 0,
      param1: 1,
      param2: 0,
      param3: 0,
      param4: 0,
      param5: 0,
      param6: 0,
      param7: 0,
    };
    const ackPromise = waitForMessage(client, (message) => message.name === 'COMMAND_ACK');
    send(client, address.port, arm);
    const ack = (await ackPromise) as CommandAckMessage;
    assert.equal(ack.command, 400);
    assert.equal(ack.result, 0);
    assert.equal(ack.targetSystem, GCS_SYSTEM_ID);
    assert.equal(ack.targetComponent, GCS_COMPONENT_ID);
    assert.equal(session.isArmed, true);

    const globalPromise = waitForMessage(client, (message) => message.name === 'GLOBAL_POSITION_INT');
    const global = (await globalPromise) as GlobalPositionIntMessage;
    assert.ok(global.lat > 310_000_000 && global.lat < 320_000_000, `lat=${global.lat}`);
    assert.ok(global.lon > 1_210_000_000 && global.lon < 1_220_000_000, `lon=${global.lon}`);
  } finally {
    await new Promise<void>((resolve) => client.close(() => resolve()));
    await bridge.close();
  }
});