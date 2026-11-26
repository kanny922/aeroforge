/**
 * UDP / MAVLink v2 双向桥接：仿真 → GCS/PX4 遥测，GCS/PX4 → 仿真控制。
 * 监听 0.0.0.0:14550（可配），对端地址取最近一个合法 MAVLink 数据包来源。
 * 模式 A/B 的差别仅在遥测与日志：B 额外发 GLOBAL_POSITION_INT 供 QGC 地图；
 * 两者都处理 setpoint / COMMAND_LONG / PARAM_REQUEST_READ。
 * 炸机后仍发 HEARTBEAT（custom_mode 置 crash 位），但完全停止 ATTITUDE/位置遥测。
 */

import { Buffer } from 'node:buffer';
import { createSocket, type RemoteInfo, type Socket } from 'node:dgram';
import type { AddressInfo } from 'node:net';
import { createLocalDatum, type LocalDatum } from '@aeroforge/adapters';
import type { Vec3 } from '@aeroforge/sim-core';
import {
  GCS_COMPONENT_ID,
  GCS_SYSTEM_ID,
  SIM_COMPONENT_ID,
  SIM_SYSTEM_ID,
  encodeMessage,
  MavlinkStreamParser,
  type CommandLongMessage,
  type MavlinkMessage,
  type ParamRequestReadMessage,
  type ParamValueMessage,
  type ParsedFrame,
  type SetPositionTargetLocalNedMessage,
} from '@aeroforge/protocol';
import type { BridgeMode } from './config.js';
import type { SimulationSession } from './session.js';
import {
  MAV_RESULT,
  attitudeOf,
  commandAckOf,
  globalPositionOf,
  heartbeatOf,
  localPositionOf,
} from './telemetry.js';

const MAV_CMD_NAV_TAKEOFF = 22;
const MAV_CMD_NAV_LAND = 21;
const MAV_CMD_COMPONENT_ARM_DISARM = 400;
const MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN = 246;
const MAV_PARAM_TYPE_REAL32 = 9;
const DEFAULT_DATUM = createLocalDatum(31.2304, 121.4737, 4);

interface ParameterDefinition {
  readonly value: number;
  readonly index: number;
}

const PARAMETERS: ReadonlyMap<string, ParameterDefinition> = new Map([
  ['MPC_XY_P', { value: 0.95, index: 0 }],
  ['MPC_Z_P', { value: 1, index: 1 }],
  ['MPC_TAKEOFF_SPEED', { value: 1, index: 2 }],
  ['MPC_LAND_SPEED', { value: 0.5, index: 3 }],
]);

export interface BridgeOptions {
  readonly mode: BridgeMode;
  readonly port: number;
  readonly session: SimulationSession;
  readonly host?: string;
  readonly datum?: LocalDatum;
  readonly log?: (message: string) => void;
}

export class Px4Bridge {
  private readonly socket: Socket;
  private readonly parser = new MavlinkStreamParser();
  private readonly timers: NodeJS.Timeout[] = [];
  private readonly datum: LocalDatum;
  private readonly log: (message: string) => void;
  private readonly home: Vec3;
  private remote: RemoteInfo | null = null;
  private sequence = 0;
  private telemetryTicks = 0;
  private lastRealTime = performance.now();
  private running = false;
  private peerHeartbeatSeen = false;
  private rcWarningLogged = false;

  constructor(readonly options: BridgeOptions) {
    this.socket = createSocket('udp4');
    this.datum = options.datum ?? DEFAULT_DATUM;
    this.log = options.log ?? console.log;
    this.home = options.session.state.position;
  }

  async start(): Promise<void> {
    await new Promise<void>((resolve, reject) => {
      this.socket.once('error', reject);
      this.socket.bind(this.options.port, this.options.host ?? '0.0.0.0', () => {
        this.socket.off('error', reject);
        resolve();
      });
    });
    this.socket.on('message', (message, remote) => this.handleDatagram(message, remote));
    this.socket.on('error', (error) => this.log(`UDP 错误：${error.message}`));
    this.running = true;
    this.lastRealTime = performance.now();
    this.timers.push(setInterval(() => this.realtimeTick(), 2));
    this.timers.push(setInterval(() => this.sendHeartbeat(), 1000));
    this.timers.push(setInterval(() => this.sendTelemetry(), 50));
    this.log(
      this.options.mode === 'a'
        ? '模式 A：仿真机作为被控对象（等待 PX4 SITL）'
        : '模式 B：仿真机作为 SITL 替身（等待 QGroundControl）',
    );
  }

  address(): AddressInfo | null {
    const address = this.socket.address();
    return typeof address === 'string' ? null : address;
  }

  async close(): Promise<void> {
    this.running = false;
    for (const timer of this.timers) clearInterval(timer);
    if (this.socket.address() === null) return;
    await new Promise<void>((resolve) => this.socket.close(() => resolve()));
  }

  private readonly realtimeTick = (): void => {
    if (!this.running) return;
    const now = performance.now();
    const realDt = (now - this.lastRealTime) / 1000;
    this.lastRealTime = now;
    this.options.session.advance(realDt);
  };

  private handleDatagram(message: Uint8Array, remote: RemoteInfo): void {
    const parsed = this.parser.push(message);
    if (parsed.length === 0) return;
    this.remote = remote;
    for (const item of parsed) this.handleFrame(item);
  }

  private handleFrame(parsed: ParsedFrame): void {
    const message = parsed.message;
    if (message === null) {
      this.log(`跳过未知 MAVLink 消息 #${parsed.frame.header.messageId}（${parsed.frame.payload.length} 字节）`);
      return;
    }
    switch (message.name) {
      case 'HEARTBEAT':
        this.handlePeerHeartbeat(parsed.frame.header.systemId);
        break;
      case 'SET_POSITION_TARGET_LOCAL_NED':
        this.handleSetpoint(message);
        break;
      case 'COMMAND_LONG':
        this.handleCommand(message, parsed.frame.header.systemId, parsed.frame.header.componentId);
        break;
      case 'PARAM_REQUEST_READ':
        this.handleParameterRequest(message);
        break;
      case 'RC_CHANNELS_OVERRIDE':
        if (!this.rcWarningLogged) {
          this.log('RC_CHANNELS_OVERRIDE 已解码但未映射到控制（本版本无 RC 输入）');
          this.rcWarningLogged = true;
        }
        break;
      default:
        break;
    }
  }

  private handlePeerHeartbeat(systemId: number): void {
    this.log(`对端上线：sysid=${systemId}（${this.remote?.address}:${this.remote?.port}）`);
    if (!this.peerHeartbeatSeen) {
      this.peerHeartbeatSeen = true;
      this.sendHeartbeat();
    }
  }

  private handleSetpoint(message: SetPositionTargetLocalNedMessage): void {
    if (!this.options.session.isArmed) {
      this.log('忽略未 ARM 状态下的位置设定值');
      return;
    }
    if (!this.options.session.setReference(message)) {
      this.log('拒绝位置设定值：坐标系/数值非法或目标位于地面以下');
      return;
    }
    this.log(`位置设定值：(${message.x.toFixed(2)}, ${message.y.toFixed(2)}, ${message.z.toFixed(2)})`);
  }

  private handleCommand(message: CommandLongMessage, systemId: number, componentId: number): void {
    if (message.targetSystem !== 0 && message.targetSystem !== SIM_SYSTEM_ID) return;
    let result: number = MAV_RESULT.ACCEPTED;
    switch (message.command) {
      case MAV_CMD_COMPONENT_ARM_DISARM:
        if (message.param1 > 0.5) {
          if (!this.options.session.arm()) result = MAV_RESULT.FAILED;
        } else {
          this.options.session.disarm();
        }
        break;
      case MAV_CMD_NAV_TAKEOFF:
        if (!this.options.session.takeoff()) result = MAV_RESULT.FAILED;
        break;
      case MAV_CMD_NAV_LAND:
        if (!this.options.session.land()) result = MAV_RESULT.DENIED;
        break;
      case MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN:
        this.options.session.reset();
        break;
      default:
        result = MAV_RESULT.UNSUPPORTED;
        break;
    }
    this.log(`COMMAND_LONG ${message.command} → result=${result}`);
    this.send(commandAckOf(message.command, result, systemId, componentId));
  }

  private handleParameterRequest(message: ParamRequestReadMessage): void {
    const parameter = PARAMETERS.get(message.paramId);
    if (!parameter) return;
    const response: ParamValueMessage = {
      name: 'PARAM_VALUE',
      paramId: message.paramId,
      paramValue: parameter.value,
      paramType: MAV_PARAM_TYPE_REAL32,
      paramCount: PARAMETERS.size,
      paramIndex: parameter.index,
    };
    this.send(response);
  }

  private sendHeartbeat(): void {
    this.send(heartbeatOf(this.options.session));
  }

  private sendTelemetry(): void {
    if (!this.remote || this.options.session.crashed) return;
    const state = this.options.session.state;
    this.send(attitudeOf(state));
    this.send(localPositionOf(state));
    if (this.options.mode === 'b' && this.telemetryTicks % 2 === 0) {
      this.send(globalPositionOf(state, this.datum, this.home));
    }
    this.telemetryTicks += 1;
  }

  private send(message: MavlinkMessage): void {
    if (!this.remote) return;
    const frame = encodeMessage(message, {
      sequence: this.sequence,
      systemId: SIM_SYSTEM_ID,
      componentId: SIM_COMPONENT_ID,
    });
    this.sequence = (this.sequence + 1) & 0xff;
    this.socket.send(Buffer.from(frame), this.remote.port, this.remote.address, (error) => {
      if (error) this.log(`发送失败：${error.message}`);
    });
  }
}

/** 日志中显式列出 GCS 默认 ID，便于与 Wireshark 对照 */
export const GCS_DEFAULT_IDS = { systemId: GCS_SYSTEM_ID, componentId: GCS_COMPONENT_ID } as const;