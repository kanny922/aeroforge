/**
 * 十类 MAVLink 消息的 TypeScript 结构（字段名转 camelCase，语义与 common.xml 一致）。
 * 物理量单位遵循 MAVLink 原始定义：时间 ms、角度 rad、位置 m、速度 m/s、
 * 经纬度 1e-7 deg、高度 mm、电压/参数为各消息自带单位。
 * 载荷字段顺序（线序）在 encode.ts / decode.ts 中按 MAVLink「按类型宽度降序、
 * 同宽保持声明序」规则实现；本文件只管字段与类型。
 */

/** HEARTBEAT(0)：type/autopilot/baseMode/customMode/systemStatus/version */
export interface HeartbeatMessage {
  readonly name: 'HEARTBEAT';
  readonly type: number;
  readonly autopilot: number;
  readonly baseMode: number;
  readonly customMode: number;
  readonly systemStatus: number;
  /** 固定 3（v2） */
  readonly mavlinkVersion: number;
}

/** ATTITUDE(30)：机体系欧拉角与角速率 */
export interface AttitudeMessage {
  readonly name: 'ATTITUDE';
  readonly timeBootMs: number;
  readonly roll: number;
  readonly pitch: number;
  readonly yaw: number;
  readonly rollSpeed: number;
  readonly pitchSpeed: number;
  readonly yawSpeed: number;
}

/** LOCAL_POSITION_NED(32)：局部 NED 位置/速度 */
export interface LocalPositionNedMessage {
  readonly name: 'LOCAL_POSITION_NED';
  readonly timeBootMs: number;
  readonly x: number;
  readonly y: number;
  readonly z: number;
  readonly vx: number;
  readonly vy: number;
  readonly vz: number;
}

/** GLOBAL_POSITION_INT(33)：经纬度 1e-7 deg、高度 mm、速度 cm/s、航向 cdeg */
export interface GlobalPositionIntMessage {
  readonly name: 'GLOBAL_POSITION_INT';
  readonly timeBootMs: number;
  readonly lat: number;
  readonly lon: number;
  readonly alt: number;
  readonly relativeAlt: number;
  readonly vx: number;
  readonly vy: number;
  readonly vz: number;
  readonly hdg: number;
}

/** SET_POSITION_TARGET_LOCAL_NED(84)：位置/速度/加速度/偏航设定值 */
export interface SetPositionTargetLocalNedMessage {
  readonly name: 'SET_POSITION_TARGET_LOCAL_NED';
  readonly timeBootMs: number;
  readonly targetSystem: number;
  readonly targetComponent: number;
  readonly coordinateFrame: number;
  /** 位掩码：bit0-2 位置忽略、bit3-5 速度忽略、bit6-8 加速度忽略、bit10 偏航忽略 */
  readonly typeMask: number;
  readonly x: number;
  readonly y: number;
  readonly z: number;
  readonly vx: number;
  readonly vy: number;
  readonly vz: number;
  readonly afx: number;
  readonly afy: number;
  readonly afz: number;
  readonly yaw: number;
  readonly yawRate: number;
}

/** COMMAND_LONG(76)：长命令（ARM/TAKEOFF/LAND 等） */
export interface CommandLongMessage {
  readonly name: 'COMMAND_LONG';
  readonly targetSystem: number;
  readonly targetComponent: number;
  readonly command: number;
  readonly confirmation: number;
  readonly param1: number;
  readonly param2: number;
  readonly param3: number;
  readonly param4: number;
  readonly param5: number;
  readonly param6: number;
  readonly param7: number;
}

/** COMMAND_ACK(77)：命令确认（含 v2 扩展字段，短负载时缺省 0） */
export interface CommandAckMessage {
  readonly name: 'COMMAND_ACK';
  readonly command: number;
  readonly result: number;
  readonly progress: number;
  readonly resultParam2: number;
  readonly targetSystem: number;
  readonly targetComponent: number;
}

/** PARAM_REQUEST_READ(20)：按名称或索引读取参数，paramIndex=-1 表示按名称 */
export interface ParamRequestReadMessage {
  readonly name: 'PARAM_REQUEST_READ';
  readonly targetSystem: number;
  readonly targetComponent: number;
  /** 最多 16 个 ASCII 字符，NUL 填充 */
  readonly paramId: string;
  readonly paramIndex: number;
}

/** PARAM_VALUE(22)：参数值回传 */
export interface ParamValueMessage {
  readonly name: 'PARAM_VALUE';
  readonly paramId: string;
  readonly paramValue: number;
  readonly paramType: number;
  readonly paramCount: number;
  readonly paramIndex: number;
}

/** RC_CHANNELS_OVERRIDE(70)：遥控通道覆盖，chan9–18 为 v2 扩展字段 */
export interface RcChannelsOverrideMessage {
  readonly name: 'RC_CHANNELS_OVERRIDE';
  readonly targetSystem: number;
  readonly targetComponent: number;
  readonly chan1Raw: number;
  readonly chan2Raw: number;
  readonly chan3Raw: number;
  readonly chan4Raw: number;
  readonly chan5Raw: number;
  readonly chan6Raw: number;
  readonly chan7Raw: number;
  readonly chan8Raw: number;
  readonly chan9Raw?: number;
  readonly chan10Raw?: number;
  readonly chan11Raw?: number;
  readonly chan12Raw?: number;
  readonly chan13Raw?: number;
  readonly chan14Raw?: number;
  readonly chan15Raw?: number;
  readonly chan16Raw?: number;
  readonly chan17Raw?: number;
  readonly chan18Raw?: number;
}

/** 支持的消息联合（name 为判别字段） */
export type MavlinkMessage =
  | HeartbeatMessage
  | AttitudeMessage
  | LocalPositionNedMessage
  | GlobalPositionIntMessage
  | SetPositionTargetLocalNedMessage
  | CommandLongMessage
  | CommandAckMessage
  | ParamRequestReadMessage
  | ParamValueMessage
  | RcChannelsOverrideMessage;

/** 按 name 取消息 ID（编码入口用） */
export function messageIdOf(message: MavlinkMessage): number {
  switch (message.name) {
    case 'HEARTBEAT':
      return 0;
    case 'PARAM_REQUEST_READ':
      return 20;
    case 'PARAM_VALUE':
      return 22;
    case 'ATTITUDE':
      return 30;
    case 'LOCAL_POSITION_NED':
      return 32;
    case 'GLOBAL_POSITION_INT':
      return 33;
    case 'RC_CHANNELS_OVERRIDE':
      return 70;
    case 'COMMAND_LONG':
      return 76;
    case 'COMMAND_ACK':
      return 77;
    case 'SET_POSITION_TARGET_LOCAL_NED':
      return 84;
  }
}