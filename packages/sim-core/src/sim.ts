/**
 * 仿真编排器：固定 5ms 步长累加器 + 时间缩放 + 暂停 + 单步 + 历史环形缓冲
 * + 触地/撞障炸机判定（注入 World 后启用，命中即钳停冻结）。
 * 宪法第 4 条：物理步长恒为 FIXED_TIMESTEP，与渲染帧率解耦；
 * advance(realDt) 只决定"推进多少物理步"，不改变步长本身。
 * 确定性：相同（初始状态、控制序列、advance 调用序列、seed）⇒ 逐位相同轨迹。
 * 编排器自身可变（累加器/暂停标志/炸机标志），但 SimState 始终不可变、逐步替换。
 */

import { FIXED_TIMESTEP, TIME_SCALE_MAX, TIME_SCALE_MIN } from './constants.js';
import { detectContact, type ContactEvent } from './contact.js';
import { step } from './integrator.js';
import { ZERO_VEC3 } from './math/vec3.js';
import type { World } from './world.js';
import type { ControlInput, DynamicsModel, SimState } from './types.js';

/** 单次 advance 最多推进的物理步数（防死亡螺旋：1s 仿真时间封顶） */
export const MAX_STEPS_PER_ADVANCE = 200;

export interface SimulationOptions {
  readonly model: DynamicsModel;
  readonly initialState: SimState;
  /** 历史环形缓冲容量（含初始状态），默认 240 */
  readonly historyCapacity?: number;
  /** 世界几何（障碍 + 地面）；缺省即不做触地检测（炸机判定关闭） */
  readonly world?: World;
}

export class Simulation {
  private state: SimState;
  private readonly initialState: SimState;
  private readonly model: DynamicsModel;
  private readonly world: World | null;
  private control: ControlInput = { thrust: 0, torque: { x: 0, y: 0, z: 0 } };
  private accumulator = 0;
  private paused = false;
  private timeScale = 1;
  private crashState = false;
  private crashEvent: ContactEvent | null = null;
  private readonly history: SimState[];
  private readonly historyCapacity: number;
  private historyStart = 0;
  private historyCount = 0;

  constructor(options: SimulationOptions) {
    this.model = options.model;
    this.state = options.initialState;
    this.initialState = options.initialState;
    this.world = options.world ?? null;
    this.historyCapacity = Math.max(1, options.historyCapacity ?? 240);
    this.history = new Array<SimState>(this.historyCapacity);
    this.pushHistory(this.state);
  }

  get currentState(): SimState {
    return this.state;
  }

  get isPaused(): boolean {
    return this.paused;
  }

  /** 是否已炸机（命中接触后为 true，此后 advance 冻结） */
  get crashed(): boolean {
    return this.crashState;
  }

  /** 炸机详情（接触时刻/接触点/撞击速度/成因）；未炸机为 null */
  get crashInfo(): ContactEvent | null {
    return this.crashEvent;
  }

  get scale(): number {
    return this.timeScale;
  }

  setControl(control: ControlInput): void {
    this.control = control;
  }

  /** 时间缩放，钳制到 [TIME_SCALE_MIN, TIME_SCALE_MAX] */
  setTimeScale(scale: number): void {
    this.timeScale = Math.min(TIME_SCALE_MAX, Math.max(TIME_SCALE_MIN, scale));
  }

  pause(): void {
    this.paused = true;
  }

  resume(): void {
    this.paused = false;
  }

  /** 单步：推进一个固定物理步（暂停时也生效，炸机后失效），返回新状态 */
  stepOnce(): SimState {
    if (this.crashState) return this.state;
    this.state = step(this.state, this.control, FIXED_TIMESTEP, this.model);
    const contact = this.world ? detectContact(this.state, this.world) : null;
    if (contact) this.applyCrash(contact);
    this.pushHistory(this.state);
    return this.state;
  }

  /** 按真实经过时间推进（含时间缩放）；返回本次执行的物理步数，炸机后恒为 0 */
  advance(realDtSeconds: number): number {
    if (this.paused || this.crashState) return 0;
    this.accumulator += realDtSeconds * this.timeScale;
    let steps = 0;
    // ε 容差吸收浮点累加误差，避免整步数边界丢步
    while (this.accumulator >= FIXED_TIMESTEP - 1e-9 && steps < MAX_STEPS_PER_ADVANCE) {
      this.stepOnce();
      this.accumulator -= FIXED_TIMESTEP;
      steps++;
    }
    if (steps === MAX_STEPS_PER_ADVANCE) this.accumulator = 0;
    return steps;
  }

  /**
   * 复位：恢复 initialState，清炸机标志与详情、累加器、历史（时间缩放/控制保留）。
   * 炸机是不可逆事件，只能经 reset 重新起飞。
   */
  reset(): void {
    this.state = this.initialState;
    this.crashState = false;
    this.crashEvent = null;
    this.accumulator = 0;
    this.historyStart = 0;
    this.historyCount = 0;
    this.pushHistory(this.state);
  }

  /** 钳停：位置钉到接触点、速度与角速率归零、桨停（机体姿态保留撞击瞬间） */
  private applyCrash(contact: ContactEvent): void {
    this.state = {
      ...this.state,
      position: contact.position,
      velocity: ZERO_VEC3,
      angularVelocity: ZERO_VEC3,
      rotorSpeeds: [0, 0, 0, 0],
    };
    this.crashState = true;
    this.crashEvent = contact;
    this.accumulator = 0;
  }

  /** 历史状态（时间升序，最多 historyCapacity 个，末位即当前状态） */  getHistory(): readonly SimState[] {
    const result: SimState[] = [];
    for (let i = 0; i < this.historyCount; i++) {
      result.push(this.history[(this.historyStart + i) % this.historyCapacity]!);
    }
    return result;
  }

  private pushHistory(state: SimState): void {
    if (this.historyCount < this.historyCapacity) {
      this.history[(this.historyStart + this.historyCount) % this.historyCapacity] = state;
      this.historyCount++;
    } else {
      this.history[this.historyStart] = state;
      this.historyStart = (this.historyStart + 1) % this.historyCapacity;
    }
  }
}