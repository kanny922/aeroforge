/**
 * 传感器基类：统一接口 sample(trueState, t) => measurement | null。
 * 职责：频率调度（内部按各自频率降采样）、enable/disable 开关、
 * 故障注入（丢包率 / 卡死 / 漂移突变）。噪声与随机故障全部走注入 Prng
 * （宪法第 3 条：同 seed + 同调用序列 ⇒ 逐位可复现）。
 * 返回 null 的三种情形：未到采样时刻、禁用、丢包。
 * 卡死（stuck）：冻结输出为最后一次有效测量（仿真传感器死值故障）。
 * 漂移突变：injectDriftJump(magnitude) 由子类落到各自偏置状态上。
 */

import type { Prng, SimState } from '@aeroforge/sim-core';

/** 调度边界容差，s（吸收浮点累加误差） */
const SCHEDULE_EPSILON = 1e-9;

export abstract class Sensor<TMeasurement> {
  private enabled = true;
  private packetLossRate = 0;
  private stuck = false;
  private nextSampleTime: number;
  private lastMeasurement: TMeasurement | null = null;

  protected constructor(
    protected readonly prng: Prng,
    readonly frequencyHz: number,
    startTime = 0,
  ) {
    this.nextSampleTime = startTime;
  }

  setEnabled(enabled: boolean): void {
    this.enabled = enabled;
  }

  get isEnabled(): boolean {
    return this.enabled;
  }

  /** 丢包率 ∈ [0,1]；每个到期采样时刻独立 Bernoulli 丢弃 */
  setPacketLossRate(rate: number): void {
    this.packetLossRate = Math.min(1, Math.max(0, rate));
  }

  /** 卡死开关：输出冻结为最后一次有效测量 */
  setStuck(stuck: boolean): void {
    this.stuck = stuck;
  }

  /** 漂移突变注入：幅值含义由子类定义（落到偏置/慢变状态） */
  injectDriftJump(magnitude: number): void {
    this.applyDriftJump(magnitude);
  }

  protected applyDriftJump(_magnitude: number): void {}

  sample(trueState: SimState, t: number): TMeasurement | null {
    if (!this.enabled) return null;
    if (t + SCHEDULE_EPSILON < this.nextSampleTime) return null;
    const period = 1 / this.frequencyHz;
    while (this.nextSampleTime <= t + SCHEDULE_EPSILON) this.nextSampleTime += period;
    if (this.packetLossRate > 0 && this.prng.next() < this.packetLossRate) return null;
    if (this.stuck && this.lastMeasurement !== null) return this.lastMeasurement;
    const measurement = this.measure(trueState, t);
    this.lastMeasurement = measurement;
    return measurement;
  }

  /** 子类实现：由真值生成含噪声测量（只在此处消费 Prng） */
  protected abstract measure(trueState: SimState, t: number): TMeasurement;
}