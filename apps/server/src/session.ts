/**
 * 实时仿真会话：Simulation + 400 Hz 传感器/EKF + 200 Hz 物理/级联 PID。
 * 时钟域与 architecture.md §3.2 一致：每个真实时间窗按 SENSOR_TICK 分拍，
 * 奇数拍执行控制与 5ms 物理步；渲染/协议层只读快照，不直接改仿真状态。
 * 飞行状态：disarmed → armed → takeoff/landing → landed；撞地/撞障由
 * Simulation 的 detectContact 冻结，phase=crashed；reset 清空 EKF/控制器重来。
 * ARM 前不推进物理且输出零控制，避免未起桨机体自由落体；DISARM 钳停冻结。
 */

import {
  DEFAULT_WIND_CONFIG,
  FIXED_TIMESTEP,
  Simulation,
  vec3,
  type ControlInput,
  type DynamicsModel,
  type Vec3,
  type WindConfig,
  type World,
} from '@aeroforge/sim-core';
import {
  CascadePidController,
  SENSOR_TICK,
  buildModel,
  buildSensorRig,
  hoverInitialState,
  hoverReference,
  type ReferenceState,
  type SensorRig,
} from '@aeroforge/control';
import { Ekf } from '@aeroforge/estimation';
import { createLevelWorld, missionStartPosition, type LevelSpec } from '@aeroforge/mission';
import type { SetPositionTargetLocalNedMessage } from '@aeroforge/protocol';
import { referenceFromSetpoint } from './reference.js';

export type FlightPhase = 'disarmed' | 'armed' | 'takeoff' | 'landing' | 'landed' | 'crashed';

const ZERO_CONTROL: ControlInput = { thrust: 0, torque: { x: 0, y: 0, z: 0 } };
const TAKEOFF_ALTITUDE_METERS = 3;
const LANDING_ALTITUDE_METERS = 0.15;
const MAX_REAL_DT_SECONDS = 0.1;
const MAX_SENSOR_TICKS_PER_ADVANCE = 40;

function windConfigOf(level: LevelSpec): WindConfig {
  const gust = level.wind.gusts?.[0];
  return {
    ...DEFAULT_WIND_CONFIG,
    meanWind: vec3.vec3(level.wind.mean[0], level.wind.mean[1], level.wind.mean[2]),
    turbulenceIntensity: level.wind.turbulenceSigma,
    ...(gust
      ? {
          gustAmplitude: gust.amplitude,
          gustDuration: gust.duration,
          gustStartTime: gust.t0,
          gustDirection: vec3.normalize(vec3.vec3(gust.direction[0], gust.direction[1], gust.direction[2])),
        }
      : {}),
  };
}

export interface SessionStatus {
  readonly phase: FlightPhase;
  readonly armed: boolean;
  readonly crashed: boolean;
  readonly timeSeconds: number;
  readonly position: Vec3;
  readonly reference: Vec3;
}

export class SimulationSession {
  private readonly seed: number;
  private readonly startPosition: Vec3;
  private readonly world: World;
  private readonly model: DynamicsModel;
  private rig: SensorRig;
  private estimator: Ekf;
  private controller: CascadePidController;
  private simulation: Simulation;
  private reference: ReferenceState;
  private phase: FlightPhase = 'disarmed';
  private armed = false;
  private control: ControlInput = ZERO_CONTROL;
  private sensorTicks = 0;
  private sensorAccumulator = 0;

  constructor(readonly level: LevelSpec, seed = 1) {
    this.seed = seed;
    this.startPosition = missionStartPosition(level, 0);
    this.world = createLevelWorld(level);
    this.model = buildModel(seed, windConfigOf(level));
    this.rig = buildSensorRig(seed, this.model);
    this.estimator = new Ekf({ initialPosition: this.startPosition });
    this.controller = new CascadePidController();
    this.reference = hoverReference(this.startPosition);
    this.simulation = new Simulation({
      model: this.model,
      initialState: { ...hoverInitialState(), position: this.startPosition },
      world: this.world,
      historyCapacity: 400,
    });
  }

  get state() {
    return this.simulation.currentState;
  }

  get referenceState(): ReferenceState {
    return this.reference;
  }

  get flightPhase(): FlightPhase {
    return this.phase;
  }

  get isArmed(): boolean {
    return this.armed;
  }

  get crashed(): boolean {
    return this.simulation.crashed;
  }

  get lastControl(): ControlInput {
    return this.control;
  }

  status(): SessionStatus {
    return {
      phase: this.phase,
      armed: this.armed,
      crashed: this.crashed,
      timeSeconds: this.state.time,
      position: this.state.position,
      reference: this.reference.position,
    };
  }

  /** 按真实时间窗分 400Hz 节拍；窗口过大时封顶，避免死亡螺旋 */
  advance(realDtSeconds: number): void {
    if (!this.armed || this.phase === 'landed' || this.phase === 'crashed') return;
    this.sensorAccumulator += Math.min(Math.max(realDtSeconds, 0), MAX_REAL_DT_SECONDS);
    const ticks = Math.min(
      Math.floor(this.sensorAccumulator / SENSOR_TICK + 1e-9),
      MAX_SENSOR_TICKS_PER_ADVANCE,
    );
    if (ticks === 0) return;
    this.sensorAccumulator -= ticks * SENSOR_TICK;
    for (let tick = 0; tick < ticks; tick++) this.runSensorTick();
    if (this.simulation.crashed) this.markCrashed();
  }

  arm(): boolean {
    if (this.crashed || this.phase === 'landed') return false;
    this.armed = true;
    this.phase = 'armed';
    this.control = ZERO_CONTROL;
    this.controller.reset();
    this.reference = hoverReference(this.state.position);
    this.simulation.setControl(ZERO_CONTROL);
    this.simulation.resume();
    return true;
  }

  disarm(): void {
    this.armed = false;
    this.phase = 'disarmed';
    this.control = ZERO_CONTROL;
    this.simulation.setControl(ZERO_CONTROL);
    this.simulation.pause();
  }

  takeoff(): boolean {
    if (this.crashed || this.phase === 'landed') return false;
    if (!this.armed && !this.arm()) return false;
    this.phase = 'takeoff';
    this.reference = hoverReference({ x: this.state.position.x, y: this.state.position.y, z: -TAKEOFF_ALTITUDE_METERS });
    return true;
  }

  land(): boolean {
    if (!this.armed || this.crashed) return false;
    this.phase = 'landing';
    this.reference = hoverReference({
      x: this.state.position.x,
      y: this.state.position.y,
      z: -LANDING_ALTITUDE_METERS,
    });
    return true;
  }

  setReference(message: SetPositionTargetLocalNedMessage): boolean {
    const reference = referenceFromSetpoint(message, this.state.position, this.startPosition);
    if (reference === null) return false;
    this.reference = reference;
    if (this.armed && (this.phase === 'takeoff' || this.phase === 'landing')) this.phase = 'armed';
    return true;
  }

  /** reset 消息 / CLI reset：恢复初始状态并重建传感器与估计器 */
  reset(): void {
    this.simulation.reset();
    this.simulation.setControl(ZERO_CONTROL);
    this.simulation.pause();
    this.rig = buildSensorRig(this.seed, this.model);
    this.estimator = new Ekf({ initialPosition: this.startPosition });
    this.controller = new CascadePidController();
    this.reference = hoverReference(this.startPosition);
    this.phase = 'disarmed';
    this.armed = false;
    this.control = ZERO_CONTROL;
    this.sensorTicks = 0;
    this.sensorAccumulator = 0;
  }

  private runSensorTick(): void {
    const time = this.sensorTicks * SENSOR_TICK;
    this.sensorTicks += 1;
    this.updateEstimate(time);
    if (this.sensorTicks % 2 === 1) this.advancePhysics();
  }

  private updateEstimate(time: number): void {
    const state = this.state;
    const imu = this.rig.imu.sample(state, time);
    if (imu) this.estimator.predict(imu, SENSOR_TICK);
    const magnetometer = this.rig.magnetometer.sample(state, time);
    if (magnetometer) this.estimator.updateMagnetometer(magnetometer.field);
    const barometer = this.rig.barometer.sample(state, time);
    if (barometer) this.estimator.updateBarometer(barometer.altitude);
    const gps = this.rig.gps.sample(state, time);
    if (gps?.fix) {
      this.estimator.updateGps(gps.position);
      this.estimator.updateGpsVelocity(gps.velocity);
    }
  }

  private advancePhysics(): void {
    if (!this.armed || this.simulation.crashed) return;
    this.control = this.controller.update(this.estimator.estimate, this.reference, FIXED_TIMESTEP);
    this.estimator.updateExpectedAcceleration(this.controller.lastCommandedAcceleration);
    this.simulation.setControl(this.control);
    this.simulation.advance(FIXED_TIMESTEP);
    this.updateLandingPhase();
  }

  private updateLandingPhase(): void {
    const state = this.state;
    if (this.phase === 'takeoff' && Math.abs(state.position.z + TAKEOFF_ALTITUDE_METERS) < 0.15 && Math.abs(state.velocity.z) < 0.35) {
      this.phase = 'armed';
    } else if (this.phase === 'landing' && state.position.z > -0.22 && state.velocity.z > -0.35) {
      this.disarm();
      this.phase = 'landed';
    }
  }

  private markCrashed(): void {
    this.armed = false;
    this.phase = 'crashed';
    this.control = ZERO_CONTROL;
    this.simulation.setControl(ZERO_CONTROL);
    this.simulation.pause();
  }
}