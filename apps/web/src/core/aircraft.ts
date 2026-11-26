/**
 * 单机闭环实例（物理 Worker 内，400 Hz 传感器节拍 × 200 Hz 物理步）。
 * 时钟域与调用顺序同 acceptance-harness.runClosedLoop（architecture §3.2）：
 *   setTruth → IMU → 磁力计 → 气压计 → GPS（每节拍）；
 *   奇数节拍推 5ms 物理步：参考 → 控制器读估计 → updateExpectedAcceleration → step。
 * Ekf 与 TruthEstimator 并行维护：估计器切换只改读取路径，无需重建/再收敛。
 * 手动接管：ManualController（rate 模式 + 垂直速度环）替换自动控制器读估计。
 */

import {
  DEFAULT_WIND_CONFIG,
  FIXED_TIMESTEP,
  detectContact,
  step,
  vec3,
  type ContactEvent,
  type ControlInput,
  type DynamicsModel,
  type SimState,
  type Vec3,
  type World,
} from '@aeroforge/sim-core';
import { Ekf, TruthEstimator } from '@aeroforge/estimation';
import {
  buildModel,
  buildSensorRig,
  CascadePidController,
  hoverInitialState,
  ManualController,
  Se3Controller,
  SENSOR_TICK,
  type ManualCommand,
  type ReferenceState,
  type SensorRig,
  type VehicleState,
} from '@aeroforge/control';
import type { AircraftSnapshot, ControllerKind, EstimatorKind } from './protocol.js';

export interface AircraftLoopOptions {
  readonly id: number;
  readonly seed: number;
  readonly controller: ControllerKind;
  readonly estimator: EstimatorKind;
  readonly windMean: Vec3;
  /** 世界几何（触地/撞障判定）；缺省即不检测炸机 */
  readonly world?: World;
  /** 初始位置（编队网格槽位）；缺省用悬停原点，若与参考起点不一致会使机体大角度追赶并掉高 */
  readonly initialPosition?: Vec3;
  /** 参考生成器（循环航线或悬停点），Worker 按编队偏移构造 */
  readonly referenceOf: (time: number) => ReferenceState;
}

export class AircraftLoop {
  readonly id: number;
  private tickCount = 0;
  private state: SimState;
  private control: ControlInput = { thrust: 0, torque: vec3.ZERO_VEC3 };
  private reference: ReferenceState;
  private readonly model: DynamicsModel;
  private readonly rig: SensorRig;
  private readonly world: World | null;
  private readonly ekf: Ekf;
  private readonly truth: TruthEstimator;
  private readonly pidController: CascadePidController;
  private readonly se3Controller: Se3Controller;
  readonly manualController: ManualController;
  private readonly referenceOf: (time: number) => ReferenceState;
  private controllerKind: ControllerKind;
  private estimatorKind: EstimatorKind;
  private mode: 'auto' | 'manual' = 'auto';
  private gpsEnabled = true;
  private barometerEnabled = true;
  private magnetometerEnabled = true;
  private crash: ContactEvent | null = null;

  constructor(options: AircraftLoopOptions) {
    this.id = options.id;
    this.controllerKind = options.controller;
    this.estimatorKind = options.estimator;
    this.referenceOf = options.referenceOf;
    this.world = options.world ?? null;
    this.state = options.initialPosition
      ? { ...hoverInitialState(), position: options.initialPosition }
      : hoverInitialState();
    this.reference = options.referenceOf(0);
    this.model = buildModel(options.seed, {
      ...DEFAULT_WIND_CONFIG,
      meanWind: options.windMean,
    });
    this.rig = buildSensorRig(options.seed, this.model);
    this.ekf = new Ekf({ initialPosition: this.state.position });
    this.truth = new TruthEstimator();
    this.pidController = new CascadePidController();
    this.se3Controller = new Se3Controller();
    this.manualController = new ManualController();
  }

  /** 当前仿真时间，s */
  get time(): number {
    return this.tickCount * SENSOR_TICK;
  }

  /** 控制器读取的估计状态（Ekf 或真值旁路，按 estimatorKind） */
  private get estimate(): VehicleState {
    return this.estimatorKind === 'ekf' ? this.ekf.estimate : this.truth.estimate;
  }

  /** 推进一个传感器节拍（1/400 s；奇数节拍含物理步）；炸机后机体冻结但随编队时钟走时 */
  tick(): void {
    if (this.crash !== null) {
      this.tickCount++;
      return;
    }
    const time = this.time;
    this.truth.setTruth(this.state);
    const imu = this.rig.imu.sample(this.state, time);
    if (imu) this.ekf.predict(imu, SENSOR_TICK);
    if (this.magnetometerEnabled) {
      const magnetometer = this.rig.magnetometer.sample(this.state, time);
      if (magnetometer) this.ekf.updateMagnetometer(magnetometer.field);
    }
    if (this.barometerEnabled) {
      const barometer = this.rig.barometer.sample(this.state, time);
      if (barometer) this.ekf.updateBarometer(barometer.altitude);
    }
    if (this.gpsEnabled) {
      const gps = this.rig.gps.sample(this.state, time);
      if (gps && gps.fix) {
        this.ekf.updateGps(gps.position);
        this.ekf.updateGpsVelocity(gps.velocity);
      }
    }
    if (this.tickCount % 2 === 1) {
      this.reference = this.referenceOf(time);
      const active = this.mode === 'manual' ? this.manualController : this.activeAutoController;
      this.control = active.update(this.estimate, this.reference, FIXED_TIMESTEP);
      this.ekf.updateExpectedAcceleration(active.lastCommandedAcceleration);
      this.state = step(this.state, this.control, FIXED_TIMESTEP, this.model);
      const contact = this.world ? detectContact(this.state, this.world) : null;
      if (contact) this.applyCrash(contact);
    }
    this.tickCount++;
  }

  /** 炸机钳停：位置钉到接触点、速度/角速率归零、桨停（姿态保留撞击瞬间） */
  private applyCrash(contact: ContactEvent): void {
    this.state = {
      ...this.state,
      position: contact.position,
      velocity: vec3.ZERO_VEC3,
      angularVelocity: vec3.ZERO_VEC3,
      rotorSpeeds: [0, 0, 0, 0],
    };
    this.crash = contact;
  }

  /** 是否已炸机（触地/撞障） */
  get crashed(): boolean {
    return this.crash !== null;
  }

  /** 炸机详情（接触时刻/接触点/撞击速度/成因）；未炸机为 null */
  get crashInfo(): ContactEvent | null {
    return this.crash;
  }

  private get activeAutoController(): CascadePidController | Se3Controller {
    return this.controllerKind === 'pid' ? this.pidController : this.se3Controller;
  }

  /** 领机完整真值（相机 Worker 直连采样输入，结构化克隆传值） */
  cameraState(): SimState {
    return this.state;
  }

  /** 输出快照（真值 + 估计双通道，渲染插值用） */
  snapshot(): AircraftSnapshot {
    const estimate = this.estimate;
    return {
      id: this.id,
      time: this.time,
      mode: this.mode,
      truth: {
        position: this.state.position,
        attitude: this.state.attitude,
        velocity: this.state.velocity,
      },
      estimate: {
        position: estimate.position,
        attitude: estimate.attitude,
        velocity: estimate.velocity,
      },
      referencePosition: this.reference.position,
      rotorSpeeds: this.state.rotorSpeeds,
      batteryVoltage: this.state.battery.terminalVoltage,
      batteryCharge: this.state.battery.stateOfCharge,
      covarianceTrace: this.estimatorKind === 'ekf' ? this.ekf.estimate.covarianceTrace : 0,
      crashed: this.crash !== null,
      impactSpeed: this.crash?.impactSpeed ?? 0,
    };
  }

  /** 切换自动控制器（清积分状态防 wind-up） */
  setControllerKind(kind: ControllerKind): void {
    this.controllerKind = kind;
    this.activeAutoController.reset();
  }

  /** 切换估计器读取路径（Ekf 一直在后台维护，切换无再收敛代价） */
  setEstimatorKind(kind: EstimatorKind): void {
    this.estimatorKind = kind;
  }

  /** 手动接管（command=null 切回自动；切回时清自动控制器积分但保留启动渐变进度） */
  setManual(command: ManualCommand | null): void {
    if (command) {
      this.mode = 'manual';
      this.manualController.setCommand(command);
    } else if (this.mode === 'manual') {
      this.mode = 'auto';
      const auto = this.activeAutoController;
      if (auto.resumeTracking) auto.resumeTracking();
      else auto.reset();
    }
  }

  /** 传感器开关（故障注入演示；关闭即停止对应 EKF 更新） */
  setSensorEnabled(sensor: 'gps' | 'barometer' | 'magnetometer', enabled: boolean): void {
    if (sensor === 'gps') this.gpsEnabled = enabled;
    else if (sensor === 'barometer') this.barometerEnabled = enabled;
    else this.magnetometerEnabled = enabled;
  }

  /** 风场热更新（DynamicsModel.setWindConfig patch） */
  setWind(meanWind: Vec3): void {
    this.model.setWindConfig?.({ meanWind });
  }
}
