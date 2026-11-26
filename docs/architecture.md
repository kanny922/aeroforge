# 翼境 AeroForge · 架构设计（architecture.md）

> 对应 spec.md v0.2 ｜ 所有签名与成本数字取自当前代码实测，非设计意图
> 约束来源：[.qoder/rules/aeroforge.md](../.qoder/rules/aeroforge.md)

---

## 1. 设计原则

| # | 原则 | 落地手段 | 违反后果 |
|---|---|---|---|
| 1 | **内核零依赖、纯函数、确定性** | `packages/sim-core` 不 import 任何第三方包；随机源全部注入 `Prng`；不读时钟、不做 I/O | 无法做回归测试、无法当 RL 训练环境 |
| 2 | **坐标系单一** | 全链路 NED + SI + 弧度；四元数 (w,x,y,z) 表示 body→NED | 符号错误会散落到上百个文件 |
| 3 | **渲染只读** | 渲染层只消费状态快照并插值，绝不写回仿真状态 | 演示与评测结果不一致 |
| 4 | **物理与帧率解耦** | 物理固定 5 ms 步长，由累加器驱动；渲染帧率任意 | 掉帧改变物理结果，确定性破坏 |
| 5 | **接口先行** | 未实现的包只声明 `interface`，不留假实现 | 骨架期误把占位当功能 |

**显式例外**：`Simulation` 类（`sim-core/sim.ts`）是可变的编排器（累加器、暂停标志、历史环形缓冲），
但它持有的 `SimState` 始终不可变、逐步整体替换。原则 1 约束的是**状态与模型函数**，不是编排器外壳。

---

## 2. 模块依赖图

```mermaid
graph TD
  SC["sim-core<br/>零依赖 · 纯函数"]
  SE["sensors<br/>传感器 + 故障注入"]
  ES["estimation<br/>MEKF + 真值旁路"]
  CT["control<br/>三控制器 + 闭环验收"]
  PL["planning<br/>A*/RRT*/VO/min-snap"]
  PR["protocol<br/>（骨架）"]
  MI["mission<br/>（骨架）"]
  AD["adapters<br/>（骨架）NED↔ENU"]
  WEB["apps/web<br/>（骨架）渲染只读"]

  SE --> SC
  ES --> SC
  ES --> SE
  CT --> SC
  CT --> SE
  CT --> ES
  CT --> PL
  PL --> SC
  PR --> SC
  MI --> SC
  AD --> SC
  WEB --> SC
  WEB --> ES
  WEB --> SE

  SC -.->|World / raycast| SE
  SC -.->|SimState| ES
```

**依赖方向严格单向**：`sim-core` 不知道任何人存在。sensors 依赖内核的世界与状态类型，
estimation 依赖 sensors 的测量类型，control 依赖 sim-core 类型 + sensors/estimation 接口
（控制器读 `EkfEstimate`）+ planning 参考轨迹。**没有任何反向依赖，也没有循环。**

构建期验证：`tsc -b` 走 project references，若出现反向 import 会因引用缺失而编译失败。

---

## 3. 时钟域与数据流

这是全系统最容易出错的部位，**频率不对齐会静默产生错结果**（不是崩溃，是数字变错）。

### 3.1 时钟域表

| 域 | 频率 | 周期 | 负责者 | 实测单次成本 |
|---|---|---|---|---|
| 物理积分 | **200 Hz** | 5 ms | `sim-core · Simulation.advance` | **≈1.4 µs / 架**（0.9–1.8，CPU 变频） |
| IMU + EKF 预测 | **400 Hz** | 2.5 ms | `sensors · Imu` / `estimation · Ekf` | ~5 µs（含 15 维协方差） |
| 磁力计 | 100 Hz | 10 ms | `Magnetometer` | < 0.1 µs |
| 气压计 | 50 Hz | 20 ms | `Barometer` | < 0.1 µs |
| GPS | 5 Hz | 200 ms | `Gps` | < 1 µs（含天顶射线） |
| LiDAR | 10 Hz | 100 ms | `Lidar` | **0.19 ms** |
| 相机 | 30 Hz | 33 ms | `Camera` | **30.5 ms ⚠️** |
| 光流 | 30 Hz | 33 ms | `OpticalFlow` | < 0.1 µs |
| 渲染 | 60 Hz | 16.7 ms | `apps/web` | 待实现（预算 16.7 ms） |

### 3.2 标准推进循环（正确写法）

```ts
// 传感器 400Hz / 物理 200Hz：每 2 次迭代推进 1 步物理
const TICK = 1 / 400;              // 传感器与 EKF 的 tick
for (let i = 0; ; i++) {
  const t = i * TICK;
  const imu = rig.imu.sample(state, t);
  if (imu) ekf.predict(imu, TICK);           // ← dt 必须与 tick 一致
  const mag = rig.magnetometer.sample(state, t); if (mag) ekf.updateMagnetometer(mag.field);
  const baro = rig.barometer.sample(state, t);   if (baro) ekf.updateBarometer(baro.altitude);
  const gps = rig.gps.sample(state, t);
  if (gps?.fix) {
    ekf.updateGps(gps.position);             // 位置（5Hz）
    ekf.updateGpsVelocity(gps.velocity);     // 多普勒速度（5Hz，阻断倾角→重力误减正反馈）
  }

  if (i % 2 === 1) {
    const estimate = ekf.estimate;
    ctrl = controller.update(estimate, reference, FIXED_TIMESTEP);   // 控制器读估计，不读真值
    ekf.updateExpectedAcceleration(controller.lastCommandedAcceleration);  // 外部加速度补偿
    state = step(state, ctrl, FIXED_TIMESTEP, model);                // 物理 200Hz
  }
}
```

**反例（错误写法，会导致 EKF「发散」）**：

```ts
for (let i = 0; ; i++) {
  const imu = rig.imu.sample(state, i / 400);   // 传感器按 400Hz 打时间戳
  ekf.predict(imu, 1 / 400);
  state = step(state, ctrl, 1 / 200, model);    // 物理却每迭代推 5ms
}
// → 传感器看到的是"时间流速只有实际一半"的轨迹，表现为滤波滞后、位置误差涨到十几米
```

> 这不是理论风险。`docs/benchmark.md` §5.2 的验证过程中实际踩到过：先是误判成
> 「滤波器过度自信 / 协方差塌缩」，修正时间对齐后姿态误差从「发散」变为 0.544°。

### 3.3 数据流（单架闭环）

```
       ┌────────────────────────────────────────────────────┐
       │  真值 SimState                                      │
       │  p, v, q, ω, rotorSpeeds, battery, wind             │
       └───────┬────────────────────────────────────────────┘
               │ 只读喂给传感器（真值不进估计器）
   ┌───────────▼───────────┐
   │ sensors · sample()     │  IMU 400Hz / GPS 5Hz / 气压 50Hz / 磁 100Hz / 相机 30Hz
   └───────────┬───────────┘
               │ 含噪测量
   ┌───────────▼───────────┐
   │ estimation · Ekf       │  15 维误差状态 [δp δv δθ δba δbg]
   │  predict(imu) + update │  GPS→p+v(多普勒), 气压→z, 磁→三维矢量, 加速度计重力参考
   │  + 外部加速度补偿      │  updateExpectedAcceleration(控制器指令净加速度)
   └───────────┬───────────┘
               │ EkfEstimate（位置/速度/姿态/零偏/协方差迹）
   ┌───────────▼───────────┐
   │ control · Controller   │  串级 PID / SE3 几何 / LQR → ControlInput { thrust, torque }
   │ （读估计，不读真值）    │  并回喂 lastCommandedAcceleration 给 EKF
   └───────────┬───────────┘
               │
   ┌───────────▼───────────┐
   │ sim-core · quadrotor   │  rotorSpeedCommands → advanceMotors → thrustsFromRotorSpeeds
   │ + integrator.step      │  RK4 平动 / 子步中点姿态（二阶，n=4）
   └───────────┬───────────┘
               │ 新 SimState
   ┌───────────▼───────────┐
   │ apps/web（骨架）        │  每帧读最新快照 + slerp/线性插值
   └───────────────────────┘
```

**关键分界**：`ControlInput` 是「总推力 + 三轴力矩」抽象，**不是**四个转速。
混控（分配/去饱和）在 `sim-core/quadrotor.ts` 内部完成，控制器不需要知道电机布局。
这条边界让「换机型只改 constants + 混控矩阵」成为可能。

---

## 4. 各包职责与 API 签名

### 4.1 `sim-core` —— 物理内核（零依赖）

对外导出按命名空间组织，避免符号冲突：

```ts
export * as vec3 from './math/vec3.js';
export * as mat3 from './math/mat3.js';
export * as quat from './math/quat.js';
```

**类型契约**（`types.ts`）

```ts
interface SimState {
  time: number;
  position: Vec3;                    // NED, m
  velocity: Vec3;                    // NED, m/s
  attitude: Quaternion;              // body→NED, (w,x,y,z)
  angularVelocity: Vec3;             // body, rad/s
  rotorSpeeds: readonly [number, number, number, number];  // PX4 Quad-X M1..M4, rad/s
  battery: BatteryState;             // SoC / 端电压 / 电流 / 低压保护标志
  wind: WindState;                   // Dryden 三轴滤波状态 + 阵风
}

interface ControlInput { thrust: number; torque: Vec3 }   // N, N·m（机体系）

interface DynamicsModel {
  acceleration(state, control): Vec3;            // NED，含重力
  angularAcceleration(state, control): Vec3;     // body
  updateInternal(state, control, dt): InternalState;  // 电机/电池/风场
}
```

`DynamicsModel` 是唯一的机型扩展点：积分器不感知具体是四旋翼还是别的。

**积分器**（`integrator.ts`）

```ts
integrateTranslation(p, v, dt, accelerationAt: (p, v) => Vec3): TranslationResult      // RK4
integrateAttitude(q, ω, dt, time, angularAccelerationAt: (ω, t) => Vec3): AttitudeResult // 子步中点法（二阶，n=4）
step(state, control, dt, model): SimState                                              // 纯函数
```

`integrateAttitude` 在每个 5 ms 步内拆 `ATTITUDE_SUBSTEPS = 4` 个子步：
子步内用显式中点法（$\tilde\omega = \omega + \frac{h_s}{2}\alpha(\omega, t_{mid})$，
$\omega \leftarrow \omega + h_s\,\alpha(\tilde\omega, t_{mid})$，$q$ 用 $\tilde\omega$ 积分并归一化），
$\alpha$ 随子步内 $\omega$ 与时刻重算（陀螺项 $\omega\times J\omega$ 不冻结），整体二阶收敛。
`step` 的运算次序固定（RK4 平动 → 姿态 → updateInternal），以保证逐位确定性。

**四旋翼模型**（`quadrotor.ts`）

```ts
allocateThrusts(control): RotorTuple        // A⁻¹：控制量 → 四电机推力
mixThrusts(thrusts): ControlInput           // A ：四电机推力 → 控制量
desaturate(control, maxThrust): RotorTuple  // 优先保 roll/pitch，再 yaw，最后总推力
rotorSpeedCommands(control, maxSpeed): RotorTuple
advanceMotors(speeds, commands, dt): RotorTuple   // 一阶惯性精确离散化 e^(-dt/τ)
thrustsFromRotorSpeeds(speeds): RotorTuple        // k_T·ω²
aerodynamicDrag(state, meanWind, rho): Vec3       // 机身各向同性 + 桨盘轴向
createQuadrotorModel(options): DynamicsModel
```

**编排器**（`sim.ts`）

```ts
class Simulation {
  constructor(options: { model; initialState; historyCapacity? })
  get currentState(): SimState
  setControl(control): void
  setTimeScale(scale): void          // 钳制 [0.1, 4]
  pause() / resume(): void
  stepOnce(): SimState               // 暂停时也可用（单步调试）
  advance(realDtSeconds: number): number   // 返回实际推进的物理步数
  getHistory(): readonly SimState[]  // 环形缓冲，时间升序
}
```

`MAX_STEPS_PER_ADVANCE = 200` 防死亡螺旋（单次 advance 最多推 1 s 仿真时间）。

**其他**：`wind.ts`（Dryden + 1−cos 阵风）、`battery.ts`（OCV-DoD + 内阻 + 动量理论功率）、
`world.ts`（AABB + slab 射线求交 + 地面高度）、`prng.ts`（mulberry32 + Box-Muller）。

### 4.2 `sensors` —— 传感器与故障注入

统一基类（`sensor.ts`）：

```ts
abstract class Sensor<T> {
  constructor(prng: Prng, frequencyHz: number, startTime = 0)
  sample(trueState: SimState, t: number): T | null   // null = 未到时刻 / 禁用 / 丢包
  setEnabled(b): void;  get isEnabled(): boolean
  setPacketLossRate(rate): void      // 每到期时刻独立 Bernoulli
  setStuck(b): void                  // 冻结为最后一次有效测量
  injectDriftJump(magnitude: number): void
  protected abstract measure(trueState, t): T        // 唯一消费 Prng 的地方
}
```

各传感器构造参数：

| 类 | 关键构造参数 | 测量类型 |
|---|---|---|
| `Imu` | `accelerationOf: (state) => Vec3`（真值加速度回调，由编排器注入） | `{ accelerometer: Vec3, gyroscope: Vec3 }` |
| `Magnetometer` | `referenceField? / hardIron? / softIron? / mountingRotation?` | `{ field: Vec3 }` µT |
| `Barometer` | `temperatureDriftRate?` | `{ altitude: number }` m |
| `Gps` | `world?`（天顶射线判遮挡） | `{ fix: boolean, position: Vec3 }` |
| `OpticalFlow` | `world`, `hasTexture?: (x,y) => boolean` | `{ angularRate, quality, altitude }` |
| `Lidar` | `world` | `{ ranges: Float64Array(720), angleIncrement, maxRange }` |
| `Camera` | `world`, `width? / height?` | `{ rgb, depth, semantic }` |

**设计要点**：`Imu` 的加速度来自 `accelerationOf` 回调而不是对速度差分——
这样比力含全部非重力外力（推力 + 阻力），与真实加速度计一致，且不受数值微分噪声污染。

### 4.3 `estimation` —— MEKF

```ts
interface StateEstimator {
  predict(imu: ImuMeasurement, dt: number): void
  updateGps(position: Vec3): void
  updateGpsVelocity(velocity: Vec3): void
  updateBarometer(altitude: number): void
  updateMagnetometer(fieldBody: Vec3): void
  updateExpectedAcceleration(acceleration: Vec3): void
  readonly estimate: EkfEstimate
}

interface EkfEstimate {
  position, velocity, attitude, angularVelocity,
  accelerometerBias, gyroscopeBias: ...
  covarianceTrace: number           // 全协方差迹（前端不确定度球）
  positionCovarianceTrace: number   // 位置子块迹, m²
  attitudeCovarianceTrace: number   // 姿态误差子块迹, rad²
  velocityCovarianceTrace: number   // 速度子块迹, m²/s²
}

class Ekf implements StateEstimator { constructor(options: EkfOptions) }
class TruthEstimator implements StateEstimator { setTruth(state): void }   // 旁路开关
```

**两个实现共用同一接口**，因此「真值 vs EKF」对照只需换对象，前端不用改分支。

内部结构：名义状态 16 维 `[p, v, q, ba, bg]`，误差状态 15 维 `[δp, δv, δθ, δba, δbg]`，
F 与 Q 为解析构造（`ekf-jacobians.ts`），更新全部为**标量序贯更新**（免矩阵求逆）。

**两个闭环关键接口**（无它们闭环会失稳，实测根因见各 JSDoc）：

- `updateGpsVelocity`：GPS 多普勒速度更新（5 Hz，σ_xy=0.1/σ_z=0.2 m/s）。直接观测速度，
  阻断「倾角误差 → 重力误减 → 速度积分偏差 → 控制器错误指令」的正反馈
  （位置-only 时该偏差只能被 5 Hz σ0.5m 位置更新间接约束，闭环实测速度估计误差
  可达 1.6 m/s，位置失稳至 7 m 极限环）。
- `updateExpectedAcceleration`：控制器指令净加速度（NED，不含重力）。重力参考融合
  把残差退化为 Rᵀ(a_true − a_cmd)，消除机动段「倾角-加速度」歧义（无补偿时倾角以
  a/g≈8.8° 为平衡点被拉偏）。注意：必须用**已限幅的推力**计算指令加速度——若用
  未限幅值（发散时数百 N），EKF 速度传播被灌爆、innovation gate 拒收 GPS，
  估计器随之发散形成正反馈（control/lqr.ts 实测踩过）。

### 4.4 已实现的 control / planning（接口要点）

**control**（`packages/control`，29 项测试含闭环验收 7 项）：

```ts
interface Controller {
  update(vehicle: VehicleState, reference: ReferenceState, dt: number): ControlInput
  reset(): void
  readonly lastCommandedAcceleration: Vec3   // 本拍指令净加速度（NED，不含重力）
}
class CascadePidController implements Controller   // 串级 PID，默认
class Se3Controller implements Controller          // Lee 几何控制器
class LqrController implements Controller          // 悬停线性化 + DARE（对比基线，闭环发散见 §10 R7）
```

`VehicleState` 与 `EkfEstimate` 结构兼容 → EKF/真值旁路热切换。闭环验收实测与
LQR 发散机理见 `packages/control/README.md` 与 `spec.md §9.4`。

**planning**（`packages/planning`，30 项测试）：A* / RRT*（全局）、速度障碍 VO（局部）、
min-snap 7 阶多项式 QP + tracker（输出与 `ReferenceState` 结构化一致）。

### 4.5 骨架包（仅有 `interface`）

| 包 | 声明 | 落地后职责 |
|---|---|---|
| `protocol` | `TelemetryFrame` / `MavlinkMessage` / `Transport` | WebSocket 遥测 + MAVLink v2 子集 |
| `mission` | `MissionSpec` / `MissionScore` / `MissionRunner` | 关卡 DSL + 评分 |
| `adapters` | `FrameAdapter` / `Px4Bridge` | **NED↔ENU 唯一允许转换的地方** |
| `apps/web` | `Renderer` / `SceneView` | 渲染只读快照 |

---

## 5. 坐标系与单位边界

| 量 | 约定 | 出现位置 |
|---|---|---|
| 世界坐标 | NED（x 北、y 东、**z 向下**） | sim-core 全部 |
| 机体坐标 | 前右下（x 前、y 右、z 下） | 力、力矩、角速度 |
| 姿态 | 四元数 (w,x,y,z)，body→NED，每步归一化 | 全链路，禁止欧拉角积分 |
| 角度 | 内部弧度，UI 才转度 | — |
| 磁场 | µT（不是 T） | `Magnetometer` 全链路 |
| 高度 | NED 下 `−p.z` 为离地高度 | 气压计、光流 |

**转换边界**：ENU↔NED 的翻转（`(x,y,z) → (y,x,−z)`）只允许出现在 `adapters`。
`spec.md §3` 的约定在此处以代码形式固化：`sim-core` 里没有任何一处出现 `z 向上` 的假设。

**待决**：当前 GPS 直接输出 NED 米制位置，没有经纬度与地理坐标系。
接真实 PX4 时必须补 `GLOBAL_POSITION_INT`（lat/lon/alt）与局部原点的换算，这部分归 `adapters/px4-bridge`。

---

## 6. 确定性契约

给定 `(初始状态, 控制序列, Prng seed, 调用序列)`，轨迹逐位相同。三个必要条件是：

1. **无隐式随机源**：内核与传感器禁用 `Math.random`；只有 `createPrng(seed)` 提供的 `next()/gaussian()`。
2. **无时间依赖**：不读 `Date.now()` / `performance.now()`。风场阵风按**绝对仿真时刻 t** 求值
   （`gustAt(config, time)`），因此与步长切分方式无关。
3. **运算次序固定**：`step()` 内 RK4 → 姿态 → updateInternal 次序不可调整；
   传感器内部先消费 Prng 再计算（`Imu.measure` 顺序固定）。

实测证据（`benchmark.md §5.1`）：含风全模型 2000 步轨迹 SHA256 两次运行一致。

**已知边界**：跨平台（浏览器 V8 / Node V8）浮点结果一致的前提是两者都不使用 FMA 收缩。
当前实测未出现分歧，但若要跨引擎对拍，需要显式记录 Node 版本。

---

## 7. 构建与模块系统

```json
// packages/*/tsconfig.json 继承 base，composite: true + references → tsc -b 增量构建
{
  "target": "ES2022",
  "module": "NodeNext",
  "moduleResolution": "NodeNext",
  "strict": true,
  "noUncheckedIndexedAccess": true,        // 数组下标访问返回 T|undefined
  "exactOptionalPropertyTypes": true,      // ?: 与 |undefined 区别对待
  "noImplicitOverride": true,
  "verbatimModuleSyntax": true,            // import type 必须显式
  "composite": true, "declaration": true, "declarationMap": true
}
```

- **ESM only**（`"type": "module"`），导入路径带 `.js` 后缀（NodeNext 要求）。
- 包间通过 `pnpm` workspace 协议软链：`@aeroforge/sim-core` → `packages/sim-core`。
- 测试直接跑构建产物：`node --test "dist/**/*.test.js"`（不经 ts-node / vitest）。
- `tsc -b` 在根执行，一次编译全部包并保证依赖顺序。

**取舍说明**：选 `node --test` 而非 vitest/jest，是为了让内核保持「零第三方依赖」——
连测试框架也不进依赖图，同时避免打包器介入 ESM 解析。

---

## 8. 扩展点（不改内核加东西）

| 想加什么 | 改哪里 | 不要动 |
|---|---|---|
| 新机型（六旋翼 / 固定翼） | 新增 `models/*.ts` 实现 `DynamicsModel`；常量独立成文件 | `integrator.ts`、`types.ts` |
| 新传感器 | `sensors/` 新增类继承 `Sensor<T>`，实现 `measure` | `sensor.ts` 基类 |
| 新估计器（UKF / 互补滤波） | 实现 `StateEstimator` 接口 | 调用方与前端 |
| 新控制器 | `control/` 输出 `ControlInput` | 混控与动力学 |
| 新场景几何 | 扩展 `World` 的几何求交（当前仅 AABB + 平面地面） | 传感器接口 |
| 新评分指标 | `mission/` 读 `SimState` 历史 | 仿真内核 |

---

## 9. 实现状态

| 包 | 状态 | 测试 | 备注 |
|---|---|---|---|
| `sim-core` | **已实现** | 75 ✅ | 含四阶平动 RK4、子步中点姿态、混控去饱和、Dryden、电池、世界、运行时风场热更新 |
| `sensors` | **已实现** | 39 ✅ | 7 类传感器 + 基类 + 故障注入 |
| `estimation` | **已实现** | 19 ✅ | 15 维 MEKF + GPS 速度辅助 + 外部加速度补偿 + 真值旁路 |
| `control` | **已实现** | 29 ✅ | 三控制器 + 闭环验收 7 项（EKF 默认路径，含能耗对比、无极限环判据与 LQR 文档化发散） |
| `planning` | **已实现** | 30 ✅ | A* / RRT* / VO / min-snap QP + tracker |
| `cli` | **已实现** | 10 ✅ | `npx aeroforge bench`：关卡 × 控制器 × N 种子闭环对比（零依赖） |
| `mission` | 骨架 | — | 待提示词 ⑦ |
| `protocol` | 骨架 | — | 待提示词 ⑧ |
| `adapters` | 骨架 | — | 与 ⑧ 同批 |
| `apps/web` | 骨架 | — | 待提示词 ⑥ |

---

## 10. 架构风险与待决项

### R1【高】相机是全局唯一的性能瓶颈

实测（单线程 Node 24）：

| 项 | 单次成本 | 占一核比例（按标称频率） |
|---|---|---|
| 物理积分 × 200 Hz | ≈1.4 µs | **0.028 %** |
| LiDAR 720 射线 × 10 Hz | 0.19 ms | 0.19 % |
| **Camera 640×480 × 30 Hz** | **30.5 ms** | **91.5 %** |
| Camera 160×120 × 30 Hz | 1.9 ms | 5.7 % |

相机比物理贵 **3500 倍**。307 200 条逐像素射线是主因。

**必须的架构对策（至少选两条）**：
1. 分辨率降到 320×240（约 7.6 ms）或 160×120（1.9 ms）作为默认；
2. 相机独立线程（Web Worker），与物理线程分离，允许降帧；
3. 语义/深度按「隔像素采样 + 双线性填充」；
4. 只在需要视觉任务时启用相机，其余关卡默认关闭。

若不做处理，第六个提示词（3D 前端）会直接卡死在这里。

### R2【中】`advance()` 的死亡螺旋封顶会静默改变时间

`MAX_STEPS_PER_ADVANCE = 200` 且触发后 `accumulator = 0`。
在主线程卡顿 1 s 后，物理时间会**跳过**而非追赶。仿真时间轴会与真实时间脱钩。
建议：暴露丢步计数器供 HUD 显示，评测时断言丢步为 0。

### R3【中】GPS 无地理坐标系

见 §5 待决。接 PX4 前必须补 `adapters` 里的局部原点（datum）换算，否则 MAVLink 位置类消息无法填充。

### R4【中】`SimState.rotorSpeeds` 与 `ControlInput` 语义重叠

`ControlInput` 是「期望总推力/力矩」，`rotorSpeeds` 是「实际转速」，两者在
`updateInternal` 中经 `rotorSpeedCommands` + 一阶惯性关联。这层是必要的（电机动态不可省），
但意味着**控制器不能假设力矩立即生效**（有 20 ms 滞后）。控制律设计时必须知道这一点。

### R5【低】`World` 仅支持 AABB

曲面、植被、动态障碍无法表达；LiDAR 与相机共用同一套 slab 求交，因此精度上限一致。
扩展时优先补 BVH 加速结构，而不是加几何体类型。

### R6【低】`TruthEstimator` 需先 `setTruth` 否则抛异常

`estimate` getter 在未注入真值时会 throw。前端切换估计器时必须保证第一步已喂真值，
建议在编排器里封装，不让 UI 直接持有 `TruthEstimator`。

### R7【已文档化】悬停线性化 LQR 在 EKF 噪声下发散（非缺陷，是结论）

`LqrController` 在真值旁路下悬停完美，但在 EKF 默认路径下发散（航线偏差 173.7 m）。
机理：位置误差→力矩直接耦合把 GPS 5 Hz 噪声变成力矩踢泵浦姿态环（详见
`spec.md §9.4` 与 lqr.ts 头部）。工程结论：估计噪声下的线性最优 ≠ 工程可用；
cascade（层级带宽分离 + 中间限幅）与 SE3（几何一致性）存活。此对比保留为
验收 ⑦ 的教学案例，不是待修 bug。

### R8【已修复】cascade 启动段 EKF 姿态噪声瞬态致翻车（种子 1004，1/20 发散）

多种子基准（CLI，种子 1000+）发现 cascade-pid 在种子 1004 发散：EKF 启动段
姿态估计噪声瞬态（t≈0.3s 误差 3.3°，磁更新采样间尖峰更大）经 ωn_att×ωn_r²
增益链放大踢饱和速率环（τ=±1.5 N·m → 角加速度 51 rad/s²）→ 机体 0.3s 掀过
垂直倒扣坠地；真值旁路同种子稳定，确认触发源是估计噪声而非控制律。
修复（`cascade-pid.ts` `STARTUP_RAMP_SECONDS`/`STARTUP_RATE_GAIN_FLOOR`）：
启动前 1s 速率环带宽从 0.3 线性爬升到标称（力矩 ∝ 带宽²，t=0.3s 时力矩 ≈
饱和阈 1/3）；姿态/位置/速度环保持全额。下限 0.3 为实测折中：下限 0 时首个
转弯偏差 0.35→0.50 退化（首段倾角跟踪滞后累积），0.3 时恢复 0.36。
修复后 20/20 种子全过，验收 7/7 保持。
