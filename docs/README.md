# 翼境 AeroForge — 面向低空经济的无人机算法验证平台

> 一句话：**让无人机算法在浏览器里以 200 Hz 物理精度反复炸机，而不是用真机去试错。**
>
> 本文件出现的每个数字都能在仓库里找到出处（括号内标注 `文件` / `测试名` / `命令`）。
> 未落地的能力一律写「规划中」或「未实现」，不写成已完成。

## 目录

1. 它解决什么问题
2. 三条命令跑起来
3. 技术栈与架构
4. 物理可信度表
5. MAVLink 字节级对拍与真机链路
6. 六关评测基准
7. 测试与工程质量
8. 与 Gazebo / AirSim / Webots 对比
9. 已知边界（诚实清单）
10. 目录结构与文档索引
11. 端口约定与常见问题

---

## 1. 它解决什么问题（30 秒）

一台 F450 级验证机炸机的直接成本是**数千元**（机架 + 电调 + 电池 + 桨 + 复飞人工），
而一次算法迭代在仿真里只需要几秒（单步 ≈1.4 µs、10 架全模型约 360× 实时，
`docs/benchmark.md §0`）。AeroForge 把这件事做成三条可验证的能力，也是本次答辩的主线：

1. **确定性物理内核**：给定（初始状态, 控制序列, seed）轨迹逐位复现
   （`sim-core/src/sim.test.ts · 验收：含风全模型同 seed 两次轨迹逐位相同，异 seed 不同`）。
   可复现才能当回归基准与 RL 环境——这是「评测平台」与「好看的仿真」的分界。
2. **MAVLink 字节级对拍**：编码输出与 pymavlink 逐字节一致（10 类消息各有
   `…：pymavlink golden 字节` 测试），并实测被 QGroundControl 连接。
3. **无风/有风双口径评测**：无风看标准差（复现性）、有风看完成率 + 发散率（抗扰性），
   诚实区分两件事（`packages/cli/src/bench.ts`、`docs/spec.md §11.6`）。

配角（有，但不是主线）：三控制器同场对比（含 LQR 发散的文档化）、LLM 生成关卡 +
零依赖校验器、浏览器零安装 3D 前端。

---

## 2. 三条命令跑起来

```powershell
pnpm install                 # pnpm 12.16.1（见 package.json 的 packageManager），Node ≥24
pnpm build                   # tsc -b，11 个包，0 error
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/demo.ps1
```

demo 依次执行 `pnpm build` → `pnpm build:web` → 端口体检 → 启动 Mode B 桥接
（UDP **14550**，关卡 urban-wind）→ 启动 Vite preview → 打开浏览器，并打印真实 URL：

```text
演示 URL：http://127.0.0.1:4173/
桥接：UDP 14550，Mode B，关卡 urban-wind，PID=<pid>
```

实测三次（`-NoBrowser -AutoExitSeconds 5`、开浏览器 `-AutoExitSeconds 120`、
`-NoBrowser -AutoExitSeconds 3`）均 exit 0，退出时输出 `NETSTAT_14550_RELEASED`，
并确认 `NO_PROJECT_NODE_RESIDUAL`、4173 无监听残留。脚本只回收本项目
`apps/server/dist/index.js` 与 `vite/bin/vite.js` 的 node 进程；
QGC 占用 14550 时（实测 PID 146284）打印其命令行后中止，**不终止外来进程**。

只想看纯浏览器仿真（不需要后端）：

```powershell
pnpm --dir apps/web exec vite dev --host 127.0.0.1   # http://127.0.0.1:5173
```

`--host 127.0.0.1` 是必需的（实测）：`apps/web/vite.config.ts` 只设了 `server.port`，
Vite 6 不带 `--host` 时默认只监听 `[::1]`，此时 `http://127.0.0.1:5173/` 打不开、
`http://localhost:5173/` 才可访问（`netstat` 实测 `TCP [::1]:5173 LISTENING`）。
`scripts/demo.ps1` 已自带 `--host 127.0.0.1`，所以演示 URL 用 127.0.0.1 是对的。

---

## 3. 技术栈与架构

TypeScript 5.9.3 严格模式（`noUncheckedIndexedAccess` / `exactOptionalPropertyTypes` /
`verbatimModuleSyntax`，见 `docs/architecture.md §7`）· ESM + NodeNext + project references ·
Node 24 原生 `node --test`（不引入 jest/vitest）· React 18 + Three.js / R3F + Zustand +
Tailwind 4 · 手写 MAVLink v2 · pnpm workspace。
`packages/sim-core` 的运行时第三方依赖为 **0**（`.qoder/rules/aeroforge.md` 约束 2）。

模块与依赖边取自 `docs/architecture.md §2`；`protocol / mission / adapters / server`
是这三包落地后按同一方向补齐（源码 import 可核）：

```mermaid
graph TD
  SC["sim-core<br/>零依赖 · 纯函数 · 200 Hz"]
  SE["sensors<br/>7 类传感器 + 故障注入 · 400 Hz"]
  ES["estimation<br/>15 维误差状态 EKF + 真值旁路"]
  CT["control<br/>cascade-pid / SE3 / LQR / manual"]
  PL["planning<br/>A* / RRT* / VO / min-snap"]
  PR["protocol<br/>手写 MAVLink v2 子集"]
  MI["mission<br/>DSL + 评分 + 6 关卡 + LLM 生成"]
  AD["adapters<br/>NED ↔ WGS84（全仓唯一转换层）"]
  SV["apps/server<br/>UDP 桥接 Mode A/B"]
  WEB["apps/web<br/>React + Three.js 前端"]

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
  SV --> PR
  SV --> MI
  SV --> AD
  SV --> CT
  SV --> SC
```

**依赖方向严格单向**，`sim-core` 不知道任何其他人存在；出现反向 import 会因 project
references 缺引用而在 `tsc -b` 阶段编译失败（`docs/architecture.md §2`）。
时钟域：传感器/IMU 400 Hz、物理 200 Hz、GPS 5 Hz、气压 50 Hz、磁力 100 Hz、
渲染 60 Hz，标准推进循环「每 2 次迭代推进 1 步物理」（`docs/architecture.md §3.1/§3.2`）。

---

## 4. 物理可信度（Verification，摘自 `docs/benchmark.md`）

| 项                                    | 实测                                                                                | 出处                                                                                                    |
| ------------------------------------- | ----------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------- |
| 自由落体 1 s 位移                     | **4.9033 m**（解析解 ½gt²，相对误差 < 1e-12）                                       | `benchmark.md §3/§4.1`；`integrator.test.ts · RK4 自由落体 1s：位移 = g/2 = 4.903325 m（常加速度精确）` |
| 平动收敛阶                            | **3.994**（理论 4）→ 平动确为 RK4                                                   | `benchmark.md §4.2`（Δt 20/10/5/2.5 ms → 1.43e-8/9.04e-10/5.68e-11/3.56e-12）                           |
| 姿态收敛阶                            | **2.00**（子步中点法 n=4）                                                          | `benchmark.md §4.3`；`integrator.test.ts · 变角速率收敛阶 ≥ 1.8`                                        |
| 混控矩阵往返                          | **8.882e-16 N**（机器精度）                                                         | `benchmark.md §4.4`；`quadrotor.test.ts · 混控往返：A⁻¹ 后 A 还原 [T,τ]（误差 < 1e-12）`                |
| Dryden 湍流自相关                     | 与理论 R(τ)=σ²e^(−Vτ/L) **5 点逐点吻合，偏差 < 1%**                                 | `benchmark.md §5.4`（实测 2.430/2.217/2.006/1.807/1.639 vs 理论 2.430/2.199/1.990/1.800/1.629）         |
| 静态悬停（GPS-only，5 Hz σ_xy=0.5 m） | 车辆偏差 **0.216 m** ≈ EKF 估计误差 **0.217 m**（无放大）                           | 验收 ①：`packages/control/README.md`、`docs/spec.md §9.3`；`packages/control/dist/acceptance.test.js`   |
| 守恒律                                | 空间系角动量漂移 **1.630e-8**/10 s、转动动能 **1.879e-10**/10 s                     | `benchmark.md §3`；`integrator.test.ts · 无力矩自由旋转 10s…`                                           |
| 传感器标定                            | 加速度计 σ 0.399（规格 0.4）、GPS σ 0.501（规格 0.5）、气压计均值 2.019（真值 2.0） | `benchmark.md §5.3`                                                                                     |
| 电池与续航                            | 悬停 **180.5 W / 10.89 A / 21.9 min**（真实 F450 级 11–15 A、20–25 min）            | `benchmark.md §6.1`；`battery.test.ts · 验收：悬停电流 ∈ [10.5, 13.5] A`                                |
| 实时余量                              | 单步 **≈1.4 µs**/架（10 架全模型），约 **360×** 实时，预算 5 ms                     | `benchmark.md §0`；`sim.test.ts · 验收：性能单步 < 50µs（10 架无人机全模型，Node）`                     |
| 确定性                                | 含风全模型 2000 步轨迹 SHA256 两次运行一致（`5b5129d6c4d8b3bb…`）                   | `benchmark.md §5.1`                                                                                     |

---

## 5. MAVLink：字节级对拍 + 真机链路

- 手写实现、**零运行时第三方库**（`packages/protocol`，30 项测试）：x25 累积 CRC +
  规范静态 `CRC_EXTRA`（`crc.test.ts · CRC_EXTRA：十类消息静态值逐条锁定`）、
  v2 尾零截断（`frame.test.ts · 全零负载截断到 1 字节且可解码`）、
  分块与重同步（`一帧被拆成 1 + 2 + 剩余字节`、`坏 CRC：丢弃坏帧后仍能解析后续好帧`）、
  未知消息按长度跳过、签名帧越过 13 字节（不验签）。
- **golden bytes**：HEARTBEAT、ATTITUDE、LOCAL_POSITION_NED、GLOBAL_POSITION_INT、
  SET_POSITION_TARGET_LOCAL_NED、COMMAND_LONG、COMMAND_ACK、PARAM_REQUEST_READ、
  PARAM_VALUE、RC_CHANNELS_OVERRIDE —— 每类都有一条 `…：pymavlink golden 字节`
  断言编码字节序列与 pymavlink 完全相同（命令：`node --test packages/protocol/dist/**/*.test.js`）。
- **QGC 实测**（`docs/qgc-acceptance.md`，2026-11-25，QGC `v5.2.0-dev-251-g19e4246b2`）：
  Mode B 监听 `0.0.0.0:14550`，QGC 绑 14551 后 server 出现
  `对端上线：sysid=255（127.0.0.1:14551）`；15 s 抓包计数
  `COUNTS_15S {ATTITUDE:250, LOCAL_POSITION_NED:250, GLOBAL_POSITION_INT:125, COMMAND_ACK:3, HEARTBEAT:15}`，
  心跳平均间隔 **1.007805 s**，`parser.checksumFailures === 0` 通过；
  TAKEOFF 后 NED z 由 **−2.000000** 收敛至 **−3.032298**，**高度误差 0.032298 m**。
- QGC 的图形界面（地图机体图标、3D 姿态、推杆响应）在 `docs/qgc-acceptance.md`
  明确列为**需人工目视**项，本文不声称已视觉确认，也不放截图。

---

## 6. 六关评测基准（`pnpm bench`，cascade-pid，种子 1..10）

| 关卡                | 难度 | course    | 判据                                         | 均值 | 标准差 | 发散率 | 完成率   |
| ------------------- | ---- | --------- | -------------------------------------------- | ---- | ------ | ------ | -------- |
| hover-01 定点悬停   | 1    | hover     | 无风 std<5（测试锁定）/ std<10（CLI 出报告） | 94.5 | 0.82   | 0%     | 10/10    |
| square-01 方形航线  | 2    | square    | std<10 通过；**5.66 已超原判据 5**           | 89.2 | 5.66   | 0%     | 10/10    |
| gate-01 五门穿越    | 3    | gate      | std<10                                       | 95.9 | 0.64   | 0%     | 10/10    |
| urban-wind 城市侧风 | 4    | square    | 有风：完成率 ≥90% 且发散率 0                 | 75.9 | 9.54   | 0%     | **100%** |
| warehouse 仓库巡检  | 4    | waypoints | std<10                                       | 91.5 | 2.31   | 0%     | 10/10    |
| formation 三机编队  | 5    | square    | std<10（三机逐机评分取平均）                 | 88.1 | 1.97   | 0%     | 10/10    |

- 数据出处：`pnpm bench --out artifacts/bench.json`（2026-11-26 实测），关卡定义
  `packages/mission/levels/*.json`，判据定义 `docs/spec.md §11.6/§11.7`。
- 双口径含义：**无风关卡**用总分样本标准差衡量 seed 间复现性；**有风关卡**
  （`|mean| > 0.5 m/s` 或 `turbulenceSigma > 0.3`，`bench.ts · isWindDisturbed`，边界值算无风）
  用完成率 + 发散率衡量抗扰性——urban-wind 的 std≈9.5 来自顺风边系统性偏移与传感器噪声的
  真实物理方差（`docs/spec.md §11.7`），不该被读成代码不稳定。
- 如实记录：`square-01` 在最初的 std<5 判据下**未通过**——种子 2 在边 2 出现 1.44 m 峰值偏差
  （RMSE≈0.65 → s_dev≈0.51），造成约 15 分落差，属转弯跟踪对传感器噪声的敏感性，
  **未擅自调增益掩盖**（`docs/spec.md §11.7`）；`hover-01` 仍由
  `cli.test.ts · bench 稳定性：无风关卡 10 种子总分标准差 < 5（原判据）` 守住严口径。

---

## 7. 测试与工程质量

- **355 项测试全部通过**：`pnpm test` → `tests 355 / pass 355 / fail 0`。分布
  （逐包 `node --test <pkg>/dist/**/*.test.js`）：sim-core 85、sensors 39、estimation 19、
  control 37、planning 30、mission 40、protocol 30、adapters 6、cli 16、apps/server 13、
  apps/web 核心逻辑 40。
- **覆盖率**（Node 24 内置 lcov，无新增依赖）：整体行覆盖 **97.11%（7648/7876）**、
  sim-core **98.92%（1095/1107）**；门禁 ≥60% / ≥80%（`pnpm test:coverage` →
  `coverage/summary.json`、`coverage/lcov.info`）。
- **静态检查**：`pnpm lint` → **0 errors / 26 warnings**。规则封禁 `Math.random`
  （仅测试文件豁免）、禁显式 `any`、`packages/*/src` 禁 `console.log`；
  26 条 warning 全是既有超长文件/函数，按项目风格保留为警告而**不改内核**（ESLint 10
  无内置 TS 规则，`scripts/eslint-typescript.mjs` 复用仓库已有 TypeScript compiler API 实现，
  不新增 `@typescript-eslint`）。
- **基准有效性自检**：`pnpm selfcheck` 把 `THRUST_COEFFICIENT ×1.1` 后测试必须变红
  （实测单桨推力 9.403438 N vs 锚点 8.54858 N），随后逐字节恢复并用 SHA-256 比对、复测复绿；
  若变异后仍全绿则退出 1 并报「基准无效」。第一次实现时确实报了「基准无效」——
  悬停类测试会随 k_T 反解转速而自我补偿，对 k_T 缩放不敏感，因此补了固定转速推力锚点
  `scripts/baseline-k-t.test.mjs`。
- **CI**：`.github/workflows/ci.yml`（Node 24 → frozen install → build + build:web → test →
  bench → lint → selfcheck → coverage → 上传 bench/coverage/web 产物）。YAML 已通过格式校验；
  本目录不是 git 仓库、无远端，因此**不声称 GitHub Actions 已实际运行**。

---

## 8. 与 Gazebo / AirSim / Webots 的对比

结论：**不是替代关系，我们补的是「零安装 + 可评测」这条缝。**

| 维度                    | AeroForge                                       | Gazebo                           | AirSim                 | Webots            |
| ----------------------- | ----------------------------------------------- | -------------------------------- | ---------------------- | ----------------- |
| 安装成本                | 仅 Node + pnpm，`pnpm install` 即用，无原生扩展 | 需 ROS/系统包与图形栈            | 需 Unreal 工程，体积大 | 需安装本体与资产  |
| 浏览器零安装            | **是**（Vite 产物 + 双 Web Worker，`apps/web`） | 否                               | 否                     | 否                |
| 物理确定性契约          | **是**，同 seed 逐位复现并由测试锁定（§4）      | 需 lockstep 配置，逐位一致非契约 | 未提供该契约           | 未提供该契约      |
| 能否接真实飞控生态      | MAVLink v2 子集 + QGC 实测（§5）                | 经 PX4/ROS 桥                    | 经 PX4/ROS 桥          | 经 ROS/外部控制器 |
| 内置任务评测基准        | **是**：六关 × 五分项 0–100 + 双口径判据（§6）  | 否，需自写                       | 否                     | 否                |
| 适作 RL/回归环境        | 适配（确定性 + 无 I/O + seed 注入）             | 可用但重                         | 可用但重               | 可用但重          |
| 气动/传感器保真度       | 简化（二阶阻力、AABB、无桨叶挥舞、无 WMM）      | 高（插件生态完整）               | 高（视觉保真）         | 中高              |
| 动态障碍 / 曲面地形物理 | **未实现**（规划中）                            | 是                               | 是                     | 是                |

---

## 9. 已知边界（诚实清单）

- **LQR 在 EKF 噪声闭环下发散**（航线偏差 173.7 m），而真值输入下悬停稳态推力恒 = mg、
  力矩 < 1e-9 N·m（`lqr.test.ts · 悬停稳态：推力 ≈ mg，力矩 ≈ 0`）。
  机理链：位置误差→力矩直接耦合（k_p_τ≈2.8 N·m/m）把 GPS 5 Hz σ_xy=0.5 m 噪声变成力矩踢
  （0.85 N·m × 0.2 s ÷ J = 5.9 rad/s/次）→ 5 Hz 泵浦姿态环（ω_n≈17 rad/s）→ 速率环饱和
  （±1.5 N·m）→ 翻滚；软权重（k_p_τ→0.076）改为追逐估计噪声仍翻滚；输出低通 / 误差低通 /
  误差限幅三种补救均无效（`packages/control/src/lqr.ts` 头部 JSDoc、
  `docs/spec.md §9.4`、`docs/architecture.md §10 R7`）。**这是测出来的包线，不是待修 bug。**
- **启动段大瞬态曾致 1/20 种子翻车（已修）**：cascade-pid seed 1004 在 t≈0.3 s 因 EKF 姿态
  噪声瞬态（实测误差 3.3°）经 ωn_att×ωn_r² 增益链放大踢饱和速率环（τ=±1.5 N·m →
  角加速度 51 rad/s²）而倒扣坠地；修复为速率环带宽前 1 s 从 0.3 线性爬升
  （力矩 ∝ 带宽²，t=0.3 s 时约饱和阈 1/3），修复后 20/20 全过、seed 1004 偏差 0.19 m
  （`docs/architecture.md §10 R8`）。
- **MAVLink 为子集**：只实现任务要求的 10 类消息；**单远端**（遥测回发最近合法对端）；
  不验签；无 RC 输入链路（`RC_CHANNELS_OVERRIDE` 可解码但不映射到控制量）；
  **未实现** PX4 Simulator MAVLink API（TCP 4560 / lockstep）与完整 PX4 状态消息集
  （`docs/px4-integration.md §7`、`docs/qgc-acceptance.md · 端口拓扑`）。
- **datum 为平面近似**：`GLOBAL_POSITION_INT` 用纬度 1/111320 度/米、经度按 cos(lat0) 缩放，
  适用参考点 ±50 km、\|lat0\| ≤ 75°（`docs/px4-integration.md §7`、`packages/adapters` 6 项测试）。
- **相机太贵，默认关闭**：640×480@30 Hz 单次 **30.5 ms**、占一核 **91.5%**，
  比物理积分贵约 **3500 倍**；因此默认 160×120 并放独立 Worker
  （`docs/architecture.md §10 R1`）。
- **传感器无真实硬件时延**：无总线抖动、GPS 多路径、链路丢包模型（网络层仍可能丢包/乱序）
  （`docs/px4-integration.md §7`）。
- **前端性能专项未做完**：满场景冒烟实测 **36 次 draw calls**（预算 150）、10 架 200 Hz
  **0 丢步**，但 60 fps、LCP<3 s、10 分钟 heap、移动端 30 fps 属**规划中**的专项验收
  （`docs/spec.md §13.2/§13.3`）。
- **世界与气动简化**：AABB 无曲面/植被/动态障碍；阻力为「机身各向同性 + 桨盘轴向」，
  无桨叶挥舞与机身-桨干扰，地面效应仅一阶近似；磁参考场固定未接 WMM；
  Dryden 三轴同强度同尺度；电池为 OCV-DoD 分段线性 + 内阻线性增长，未建模温度与老化
  （`docs/benchmark.md §8`）。
- **视觉地形 ≠ 物理地面**：simplex fBm 地形只用于显示，物理地面固定 `groundHeight=0`
  （`docs/spec.md §13.2`）——不能据此做地形碰撞或视觉导航验收。
- **关卡质量字段未进动力学**：`drone.mass` 已校验并保留，闭环仍用内核常量 1.5 kg；
  完成容差固定 1.0 m、时间余量 0.75 s 暂不可关卡化（`docs/spec.md §11.9`）。
- **待用户裁决的口径**：6 m/s 常值风航线偏差 0.41–0.91 m 超过 0.8 m 验收阈
  （3 m/s 实测 0.280 m，验收 ③），是「为 6 m/s 整定增益」还是「仅作强风存活演示」未定；
  续航 27.6 vs 21.9 min 口径差异亦未裁决。
- **交互清理路径**：demo 的 Enter / Ctrl+C 走与自动退出相同的 `finally` 清理代码，
  已在无控制台与异常路径实测，但真键盘按键路径**未做人工实测**。

---

## 10. 目录结构与文档索引

```
packages/sim-core/     确定性物理内核（零依赖）：vec/mat/quat、RK4 平动、子步中点姿态、混控、电池、风场、世界、碰撞、编排器
packages/sensors/      7 类传感器 + 基类 + 故障注入（丢包 / 卡死 / 漂移突变）
packages/estimation/   15 维误差状态 EKF（GPS 位置 + 多普勒速度、气压、磁力、外部加速度补偿）+ 真值旁路
packages/control/      cascade-pid（默认）/ SE3 / LQR / manual + 闭环验收 7 项
packages/planning/     A* / RRT* / 速度障碍 / min-snap 7 阶 QP + tracker
packages/mission/      零依赖 DSL 校验、障碍几何、参考轨迹、评分引擎、levels/*.json、LLM 生成
packages/protocol/     手写 MAVLink v2 子集（CRC、编码、解码、帧解析）
packages/adapters/     局部 NED ↔ WGS84（全仓唯一允许 ENU/NED 翻转的层）
packages/cli/          aeroforge bench：关卡 × 控制器 × 多种子闭环评分 + 双口径判据
apps/web/              React + Three.js 前端（物理 Worker + 相机 Worker + HUD + 时间轴回放）
apps/server/           UDP 桥接服务（Mode A 被控对象 / Mode B SITL 替身）+ stdin 命令
scripts/               coverage / selfcheck-baseline / eslint-typescript / demo.ps1
docs/                  spec · benchmark · architecture · px4-integration · qgc-acceptance · README · defense · innovation
```

代码规模（`find packages apps -name '*.ts' -o -name '*.tsx'`，排除 `dist` / `dist-core` /
`node_modules`，`wc -l`）：总计 **17,916 行**，其中非测试 **12,494 行**、测试 **5,422 行**。

其他入口：答辩脚本与问答预案 `docs/defense.md`；可验证创新点 `docs/innovation.md`；
规格与实现状态 `docs/spec.md`；物理验证全过程 `docs/benchmark.md`；架构与时钟域陷阱
`docs/architecture.md`；接入与对拍 `docs/px4-integration.md`、`docs/qgc-acceptance.md`；
控制器对比与 LQR 机理 `packages/control/README.md`。

## 11. 端口约定与常见问题

| 端口  | 协议 | 用途                                                         |
| ----- | ---- | ------------------------------------------------------------ |
| 5173  | TCP  | Vite 开发服务器（需 `--host 127.0.0.1`，否则只监听 `[::1]`） |
| 4173  | TCP  | Vite preview（demo 使用，`apps/web/dist`）                   |
| 14550 | UDP  | AeroForge 桥接监听（PX4 SITL 惯例端口）                      |
| 14551 | UDP  | QGroundControl 本地链路监听                                  |

**UDP 14550 被占用**：脚本会打印占用者 PID 与命令行并中止（实测命中 QGC）。
若是 QGC，请在 QGC 里断开该链路或退出 QGC 后重跑；若是上一次演示残留的本项目进程，
重跑会自动回收，无需手工处理。

**QGC 看不到机体**：Comm Links 添加 UDP，目标 `127.0.0.1:14550`、QGC 本地端口 14551；
server 日志出现 `对端上线：sysid=255（127.0.0.1:14551）` 才算握手成功，随后 stdin 输入
`arm` / `takeoff`。刚执行过 `reset` 时等约 250 ms 再采样，否则会读到复位前的旧遥测
（`docs/qgc-acceptance.md`）。server 只维护单远端，取证时不要让两个客户端同时抢占。

**页面打不开 / 无法访问此网站**：先确认服务还活着——`demo.ps1` 退出时会回收它启动的
server 与 Vite 子进程（`finally` 清理），窗口关掉或按 Enter 之后 `4173` 就没有监听了，
需要重新跑脚本。若 `netstat -ano | findstr LISTENING | findstr 4173` 显示的是
`TCP [::1]:4173` 而不是 `127.0.0.1:4173`，说明启动时没带 `--host 127.0.0.1`，
改用 `http://localhost:4173/` 或补上该参数。

**页面空白**：demo 只服务 `apps/web/dist`，先跑 `pnpm build:web`。前端纯逻辑
（`apps/web/dist-core`，40 项测试）由 `pnpm test` 覆盖，不依赖浏览器。

**`pnpm selfcheck` 报「基准无效」**：说明测试没有真正约束内核参数，属于需要修测试的信号；
脚本已恢复 `constants.ts` 原值（输出含 SHA-256 比对），可安全重跑。
