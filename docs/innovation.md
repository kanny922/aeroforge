# 翼境 AeroForge — 可验证创新点

> 每个创新点固定四段：**是什么 / 怎么实现 / 实测证据 / 为什么别人难做到**。
> 「实测证据」一律给文件与数字，能复跑；没有证据的写「规划中」，不混进创新点里。
> 索引：`docs/README.md`（对外门面）· `docs/defense.md`（答辩脚本与问答）· 本文（创新点）。

## 目录

1. 浏览器内的确定性 200 Hz 物理内核
2. 手写 MAVLink v2 与 pymavlink 字节级对拍
3. 无风/有风双口径评测框架
4. 三控制器同场对比 + LQR 发散机理文档化
5. 自相关逐点验证的 Dryden 湍流模型（时域实测 ⇔ 闭式谱）

---

## 1. 浏览器内的确定性 200 Hz 物理内核

**是什么**
一个跑在浏览器（和 Node）里的刚体六自由度无人机内核，固定步长 5 ms（200 Hz），
给定（初始状态, 控制序列, 随机种子）轨迹**逐位复现**——不是"统计上接近"，是同一串浮点数。
这条契约使仿真可以直接当回归基准和强化学习环境，而多数仿真器只提供"看起来稳"。

**怎么实现**

- 纯函数式：`step(state, input, dt, rng) -> state'`，内核内**无 I/O、无时钟、无 `Math.random`**，
  所有随机源走注入的 PRNG（mulberry32）（`.qoder/rules/aeroforge.md` 约束 3；lint 规则封禁，
  仅测试文件豁免，`eslint.config.mjs`）。
- 平动 RK4、姿态子步中点法 n=4（不用欧拉角积分姿态，四元数每步归一化）；
  `step()` 内运算次序固定，保证位级可重复（`docs/architecture.md §6`）。
- 零第三方依赖：`packages/sim-core` 运行时依赖为 0，向量/矩阵/四元数全部自写
  （`docs/architecture.md §2` 依赖图，`sim-core` 不 import 任何人）。
- 前端用双 Web Worker（物理 + 相机），渲染只插值读取、不改仿真状态
  （`docs/spec.md §13.2`、`apps/web`）。

**实测证据**

- 逐位复现（含风全模型 2000 步）：`packages/sim-core/src/sim.test.ts · 验收：含风全模型同 seed 两次轨迹逐位相同，异 seed 不同`；
  SHA-256 `5b5129d6c4d8b3bb…` 两次运行一致（`docs/benchmark.md §5.1`）。
- 连撞机细节都可复现：`contact.test.ts · 确定性：同 seed 含风撞墙两次运行的炸机详情逐位相同`。
- 服务端也守住：`apps/server` 测试 `同 seed 与相同 advance 调用序列逐位复现`；
  前端 `apps/web`（dist-core 40 项）测试 `确定性：同 seed 两实例逐位一致`。
- 精度：自由落体 1 s **4.9033 m**（相对误差 <1e-12）、平动收敛阶 **3.994**、姿态 **2.00**、
  混控往返 **8.882e-16 N**、10 s 角动量漂移 **1.630e-8**（`docs/benchmark.md §3/§4.1~§4.4`）。
- 速度：单步 **≈1.4 µs**/架（10 架全模型）≈ **360×** 实时，预算 5 ms
  （`benchmark.md §0`；`sim.test.ts · 验收：性能单步 < 50µs（10 架无人机全模型，Node）`）。

**为什么别人难做到**
浏览器里做飞行动力学的不缺，缺的是"确定性 + 零依赖 + 速度"三者同时成立。
逐位复现要求整条链路（含噪声、湍流、传感器丢包、碰撞判定）只用注入式 PRNG 且没有隐藏的
遍历顺序依赖——一旦有人图方便写了 `Math.random` 或 `Date.now`，契约就破了，而且破得很隐蔽。
Gazebo 需要 lockstep 配置、逐位一致不是它的契约；AirSim/Webots 未提供该契约（`docs/README.md §8`）。
另外"零依赖"是硬约束而非风格偏好：它让内核能同时编译进 Node 测试与浏览器 Worker，
不需要任何平台适配层。

---

## 2. 手写 MAVLink v2 与 pymavlink 字节级对拍

**是什么**
不依赖任何 MAVLink 库，自己实现 v2 帧的编解码与分帧，并且用**逐字节比对**证明写对了——
同一份输入，我的输出和业界事实标准 pymavlink 的字节序列完全相同。
因此对面可以是 QGC、PX4、MAVSDK，任何合规 MAVLink 端。

**怎么实现**（`packages/protocol`，30 项测试，零运行时第三方库）

- 帧结构：STX `0xFD` + 负载长度 + 序号 + sysid/compid + 24 位 msgid + 负载 + 2 字节 CRC；
  x25 累积 CRC 叠加**规范静态 CRC_EXTRA**（每张消息表一个常量，逐条锁定）。
- v2 特性：负载**尾零截断**（传输更短且仍可解码）；签名帧长度 +13 字节按长度跳过（不验签）。
- 健壮性：字节流分块喂入 + 坏 CRC 后重同步 + 未知 msgid 按长度字段跳过（不卡死解析器）。
- golden bytes：十类消息各存一份 pymavlink 生成的期望字节序列，编码测试逐断言相等。

**实测证据**

- 离线对拍：`node --test packages/protocol/dist/**/*.test.js` → 30 项全绿，
  HEARTBEAT、ATTITUDE、LOCAL_POSITION_NED、GLOBAL_POSITION_INT、SET_POSITION_TARGET_LOCAL_NED、
  COMMAND_LONG、COMMAND_ACK、PARAM_REQUEST_READ、PARAM_VALUE、RC_CHANNELS_OVERRIDE
  各有一条 `…：pymavlink golden 字节`（`docs/README.md §5`、`docs/spec.md §12`）。
- CRC 与截断：`crc.test.ts · CRC_EXTRA：十类消息静态值逐条锁定`、
  `x25：标准检查向量 "123456789" = 0x6F91（不含 CRC_EXTRA）`、`frame.test.ts · 全零负载截断到 1 字节且可解码`、
  `序列号按 8 位截断`、分块与坏 CRC、`签名帧` 测试（`docs/README.md §5`）。
- 在线真机（`docs/qgc-acceptance.md`，2026-11-25，QGC `v5.2.0-dev-251-g19e4246b2`）：
  `对端上线：sysid=255（127.0.0.1:14551）`；15 s `COUNTS_15S {ATTITUDE:250, LOCAL_POSITION_NED:250,
GLOBAL_POSITION_INT:125, COMMAND_ACK:3, HEARTBEAT:15}`；`HEARTBEAT_MEAN_INTERVAL_SECONDS 1.007805`；
  `parser.checksumFailures === 0`；TAKEOFF 后 z **−2.000000 → −3.032298**，
  `ALTITUDE_ERROR_METERS 0.032298`；ARM/TAKEOFF/REBOOT 均 `result=0`。
- 明确不声称：QGC 图形界面三项在文档中标注**需人工目视**（地图机体图标、3D 姿态、推杆响应）。

**为什么别人难做到**
难的不是"发得出包"，而是**证明发得对**。多数自研 MAVLink 实现的验收方式是"QGC 能连上"，
这是必要不充分——字段错位、字节序写反、CRC_EXTRA 用错，QGC 都可能宽容地显示出来，
但换成严格解析的对端就崩。用 golden bytes 把正确性钉到字节级，需要有人愿意为十类消息
逐一生成并维护基准；这一步枯燥、没有演示价值，所以常被跳过。
边界同样写清（`docs/px4-integration.md §7`）：**未实现** PX4 Simulator MAVLink API（TCP 4560 / lockstep）、
单远端、不验签、RC 可解码不映射、datum 平面近似 ±50 km。

---

## 3. 无风/有风双口径评测框架

**是什么**
一套关卡化评测：六个关卡 × 五个分项（时间/偏差/能耗/碰撞/平滑）合成 0–100 分，
多种子跑完之后**按风况切换判据**——无风关卡考"复现性"（总分标准差），
有风关卡考"抗扰性"（完成率 + 发散率）。避免把"物理本来就有的方差"误读成"代码不稳定"。

**怎么实现**（`packages/cli/src/bench.ts`）

- 风况判定写进代码：`isWindDisturbed` ⇔ `|wind.mean| > 0.5 m/s` **或** `turbulenceSigma > 0.3`
  （`WIND_DISTURBED_MEAN_THRESHOLD = 0.5`、`WIND_DISTURBED_TURBULENCE_THRESHOLD = 0.3`，严格大于）。
- 无风口径：10 个种子的总分求**样本标准差**（n−1）；CLI 报告阈值 `SCORE_STABILITY_LIMIT = 10`，
  而 hover 仍由测试锁在 <5（原判据不被放宽）。
- 有风口径：`WIND_COMPLETION_RATE_MIN = 0.9`；发散定义为炸机或最大偏差 > 10 m
  （`DIVERGENCE_THRESHOLD`），完成率分母**包含**发散种子（代码注释写死：
  「完成率分母为全部种子（含发散种子）；发散种子只有真正到达终点才计入分子，不额外剔除」）。
- 统计口径的另一半也标注在报告里：**均值/标准差/最差值只统计未发散种子**，
  发散种子总分记 0 并计入发散率（`bench.ts` 头部 JSDoc + 表格脚注），避免发散样本掩盖正常波动。
- 关卡是数据不是代码：`packages/mission/levels/*.json`，配零依赖 DSL 校验器
  （路径式报错 `(根)`、`[i]`，`docs/spec.md §11.1/§11.2`）。

**实测证据**（`pnpm bench --out artifacts/bench.json`，cascade-pid，种子 1..10，2026-11-26）

| 关卡                           | 口径     | 均值 | 标准差                 | 发散率 | 完成率   |
| ------------------------------ | -------- | ---- | ---------------------- | ------ | -------- |
| hover-01                       | 无风     | 94.5 | 0.82                   | 0%     | 10/10    |
| square-01                      | 无风     | 89.2 | **5.66（超原判据 5）** | 0%     | 10/10    |
| gate-01                        | 无风     | 95.9 | 0.64                   | 0%     | 10/10    |
| urban-wind（mean 4 m/s, σ0.5） | **有风** | 75.9 | 9.54                   | 0%     | **100%** |
| warehouse                      | 无风     | 91.5 | 2.31                   | 0%     | 10/10    |
| formation（三机）              | 无风     | 88.1 | 1.97                   | 0%     | 10/10    |

- 口径边界由测试锁定：`packages/cli/src/cli.test.ts:145`（无风 std<5 原判据）、
  `:154`（urban-wind 走完成率/发散率分支）、`:168`（`mean=0.5`、`σ=0.3` 边界值归无风）。
  这条边界不是纸上规则：内置关卡 `warehouse.json` 的 `turbulenceSigma` 恰好是 **0.3**，
  因严格大于才判有风，它走的是**无风**口径（std 2.31 直接与阈值比）；
  `urban-wind.json` 的 `mean=[0,4,0]`、`σ=0.5` 才走有风口径。
- 如实记录的失败：square-01 种子 2 在边 2 出现 1.44 m 峰值偏差（RMSE≈0.65 → s_dev≈0.51），
  造成约 15 分落差，属转弯跟踪对传感器噪声的敏感性，**未调增益掩盖**（`docs/spec.md §11.7`）。

**为什么别人难做到**
生成关卡、算平均分，谁都做得到。难的是**承认口径分歧并把它写成代码**：
大部分"基准"只有单一通过率，于是一个有风关卡因为真实物理方差被扣成"不稳定"，
或者反过来，一个无风关卡靠剔除坏种子显得"很稳"。双口径要求同时定义清楚
"什么算发散"（含偏差>10 m，不只是撞机）、"完成率分母算不算炸机的种子"（算）、
"边界风速算不算有风"（不算，且有测试）。这些定义一旦含糊，分数就失去可比性——
而含糊在演示里是看不出来的。

---

## 4. 三控制器同场对比 + LQR 发散机理文档化

**是什么**
同一关卡、同一噪声环境、同一接口下对比 cascade-PID / SE3 几何控制 / LQR，
并把 LQR 的发散**完整机理链推导出来写进代码注释**——把它当成一条被测量的稳定性包线来交付，
而不是藏起来或当成 bug 修掉。

**怎么实现**

- 统一契约 `Controller.update(vehicle, reference, dt) -> ControlInput`，
  输入恒为**估计状态**（`EkfEstimate`）而非仿真真值；`TruthEstimator` 与 EKF 同接口，热切换做对照
  （`packages/control/README.md · 接口契约`）。
- 控制器额外暴露 `lastCommandedAcceleration`，喂给 EKF 的 `updateExpectedAcceleration`，
  消除机动段"倾角-加速度"歧义下的幻影拉拽。
- cascade 靠四级层级带宽分离（0.7→4→5→10 rad/s）+ 四级中间限幅；SE3 用 SO(3) 全局姿态误差；
  LQR 用悬停线性化 + 离散 Riccati（DARE 分块成 4 个 ≤5×5，整矩阵收敛速率≈0.999）。

**实测证据**（`node --test packages/control/dist/acceptance.test.js`，seed 107–109，方形航线 4×4 m@2 m/s，GPS 5 Hz σ_xy=0.5 m）

| 控制器      | 航线最大偏差        | RMS    | 能耗      | 平均推力  |
| ----------- | ------------------- | ------ | --------- | --------- |
| cascade-pid | **0.53 m**          | 0.33 m | 32.86 mAh | 15.06 N   |
| SE3         | **0.23 m**          | 0.14 m | 32.78 mAh | 14.92 N   |
| LQR         | **173.7 m（发散）** | 90.5 m | —（坠毁） | —（坠毁） |

- SE3 精度约为 cascade 的一半，能耗 −0.2%、平均推力 −1.0%，均未超 20% 判据
  →「SE3 更准且不更费电」。数据：`packages/control/acceptance-data/controller-comparison.json`。
- 发散机理链（`packages/control/src/lqr.ts` 头部 JSDoc、`docs/spec.md §9.4`、`docs/architecture.md §10 R7`）：
  位置误差→力矩直接耦合 k_p_τ≈**2.8 N·m/m** → GPS 噪声变成 **0.85 N·m × 0.2 s ÷ J = 5.9 rad/s** 的角速率踢 →
  5 Hz 泵浦姿态环（ω_n≈**17 rad/s**）→ 速率环饱和 **±1.5 N·m** → 翻滚；
  软权重 k_p_τ→**0.076** 时改为追逐估计噪声（每 0.2 s 挪 ±0.3 m，2 s 横飞 2 m/s）仍翻滚；
  输出低通 / 误差低通 / 误差限幅三种补救均无效。
- 关键对照：**LQR 在真值输入下的悬停稳态推力恒 = mg、力矩 ≈ 0**
  （`packages/control/src/lqr.test.ts:93 · 悬停稳态：推力 ≈ mg，力矩 ≈ 0`，推力误差 <1e-6 N、
  力矩 <1e-9 N·m），另有 `Riccati 收敛：P 对称正定（分块求解）`、
  `线性化解耦性：A/B/Q/R 在轴块划分下块对角`、`线性化系统物理符号：+x 位置误差产生回拉`
  三条守住求解器与符号；cascade 的真值旁路闭环偏差 **0.000 m**（验收 ⑥，seed 106，5 s，判据 <0.01 m）。
  所以发散来自"线性化 + 高频位置噪声 + 无带宽分离"的组合，不是矩阵解错或符号写反。
- 另一条同类发现（已修，如实保留）：cascade-pid seed 1004 在 t≈0.3 s 被 EKF 姿态噪声瞬态
  （实测 3.3°）经 ωn_att×ωn_r² 增益链放大、踢饱和速率环（角加速度 **51 rad/s²**）而倒扣；
  修复为速率环带宽前 1 s 从 0.3 线性爬升，之后 **20/20** 全过、seed 1004 偏差 0.19 m
  （`docs/architecture.md §10 R8`）。

**为什么别人难做到**
实现三个控制器不难，难的是两件事：
一是**公平性**——三个控制器必须共用同一个 `Controller` 契约、同一份估计输入、同一套噪声与种子，
任何一侧偷偷用真值或调过限幅，对比就作废；二是**说清"为什么"**。
"我们的 LQR 失败了"这句话本身没有价值，有价值的是那条能预测实验结果的定量链：
0.85 N·m 的踢在 0.2 s 内产生 5.9 rad/s 角速率、姿态环自然频率 17 rad/s 因此被 5 Hz 泵浦——
数字自己构成因果，别人才无法用"你参数没调好"打发掉。这也解释了工业界普遍用串级 PID 带宽分离的原因。

---

## 5. 自相关逐点验证的 Dryden 湍流模型（时域实测 ⇔ 闭式谱）

**是什么**
机载风场用 MIL 规范的 Dryden 模型（一阶 OU 成形滤波，沿飞行方向按相关长度 L 着色），
并用**时域二阶统计**（自相关函数逐点比对闭式解）来验证它——由 Wiener–Khinchin 关系，
R(τ)=σ²e^(−Vτ/L) 与 Dryden 单边谱 Φ_u(ω)=σ²(2L/πV)/(1+(Lω/V)²) 是同一件事的两种写法，
所以命中 R(τ) 就等于命中谱形。同时验证均值/方差与同 seed 逐位可复现。
多数项目的湍流只做 `mean + randn*sigma` 白噪声，那会让姿态环看到一个物理上不存在的无限带宽扰动。

**怎么实现**

- 离散一阶 AR(1) 成形：`a = exp(−Δt·V/L)`、`b = σ·√(1−a²)`、`w' = a·w + b·ξ`（ξ 来自注入 PRNG），
  保证平稳方差收敛到 σ²、时间相关长度 = L/V；三轴各一路。
- 单位与时域一致性：风在 NED 机体/世界系内定义，速度 V 取地速，因此 L（米）随空速自动决定
  机体经历的相关时间（`docs/benchmark.md §5.4`）。
- 全部随机源走注入 PRNG：`wind.test.ts · 风场确定性：同 seed 两次序列逐位相同，异 seed 不同`
  （这是创新点 1 的契约在风场模块上的具体体现）。

**实测证据**（`docs/benchmark.md §5.4`）

- **时域自相关** vs 理论 R(τ)=σ²e^(−Vτ/L)，5 点逐点吻合、偏差 <1%：

  | τ (s) | 0     | 0.5   | 1.0   | 1.5   | 2.0   |
  | ----- | ----- | ----- | ----- | ----- | ----- |
  | 实测  | 2.430 | 2.217 | 2.006 | 1.807 | 1.639 |
  | 理论  | 2.430 | 2.199 | 1.990 | 1.800 | 1.629 |

- **平稳统计**：`wind.test.ts · Dryden 平稳统计：均值≈0，标准差≈σ（100000 步，V=10，L=50）`；
  单次实现 σ 在 6 个 seed 上为 1.735/1.419/1.559/1.580/1.468/1.470，均值 **1.538**（目标 1.5），
  相关时间 L/V = **5 s** 与设定一致。
- 闭环侧的真实动力学对照（`benchmark.md §5.2`）：EKF 姿态 RMSE **0.558°**、位置 RMSE **0.193 m**、
  速度 RMS 0.113 m/s @11.4 m/s——风确实进了估计与控制，不是只画了个箭头。
- **谱形是间接确认的**：`benchmark.md §5.4` 给出闭式单边谱 Φ_u(ω) 并实测 R(τ) 命中理论值，
  **未做** FFT 周期图估计（由 Wiener–Khinchin 二者等价，但直接谱估计仍是规划中的补充验证）。
- 已知简化（诚实项，`benchmark.md §8`）：Dryden 三轴同强度同尺度（各向同性），
  未按 MIL 分别取 u/v/w 的尺度与强度。已实现的是**单条 1−cos 阵风**
  （`packages/sim-core/src/wind.ts`，`g(t)=A/2·(1−cos(2π(t−t0)/T))`，按绝对仿真时刻求值；
  关卡层最多 1 条，`docs/spec.md §11.2`）；**未实现**垂直风切变剖面、多阵风序列与风廓线模型（规划中）。

**为什么别人难做到**
写一个 AR(1) 滤波器只要三行，难的是**验证到足以支撑"这风是真的"这个说法**：
既要验一阶统计（均值、方差），又要验二阶统计（自相关函数逐点比对理论指数衰减），
还要在 100,000 步长序列上做，并接受"单次实现的 σ 会在 1.42–1.74 之间浮动"这种有限样本事实——
这要求作者自己先清楚抽样波动和模型偏差的区别，否则很容易在数字不好看时误改模型，
或者在测试里硬编码单次实现的经验值而失去检验力。
再加一条工程约束：整个验证必须在注入式 PRNG 下可逐位复现（创新点 1），
所以不能用任何库自带的随机流——这让交叉验证只能用另一套实现（理论闭式解）来做。

---

## 附：本文与仓库文档的对应关系

| 创新点         | 主要文档出处                                                                          | 复跑命令                                               |
| -------------- | ------------------------------------------------------------------------------------- | ------------------------------------------------------ |
| 1 确定性内核   | `docs/benchmark.md §0/§3/§4/§5.1`、`docs/architecture.md §6`                          | `pnpm test`、`pnpm build`                              |
| 2 MAVLink 对拍 | `docs/README.md §5`、`docs/qgc-acceptance.md`、`docs/px4-integration.md §4/§7`        | `node --test packages/protocol/dist/**/*.test.js`      |
| 3 双口径评测   | `docs/spec.md §11.6/§11.7`、`docs/README.md §6`                                       | `pnpm bench --out artifacts/bench.json`                |
| 4 三控制器对比 | `packages/control/README.md`、`packages/control/src/lqr.ts`、`docs/spec.md §9.3/§9.4` | `node --test packages/control/dist/acceptance.test.js` |
| 5 Dryden 湍流  | `docs/benchmark.md §5.2/§5.4/§8`                                                      | `node --test packages/sim-core/dist/wind.test.js`      |
