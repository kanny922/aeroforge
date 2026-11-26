# 翼境 AeroForge — 8 分钟答辩脚本

> 规则：本文件所有数字均取自仓库文档或测试，括号内标注出处；未落地的一律写「规划中/未实现」。
> 讲述口径：**先证明"能复现"，再证明"能接真机"，最后证明"能打分"**——三段递进，不讲形容词。

## 目录

1. 时间轴总览
2. 逐页讲稿（6 页）
3. 预判问答（12 条）
4. 证据索引（一页）

---

## 1. 时间轴总览

| #   | 页                          | 时长  | 累计 | 目的            |
| --- | --------------------------- | ----- | ---- | --------------- |
| P1  | 痛点：一次炸机 = 数千元     | 60 s  | 1:00 | 建立动机        |
| P2  | 方案：三条可验证的能力      | 60 s  | 2:00 | 给出主线        |
| P3  | 深挖一：确定性物理内核      | 70 s  | 3:10 | 证明"能复现"    |
| P4  | 深挖二：MAVLink 字节级对拍  | 60 s  | 4:10 | 证明"能接真机"  |
| P5  | 深挖三：无风/有风双口径评测 | 50 s  | 5:00 | 证明"能打分"    |
| P6  | Demo：一条命令 + QGC        | 120 s | 7:00 | 眼见为实        |
| P7  | 价值、边界与展望            | 60 s  | 8:00 | 收口 + 诚实清单 |

合计 **8 分 00 秒**（含 Demo 操作等待）。若被压到 6 分钟：P3 与 P5 各砍 20 s、P6 砍
30 s（只跑 demo、不切 QGC）、P7 砍 30 s（只念三条边界）。

---

## 2. 逐页讲稿

### P1（60 s）｜一次炸机数千元，一次仿真几秒

- F450 级验证机炸机直接成本数千元（机架+电调+电池+桨+复飞人工），算法迭代却要几百次
- 现有仿真三座山：装不上（ROS/Unreal）、不可复现（同参数两次结果不同）、没有评分（跑完不知道好在哪）
- AeroForge 的定位：浏览器零安装的**算法验证与评测平台**，不是"好看的 3D 动画"

讲稿：

> 各位老师好，我做的是翼境 AeroForge，一个面向低空经济的无人机算法验证平台。
> 出发点很实在：一台 F450 级验证机炸一次，机架、电调、电池、桨加上复飞人工，直接成本是数千元；
> 但一个控制律要调通，需要几百次迭代。真机试错在经济上是不成立的。
> 那用仿真行不行？行，但现实里有三道坎：一是装不上，Gazebo 要 ROS 和图形栈，AirSim 要整个 Unreal 工程；
> 二是不可复现，同样参数跑两次结果不一样，就没法当回归基准；三是跑完只有一个"看起来挺稳"，没有分数。
> AeroForge 要解决的就是这三件事：打开浏览器就能用、给定种子逐位复现、每一关都能打出一个 0 到 100 的分。

### P2（60 s）｜三条可验证的能力

- 确定性内核：同（初态, 控制序列, seed）轨迹逐位复现（`sim-core/src/sim.test.ts`）
- MAVLink 字节级对拍：编码与 pymavlink 逐字节一致，且实测被 QGC 连接（`packages/protocol`、`docs/qgc-acceptance.md`）
- 双口径评测：无风看标准差、有风看完成率+发散率（`packages/cli/src/bench.ts`）

讲稿：

> 整个项目我按三条主线组织，每一条都是可验证的，不是形容词。
> 第一条，确定性物理内核：给定初始状态、控制序列和随机种子，轨迹必须逐位复现，这条由测试锁定。
> 只有可复现，它才配当评测基准和强化学习环境——这就是"评测平台"和"好看的仿真"的分界线。
> 第二条，MAVLink 字节级对拍：协议是我手写的，零第三方库，编码输出的每一个字节和 pymavlink 完全一致，
> 而且真机链路是实测过的，QGroundControl 能连上、能解锁、能起飞。
> 第三条，无风和有风分开打分的评测框架。这三条后面各展开一分多钟。
> 配角还有三个：三控制器同场对比、LLM 生成关卡、浏览器 3D 前端，有时间再讲。

### P3（70 s）｜深挖一：物理到底准不准

- 平动 RK4 四阶：自由落体 1 s 位移 **4.9033 m**，与 ½gt² 相对误差 <1e-12；收敛阶实测 **3.994**（理论 4）
- 混控矩阵往返误差 **8.882e-16 N**（机器精度）；无力矩旋转 10 s 角动量漂移 **1.630e-8**
- 闭环不靠开环精度：GPS-only 悬停车辆偏差 **0.216 m** ≈ EKF 估计误差 **0.217 m**（误差地板，未放大）

讲稿：

> 物理准不准，我不说"高精度"，我给四个数。
> 第一，积分器真的是四阶：自由落体一秒下落 4.9033 米，和解析解 ½gt² 的相对误差小于一万亿分之一；
> 更关键的是步长减半误差缩到十六分之一，实测收敛阶 3.994，理论是 4，说明平动确实是 RK4 而不是摆设。
> 第二，电机混控矩阵 A 乘它的逆再乘回来，力的还原误差是 8.882e-16 牛，这就是双精度浮点的机器精度。
> 第三，守恒律：无力矩自由旋转十秒，空间系角动量漂移 1.63e-8，转动动能漂移 1.88e-10。
> 第四，也是最重要的：静态悬停用 GPS 5 赫兹、标准差半米的定位，车辆偏差 0.216 米，
> 而 EKF 自己的估计误差是 0.217 米——两者相等，说明控制环没有放大噪声，这个残差是传感器地板，不是算法缺陷。
> 性能上单步大约 1.4 微秒一架（10 架全模型），约 360 倍实时，所以多种子批量评测跑得起来。

### P4（60 s）｜深挖二：能不能接真实飞控生态

- 手写 MAVLink v2 子集，**10 类消息各有** `…：pymavlink golden 字节` 测试（编码字节序列完全相同）
- x25 累积 CRC + 规范静态 CRC_EXTRA、v2 尾零截断、分块重同步、坏 CRC 恢复、未知消息跳过、签名帧不验签
- QGC 实测（`v5.2.0-dev-251`）：心跳均值 **1.007805 s**、`checksumFailures == 0`、TAKEOFF 后 z 从 −2.000000 收敛到 −3.032298，**高度误差 0.032298 m**

讲稿：

> 第二条主线是"这不是自娱自乐，它能接进真实无人机生态"。协议层我手写了 MAVLink v2 的子集，
> 没有引任何第三方库。怎么证明写对了？靠 golden bytes：对 HEARTBEAT、ATTITUDE、LOCAL_POSITION_NED、
> GLOBAL_POSITION_INT、SET_POSITION_TARGET_LOCAL_NED、COMMAND_LONG、COMMAND_ACK、
> PARAM_REQUEST_READ、PARAM_VALUE、RC_CHANNELS_OVERRIDE 这十类消息，
> 每类都用 pymavlink 生成一份字节序列存成基准，我的编码输出必须逐字节相同——一个字节错，测试就红。
> 解码侧也测了分块喂入、坏 CRC 丢帧后还能重同步、未知消息按长度跳过。
> 然后是真机：2026 年 11 月 25 日在本机装了 QGroundControl v5.2.0-dev，我的服务端以 Mode B 监听 UDP 14550，
> 它绑 14551，握手后服务端打出"对端上线 sysid=255"。十五秒抓包计数心跳 15 条，平均间隔 1.007805 秒，
> 解析器 CRC 失败次数是零。发 TAKEOFF 之后 NED 高度从负两米收敛到负 3.032298 米，高度误差 3.2 厘米。
> 这里我要诚实划一条线：地图上图标显不显示、3D 姿态对不对，这三项在文档里明确标的是"需人工目视"，
> 我没有截图，所以不声称看过。我能声称的是协议层全部机器验证通过。

### P5（50 s）｜深挖三：无风看复现，有风看抗扰

- 无风关卡（5 个）：判据是 10 个种子的**总分样本标准差** —— hover 0.82 / gate 0.64 / warehouse 2.31 / formation 1.97
- 有风关卡（urban-wind，均值 4 m/s）：改用**完成率 + 发散率**，实测 std 9.54、完成率 100%、发散率 0%
- 判定写在代码里：`|mean| > 0.5 m/s` 或 `turbulenceSigma > 0.3` 才算有风（`bench.ts · isWindDisturbed`）

讲稿：

> 第三条主线是评测本身。这里有个容易糊弄人的地方：如果一个关卡的分数在不同随机种子下抖得厉害，
> 那这个分数就没有意义。所以无风的五个关卡我看的是十次运行的总分标准差，
> 悬停 0.82、五门穿越 0.64、仓库巡检 2.31、三机编队 1.97，都很小。
> 但 urban-wind 有 4 米每秒的侧风，标准差是 9.54——这个数字变大不是代码不稳定，
> 是顺风边和逆风边本来就有系统性差异，是真实物理方差。所以对有风关卡我换了口径：
> 不看标准差，看完成率和不发散率，实测 10 个种子全部完成、零发散。
> 这两种情况怎么区分，不是我在 PPT 上口头分的，是 `isWindDisturbed` 这个函数按风场均值和湍流强度判的，
> 阈值 0.5 米每秒和 0.3，边界值算无风，都有测试。
> 另外如实报告：square-01 在最初定的 std<5 判据下是**没通过**的，实测 5.66，
> 根因是种子 2 在第二个转弯有 1.44 米峰值偏差。我选择把这个记下来，没有偷偷调增益把它盖过去。

### P6（120 s）｜Demo：一条命令

- `powershell -File scripts/demo.ps1`：build → build:web → 端口体检 → Mode B(14550, urban-wind) → Vite preview(4173) → 打开浏览器
- 浏览器内跑完整 200 Hz 物理 + 400 Hz 传感器/EKF（双 Web Worker），HUD 与时间轴回放；**36 次 draw calls**、10 架 200 Hz **0 丢步**
- 现场可选加分项：QGC 连接 + `arm`/`takeoff`（协议证据已在 P4）

演示动作与话术：

> （0:00–0:20）现在跑一条命令。它先构建十一个包，再构建前端，然后检查 14550 有没有被占用——
> 这个检查是有意做的：如果占用者是 QGC 或者别人的进程，脚本只打印它的 PID 和命令行然后中止，
> 绝不杀外来进程；只有确认是本项目的 `apps/server` 才回收。
> （0:20–0:40）打印出 URL，4173 端口，打开就是城市侧风这一关。
> （0:40–1:20）重点说明这不是播放动画：物理和传感器跑在 Web Worker 里，200 赫兹固定步长、5 毫秒，
> 渲染只做插值读取、不改仿真状态。左上角种子固定，刷新十次轨迹一模一样——这就是 P3 说的确定性的用户可见版本。
> （1:20–1:40）切到回放，时间轴拖回去看撞击瞬间，HUD 上有撞击速度。
> （1:40–2:00）如果时间允许：起 QGC，加一条 UDP 链路指向 14550，输入 arm、takeoff。
> 需要说明的是，本目录不是 git 仓库、没有远端，所以 CI 的 YAML 我只做了格式校验，
> 不声称 GitHub Actions 真的跑过。

### P7（60 s）｜价值、边界、下一步

- 价值：低空经济培训与算法验证（炸机成本对比）、可作 RL/回归环境（确定性 + 无 I/O + seed 注入）
- 边界（主动讲，别等被问）：LQR 在 EKF 噪声闭环下发散 173.7 m（这是测出来的包线）；MAVLink 仅 10 类消息、单远端、未实现 PX4 Simulator API；datum 平面近似 ±50 km
- 下一步（规划中）：性能专项验收（60 fps / LCP / heap / 移动端）、动态障碍与曲面地形物理、drone.mass 进动力学

讲稿：

> 最后是价值、边界和计划。价值上有两个方向：一是做算法验证和培训，把炸机成本换成算力成本；
> 二是因为内核确定、没有 I/O、种子是注入的，它可以直接当强化学习或者回归的环境。
> 边界我主动讲三条，都在 README 的诚实清单里。
> 第一，LQR 控制器在 EKF 噪声闭环下发散，航线偏差 173.7 米，但给它真值输入时，悬停稳态的总推力
> 恒等于重力 mg、力矩小于 1e-9——
> 我把机理链完整推导并写进了代码注释，这解释了工业界为什么普遍用串级 PID 的带宽分离，
> 这是测出来的包线，不是一个待修的 bug。
> 第二，MAVLink 只实现十类消息、单远端、不验签，PX4 Simulator API 未实现，所以是"能接地面站"，不是"能替 PX4"。
> 第三，前端性能专项（60 帧、首屏、十分钟内存、移动端）还在规划中，目前只有 36 次 draw calls 和零丢步的冒烟数据。
> 下一步按这三条补。谢谢，请老师提问。

---

## 3. 预判问答（12 条）

### Q1「你的物理到底准不准？怎么证明不是随便写的？」

答：分四层给证据（`docs/benchmark.md`）。① 解析解：自由落体 1 s = **4.9033 m**，相对误差 <1e-12
（§3/§4.1，测试 `integrator.test.ts · RK4 自由落体 1s：位移 = g/2 = 4.903325 m`）。② 收敛阶：步长 20/10/5/2.5 ms
误差 1.43e-8/9.04e-10/5.68e-11/3.56e-12，拟合阶 **3.994**（§4.2）——这一层最能说明"真的是 RK4"。
③ 守恒律：无力矩旋转 10 s 角动量漂移 **1.630e-8**、转动动能 **1.879e-10**（§3）。
④ 量级对标真实机型：悬停 **180.5 W / 10.89 A / 21.9 min**，真实 F450 级是 11–15 A、20–25 min（§6.1）；
盘载荷 71.4 N/m²、悬停转速 6264 RPM（§6.3）。另外混控矩阵往返 **8.882e-16 N**（§4.4）。

### Q2「为什么不用 Gazebo / AirSim，非要自己写内核？」

答：不是替代关系，补的是「零安装 + 可评测」这条缝（`docs/README.md §8`）。三点差异：
① 安装——本项目只需 Node + pnpm，`pnpm install` 即用；Gazebo 要 ROS 与图形栈，AirSim 要 Unreal 工程。
② 确定性契约——同 seed 逐位复现由测试锁定（`sim.test.ts · 验收：含风全模型同 seed 两次轨迹逐位相同，异 seed 不同`）；
Gazebo 需要 lockstep 配置且逐位一致不是它的契约，AirSim/Webots 未提供该契约。
③ 内置任务评测——六关 × 五分项 0–100 + 双口径判据是平台能力，其他三者需自写。
同时坦白：气动与传感器保真度我们低于 Gazebo（二阶阻力、AABB 世界、无桨叶挥舞、未接 WMM），
动态障碍与曲面地形物理**未实现**。

### Q3「怎么证明你能接真实飞控生态，不是自说自话？」

答：两级证据。① 离线字节级：十类消息每类一条 `…：pymavlink golden 字节` 测试，编码输出与 pymavlink
完全相同（命令 `node --test packages/protocol/dist/**/*.test.js`，`packages/protocol` 共 30 项测试）。
② 在线真机：`docs/qgc-acceptance.md`（2026-11-25，QGC `v5.2.0-dev-251-g19e4246b2`）——Mode B 监听 14550、
QGC 绑 14551，日志 `对端上线：sysid=255（127.0.0.1:14551）`；15 s 计数
`{ATTITUDE:250, LOCAL_POSITION_NED:250, GLOBAL_POSITION_INT:125, COMMAND_ACK:3, HEARTBEAT:15}`，
心跳均值间隔 **1.007805 s**，`checksumFailures === 0`；TAKEOFF 后 z **−2.000000 → −3.032298**，
误差 **0.032298 m**。心跳断言 `type=2 / autopilot=12 / mavlink_version=3`。
补一句边界：QGC 地图图标、3D 姿态、推杆响应三项文档标为**需人工目视**，我没做视觉结论。

### Q4「LQR 为什么发散？是不是你实现错了？」

答：恰恰相反，这一条是我对内核有信心最强的证据——发散是**测出来并且解释清楚**的（`packages/control/src/lqr.ts` 头部 JSDoc、
`docs/spec.md §9.4`、`docs/architecture.md §10 R7`）。机理链四步：
① LQR 位置误差→力矩**直接耦合**（k_p_τ ≈ **2.8 N·m/m**），GPS 5 Hz、σ_xy=0.5 m 的定位噪声被直接变成力矩踢
（**0.85 N·m × 0.2 s ÷ J = 5.9 rad/s** 每次）；② 5 Hz 的踢泵浦姿态环（自然频率 ~17 rad/s）→ 速率环饱和
（±1.5 N·m）→ 翻滚坠落（8 s 掉 100 m+，航线偏差 173.7 m）；③ 换成软权重（k_p_τ 降到 **0.076**）后机体改为
**追逐估计噪声**（估计每 0.2 s 挪 ±0.3 m，2 s 横飞 2 m/s）→ 仍翻滚；④ 输出低通、误差前置低通、误差限幅
三种补救全部无效（不稳定性是低频的，滞后只会削弱阻尼）。
关键对照：**同一份 LQR 在真值输入下悬停稳态推力恒等于 mg、力矩≈0**
（`lqr.test.ts:93 · 悬停稳态：推力 ≈ mg，力矩 ≈ 0`，误差 <1e-6 N），Riccati 解 P 对称正定、
线性化符号正确也各有测试；cascade 的真值旁路闭环偏差 0.000 m（验收 ⑥，seed 106）。
所以问题不在矩阵求解或模型写错，而在"线性化 + 高频位置噪声 + 无带宽分离"这个组合本身。
这正说明工业界串级 PID 靠**层级带宽分离**（本项目 0.7→4→5→10 rad/s）+ 四级中间限幅存活的道理。

### Q5「一关的"分数标准差"具体怎么算出来的？」

答：同关卡、同控制器，用种子 1..10 各跑一次完整闭环，每次得到 0–100 总分
（五分项加权：时间/偏差/能耗/碰撞/平滑，权重写在关卡 JSON 里，如 urban-wind 是
`.2/.25/.15/.25/.15`，`packages/mission/levels/urban-wind.json`）。
无风关卡对这 10 个总分求**样本标准差**（n−1），与阈值比较；`SCORE_STABILITY_LIMIT = 10` 是 CLI 出报告的阈值，
`cli.test.ts` 里 hover 仍锁 <5（原判据）。有风关卡不看 std，改判完成率与发散率：
`WIND_COMPLETION_RATE_MIN = 0.9`，发散率定义为炸机或最大偏差 >10 m（`DIVERGENCE_THRESHOLD`），
完成率分母包含发散种子、而均值/标准差只统计未发散种子（`bench.ts` 头部 JSDoc 与表格脚注都注明了这一点）。是不是"有风"由 `isWindDisturbed` 判定：
`|wind.mean| > 0.5 m/s` 或 `turbulenceSigma > 0.3`，严格大于，边界值算无风（`cli.test.ts:168` 锁定）。

### Q6「这个能商用吗？谁会用？」

答：三个可付费场景，成本口径是真实的（`docs/README.md §1`）。① 高校/职教低空经济实训——零安装是硬需求，
机房不需要装 ROS；② 算法团队 CI 回归——确定性 + 无 I/O + seed 注入，适合当基准环境，单步 ≈1.4 µs、
约 360× 实时（`benchmark.md §0`），一百次种子跑几秒；③ 交付前评审材料——六关 × 五分项给出可对比的分数。
要说清商用距离：气动保真度低于 Gazebo、无硬件在环、MAVLink 是子集、性能专项未验收，
所以定位是**算法级验证与培训**，不是型号合格证级的仿真件。

### Q7「只有单机吗？多机能力怎么样？」

答：内核天生支持多机——编排器一次 step 推进场上所有机体，10 架全模型单步 ≈1.4 µs/架、约 360× 实时
（`benchmark.md §0`，测试 `sim.test.ts · 验收：性能单步 < 50µs（10 架无人机全模型，Node）`）。
关卡 `formation`（难度 5）是三机编队，评分对三机逐机打分再取平均，实测均值 88.1、标准差 1.97、
10/10 完成（`pnpm bench`，`packages/mission/levels/formation.json`）。
前端也支持编队槽位起飞（`apps/web` 测试 `initialPosition：编队槽位起飞`）。
边界：机间通信、协同规划与避碰策略目前只有规划层的速度障碍（VO），没有多机通信模型——**规划中**。

### Q8「LLM 生成关卡是不是花架子？去掉它项目还成立吗？」

答：去掉完全成立——主线是内核、协议、评测，LLM 只是关卡输入端（`docs/spec.md §11.8`）。
它的价值不在"会生成 JSON"，而在**零依赖校验器把不可信输入挡在动力学之外**：
路径式错误定位（`(根)`、`[i]`）逐字段校验，几何越界、重量/数量非法、时间不自洽都能报出可定位的中文错误。
调用侧也做了工程约束：走 DashScope OpenAI 兼容 `/chat/completions`、`qwen-plus`，强制工具
`submit_mission{feasible, reason?, level?}`，最多重试 2 次共 3 次，失败回退到 square-01；
**没有 API Key 时不发请求直接回退**，Key 只从环境变量 `DASHSCOPE_API_KEY` 读，不硬编码。
离线可复现演示：`node packages/mission/scripts/llm-demo.mjs`。

### Q9「这些数字是你真跑的还是推算的？」

答：全部实测，且每条都能自己复跑。测试 **355 项全绿**（`pnpm test` → `tests 355 / pass 355 / fail 0`，
分布 sim-core 85、sensors 39、estimation 19、control 37、planning 30、mission 40、protocol 30、
adapters 6、cli 16、server 13、web 核心 40）；覆盖率整体 **97.11%（7648/7876）**、sim-core **98.92%（1095/1107）**
（`pnpm test:coverage` → `coverage/summary.json`，Node 24 内置 lcov，无新增依赖）。
更重要的是**基准有效性自检**：`pnpm selfcheck` 把 `THRUST_COEFFICIENT ×1.1` 注入后测试必须变红
（单桨推力 9.403438 N vs 锚点 8.54858 N），随后逐字节恢复并 SHA-256 比对、复测复绿；若变异后仍全绿脚本自己 exit 1 报「基准无效」。
第一次实现时它**确实报了基准无效**——悬停类测试会随 k_T 反解转速自我补偿，对 k_T 不敏感，
于是补了固定转速推力锚点 `scripts/baseline-k-t.test.mjs`。这段我保留在文档里，因为它是"测试有没有约束力"的直接证据。

### Q10「代码量和工作量有多大？是不是主要靠现成库堆的？」

答：`find packages apps -name '*.ts' -o -name '*.tsx'`（排除 dist/dist-core/node_modules，`wc -l`）
= **17,916 行**，其中非测试 **12,494 行**、测试 **5,422 行**（测试占 30%）。
关键路径没有现成库：物理内核运行时第三方依赖 **0**（`.qoder/rules/aeroforge.md` 约束 2），
MAVLink 手写（`packages/protocol`），EKF 手写（15 维误差状态），NED↔WGS84 只允许在 adapters 一层。
本轮唯一的依赖新增是 eslint + prettier，且 ESLint 10 无内置 TS 规则，
我用仓库已有的 TypeScript compiler API 写了适配层 `scripts/eslint-typescript.mjs`，
没有引入 `@typescript-eslint`；覆盖率也用 Node 内置 reporter，没引 jest/vitest/nyc。

### Q11「和真实 PX4 是什么关系？能替换 PX4 的仿真后端吗？」

答：现在**不能替换**，这点文档写死了（`docs/px4-integration.md §2/§7`）。当前是两种接法：
Mode A 让外部飞控/离线端给我发 `SET_POSITION_TARGET_LOCAL_NED(84)`，我当被控对象；
Mode B 我当 SITL 替身，让 QGC 直连。要让 AeroForge **完整替换** PX4 的物理/传感器后端，
还需要实现 PX4 的 Simulator MAVLink API（TCP 4560 与 lockstep），这条**未实现**。
另外已知差异：只支持 UDP 不监听 TCP/Serial、单远端、签名帧只跳过不验签、
`RC_CHANNELS_OVERRIDE` 可解码但不映射到控制量、ARM 前不推进物理、TAKEOFF 固定 3 m AGL、
`GLOBAL_POSITION_INT` 用平面近似（纬度 1/111320 度/米、经度按 cos(lat0)），适用 ±50 km、|lat0| ≤ 75°。

### Q12「前端在浏览器里跑 200 Hz 物理，性能扛得住吗？」

答：分层回答，并且承认没测完。已实测（`docs/spec.md §13.2/§13.3`、`docs/architecture.md §10 R1`）：
满场景 **36 次 draw calls**（预算 150）、10 架 200 Hz **0 丢步**、单步物理 ≈1.4 µs/架；
架构上物理与相机各占独立 Web Worker，渲染只插值读取、不改仿真状态，这是不丢步的前提。
相机为什么默认关：640×480@30 Hz 单次渲染 **30.5 ms**、占满一核 **91.5%**，
比物理积分贵约 **3500 倍**，所以默认 160×120 并放独立 Worker。
未验收项（**规划中**）：60 fps 稳态、LCP<3 s、10 分钟 heap 增长、移动端 30 fps。
另外要提醒：simplex fBm 地形只用于显示，物理地面固定 `groundHeight=0`，
不能拿视觉地形做碰撞或视觉导航验收。

---

## 4. 证据索引（一页速查）

| 结论                                | 文件                                                                    | 可复跑命令 / 测试名                                                                                                        |
| ----------------------------------- | ----------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------- |
| 轨迹逐位复现（含风全模型）          | `packages/sim-core/src/sim.test.ts`；`docs/benchmark.md §5.1`           | `pnpm test`；`验收：含风全模型同 seed 两次轨迹逐位相同，异 seed 不同`；SHA256 `5b5129d6c4d8b3bb…` 两次一致                 |
| 自由落体 4.9033 m / 相对误差 <1e-12 | `docs/benchmark.md §3/§4.1`                                             | `integrator.test.ts · RK4 自由落体 1s：位移 = g/2 = 4.903325 m（常加速度精确）`                                            |
| 平动收敛阶 3.994、姿态 2.00         | `docs/benchmark.md §4.2/§4.3`                                           | `integrator.test.ts · 变角速率收敛阶 ≥ 1.8`                                                                                |
| 混控往返 8.882e-16 N                | `docs/benchmark.md §4.4`                                                | `quadrotor.test.ts · 混控往返：A⁻¹ 后 A 还原 [T,τ]（误差 < 1e-12）`                                                        |
| 守恒律 1.630e-8 / 1.879e-10         | `docs/benchmark.md §3`                                                  | `integrator.test.ts · 无力矩自由旋转 10s：空间系角动量漂移 < 1e-3…`                                                        |
| Dryden 自相关 5 点吻合（偏差 <1%）  | `docs/benchmark.md §5.4`                                                | `wind.test.ts · Dryden 平稳统计：均值≈0，标准差≈σ（100000 步，V=10，L=50）`                                                |
| 悬停 0.216 m ≈ EKF 0.217 m          | `packages/control/README.md`；`docs/spec.md §9.3`                       | `node --test packages/control/dist/acceptance.test.js`（seed 107–109，验收 ①）                                             |
| 三控制器 0.53 / 0.23 / 173.7 m      | `packages/control/README.md`；`docs/spec.md §9.4`                       | 同上（验收 ⑦）；`acceptance-data/controller-comparison.json`                                                               |
| LQR 发散机理链                      | `packages/control/src/lqr.ts` 头部 JSDoc；`docs/architecture.md §10 R7` | `lqr.test.js`（含真值旁路 <0.01 m 对照）                                                                                   |
| 启动软启动修复（seed 1004）         | `docs/architecture.md §10 R8`；`packages/control/README.md`             | 20 种子复跑：修复前 19/20，修复后 20/20、偏差 0.19 m                                                                       |
| MAVLink golden bytes（10 类）       | `packages/protocol/src/*.test.ts`；`docs/spec.md §12`                   | `node --test packages/protocol/dist/**/*.test.js`；`…：pymavlink golden 字节`                                              |
| QGC 心跳/计数/高度收敛              | `docs/qgc-acceptance.md`                                                | `COUNTS_15S`、`HEARTBEAT_MEAN_INTERVAL_SECONDS 1.007805`、`ALTITUDE_ERROR_METERS 0.032298`、`QGC_PROTOCOL_ACCEPTANCE_PASS` |
| 六关分数与双口径判据                | `docs/spec.md §11.6/§11.7`；`packages/mission/levels/*.json`            | `pnpm bench --out artifacts/bench.json`；`cli.test.ts`（含 std<5 与有风分支）                                              |
| 355 项测试 / 97.11% / 98.92%        | `coverage/summary.json`                                                 | `pnpm test`、`pnpm test:coverage`                                                                                          |
| lint 0 errors / 26 warnings         | `eslint.config.mjs`；`scripts/eslint-typescript.mjs`                    | `pnpm lint`                                                                                                                |
| 基准有效性自检（绿→红→绿）          | `scripts/selfcheck-baseline.mjs`；`scripts/baseline-k-t.test.mjs`       | `pnpm selfcheck`（含 SHA-256 恢复比对）                                                                                    |
| 一键演示三次 exit 0                 | `scripts/demo.ps1`                                                      | `powershell -NoProfile -ExecutionPolicy Bypass -File scripts/demo.ps1`（`NETSTAT_14550_RELEASED`）                         |
| 17,916 / 12,494 / 5,422 行          | `packages/`、`apps/` 源码                                               | `find … -name '*.ts' -o -name '*.tsx' \| xargs wc -l`（排除 dist/node_modules）                                            |
| 前端 36 draw calls / 0 丢步         | `docs/spec.md §13.2/§13.3`                                              | 满场景冒烟（浏览器内 `window.__debug`）                                                                                    |
| 相机成本 30.5 ms / 91.5%            | `docs/architecture.md §3.1/§10 R1`                                      | 性能记录表                                                                                                                 |
| CI（未声称运行）                    | `.github/workflows/ci.yml`                                              | YAML 格式校验（本目录非 git 仓库、无远端）                                                                                 |
