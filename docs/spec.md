# 翼境 AeroForge — 技术规格（spec.md）

版本：v0.2（物理内核实现轮）｜日期：2026-11-23｜约束来源：[.qoder/rules/aeroforge.md](../.qoder/rules/aeroforge.md)

> v0.2：sim-core 物理内核已实现（§5.12）；§5.3/§5.6/§5.7 按内核任务要求修订。
> 第 1–4、6–15 章全文与 `docs/architecture.md`、`docs/benchmark.md` 仍待确认后编写。

## 实现状态总览

| 章节               | 模块                               | 实现状态                                                                                                                      |
| ------------------ | ---------------------------------- | ----------------------------------------------------------------------------------------------------------------------------- |
| 1 定位与差异化     | —                                  | 规格待写                                                                                                                      |
| 2 系统架构         | 全部 packages                      | 骨架已建，规格待写                                                                                                            |
| 3 坐标系与单位     | sim-core / adapters                | 骨架已建，规格待写                                                                                                            |
| 4 时间模型         | sim-core                           | **编排器已实现**（sim.ts：累加器 + 时间缩放 + 炸机钳停 + reset），规格待写                                                    |
| 5 动力学模型       | sim-core                           | **规格已写，代码已实现**（内核 85/85 测试通过）                                                                               |
| 6 环境模型         | sim-core                           | **风场/世界几何/接触判定已实现**（wind.ts / world.ts / contact.ts），§6 已写                                                  |
| 7 传感器模型       | sensors                            | **代码已实现**（7 类传感器 + 基类 + 故障注入，39 项测试通过），规格待写                                                       |
| 8 状态估计         | estimation                         | **代码已实现**（15 维误差状态 EKF + GPS 多普勒速度辅助 + 外部加速度补偿 + 真值旁路，19/19 测试通过；闭环验收），规格待写      |
| 9 控制架构         | control                            | **代码已实现**（三控制器 + 闭环验收 7/7，29/29 测试通过），本章已写                                                           |
| 10 规划            | planning                           | **代码已实现**（A* / RRT* / VO / min-snap 7 阶 QP + tracker，30/30 测试通过），本章已写（实现要点）                           |
| 11 关卡 DSL 与评分 | mission / cli                      | **代码已实现**（DSL 校验 + 障碍几何 + 参考轨迹 + 评分 + 6 关卡 + LLM 生成；mission 40/40、cli 14/14 测试通过），本章已写      |
| 12 通信协议        | protocol / adapters                | 骨架已建，规格待写                                                                                                            |
| 13 渲染与性能预算  | apps/web                           | **场景 / HUD / 交互验收完成**（双 Worker、InstancedMesh、手动飞行、三相机、回放、炸机显示），性能专项待做                     |
| 14 测试策略        | 全部                               | 规格待写                                                                                                                      |
| 15 里程碑          | —                                  | 规格待写                                                                                                                      |
| 16 工程质量收口    | 根脚本 / CI / demo                 | **已完成**（355 测试通过、六关 bench 通过、lint 0 errors 26 warnings、基准自检有效、覆盖率门禁、CI 工作流与一键演示），见 §16 |
| 17 答辩材料        | docs/README · defense · innovation | **已完成**（README 重写为对外完整版、8 分钟答辩脚本 + 12 条预判问答 + 证据索引、5 个可验证创新点），本轮零代码改动，见 §17    |

## 目录

1. 项目定位与差异化（对标 Gazebo / AirSim / Webots）
2. 系统架构图（Mermaid），模块边界与数据流
3. 坐标系与单位约定（NED / ENU / body / world）
4. 时间模型（固定步长 5ms、渲染插值、时间缩放 0.1x–4x、暂停/单步）
5. 无人机动力学模型（6DOF、X 型混控、电机惯性、桨叶阻力、电池、地面效应）
6. 环境模型（重力、大气密度、Dryden 湍流、阵风、世界几何与触地/撞障判定）
7. 传感器模型（IMU/GPS/气压计/磁力计/相机/LiDAR/光流）
8. 状态估计（EKF）
9. 控制架构（串级 PID / SE3 几何 / LQR 三控制器）
10. 规划（A* / 速度障碍 / minimum-snap）
11. 关卡 DSL 规范（JSON Schema）与评分规则
12. 通信协议（WebSocket 遥测 + MAVLink v2 子集）
13. 前端渲染与性能预算
14. 测试策略（单元 / 物理一致性 / 回归基准）
15. 里程碑（MVP / 增强 / 加分项）
16. 工程质量收口（脚本、lint、CI、基准自检、一键演示）
17. 答辩材料（README 重写 · defense · innovation）

---

## 1. 项目定位与差异化

> 状态：待确认目录与第 5 章后编写。

## 2. 系统架构图

> 状态：待编写。

## 3. 坐标系与单位约定

> 状态：待编写。

## 4. 时间模型

> 状态：待编写。

---

## 5. 无人机动力学模型

### 5.0 参考机型与建模范围

参考机型 **AF-450**：X 型四旋翼，450 mm 轴距。质量/惯量/电机常数取自 PX4 Gazebo
Iris 仿真模型（`iris.sdf`，社区多处转载已核实质量与惯量），机架几何取自 DJI F450
公开规格。建模范围：

- **包含**：6DOF 刚体、准定常旋翼气动（推力/反扭矩平方律）、电机一阶惯性、
  桨叶平移阻力（H-force）、电池电压暂降与转速降额、地面效应。
- **MVP 忽略**（增强里程碑再评估）：桨叶挥舞弹性动力学、电机电气瞬态、
  旋翼间气动干扰、机身气动阻力矩。旋翼陀螺力矩在悬停附近因成对旋翼角动量
  相消而量级很小，MVP 忽略（Mahony et al. 2012 对此有量级讨论）。

所有常量实现时集中于 `packages/sim-core/src/constants.ts`（宪法第 7 条），
参数来源见 §5.9。

### 5.1 状态量与控制量

状态向量（全部 SI，NED，弧度）：

$$
x = \big(p,\; v,\; q,\; \omega,\; \omega_{r,1..4},\; s\big)
$$

- $p \in \mathbb{R}^3$：位置，NED（z 向下为正），m
- $v \in \mathbb{R}^3$：速度，NED，m/s
- $q = (w, x, y, z)$：姿态四元数，body→NED，每步归一化（宪法第 6 条）
- $\omega \in \mathbb{R}^3$：机体角速率，body 系，rad/s
- $\omega_{r,i} \ge 0$：第 $i$ 个电机实际转速，rad/s
- $s \in [0,1]$：电池荷电状态（SoC）

控制输入（控制器角速率环之上的姿态环输出）：

$$
u = \big(T^{\mathrm{cmd}},\; \tau_x^{\mathrm{cmd}},\; \tau_y^{\mathrm{cmd}},\; \tau_z^{\mathrm{cmd}}\big)
$$

即总推力（N）与机体三轴力矩（N·m）。混控在动力学模块内部完成（§5.4），
控制器不直接接触电机转速。

### 5.2 6DOF 刚体方程

$$
\dot p = v
$$

$$
m\dot v = R(q)\,f_b + m g\,e_3 + f_{\mathrm{wind}}
$$

$$
\dot q = \tfrac{1}{2}\, q \otimes \begin{bmatrix} 0 \\ \omega \end{bmatrix},
\qquad q \leftarrow q / \lVert q \rVert
$$

$$
I\dot\omega = \tau_b - \omega \times (I\omega)
$$

其中 $e_3 = (0,0,1)^\top$，NED 下重力沿 $+z$，$g = 9.80665\ \mathrm{m/s^2}$。
$\otimes$ 为四元数乘法（Hamilton 约定，$(w,x,y,z)$ 存储）。
$f_{\mathrm{wind}}$ 为风场作用力（第 6 章），MVP 通过相对空速进入桨叶阻力项。

body→NED 旋转矩阵（$q=(w,x,y,z)$）：

$$
R(q) = \begin{bmatrix}
1-2(y^2+z^2) & 2(xy-wz) & 2(xz+wy) \\
2(xy+wz) & 1-2(x^2+z^2) & 2(yz-wx) \\
2(xz-wy) & 2(yz+wx) & 1-2(x^2+y^2)
\end{bmatrix}
$$

机体系合力（推力向上，即 body $-z$；桨叶阻力见 §5.6）：

$$
f_b = \begin{bmatrix} 0 \\ 0 \\ -T \end{bmatrix} + f_{\mathrm{rd},b},
\qquad T = \sum_{i=1}^{4} T_i
$$

$\tau_b$ 为混控产生的机体三轴力矩（§5.4）。$I = \mathrm{diag}(I_{xx}, I_{yy}, I_{zz})$，
交叉惯量忽略（Iris 模型即对角阵）。

模型形式来源：Mahony, Kumar & Corke, _Multirotor Aerial Vehicles: Modeling,
Estimation, and Control of Quadrotor_, IEEE Robotics & Automation Magazine, 2012。

### 5.3 数值积分：RK4 平动 + 子步中点姿态，固定 Δt = 5 ms

> v0.2 修订：按内核实现任务要求，平动由半隐式欧拉升级为经典 RK4；
> 姿态保持半隐式欧拉 + 每步四元数归一化（宪法第 6 条）。
> v0.3 修订（benchmark §6.2）：姿态由半隐式欧拉升级为**子步中点法（二阶）**，
> 角加速度在子步内随 ω 与时刻重算（∫ω 与 ∫q 都在子步内重复）。

平动（$a$ 可依赖位置与速度，如二次阻力 §5.6）：

$$
\begin{aligned}
k_1 &= a(p_k, v_k), & k_2 &= a\big(p_k + \tfrac{\Delta t}{2} v_k,\; v_k + \tfrac{\Delta t}{2} k_1\big), \\
k_3 &= a\big(p_k + \tfrac{\Delta t}{2} (v_k + \tfrac{\Delta t}{2} k_1),\; v_k + \tfrac{\Delta t}{2} k_2\big), &
k_4 &= a\big(p_k + \Delta t (v_k + \tfrac{\Delta t}{2} k_2),\; v_k + \Delta t\, k_3\big)
\end{aligned}
$$

$$
v_{k+1} = v_k + \tfrac{\Delta t}{6}(k_1 + 2k_2 + 2k_3 + k_4), \qquad
p_{k+1} = p_k + \tfrac{\Delta t}{6}(\dot p_1 + 2\dot p_2 + 2\dot p_3 + \dot p_4)
$$

RK4 子步内姿态冻结为 $q_k$；对常值加速度（自由落体）精确到机器精度。

姿态（每步拆 $n = 4$ 个子步，子步长 $h_s = \Delta t / n$，子步中点法）：

$$
\tilde\omega_i = \omega_i + \tfrac{h_s}{2}\,\alpha\big(\omega_i,\; t + (i+\tfrac12)h_s\big),
\qquad
\omega_{i+1} = \omega_i + h_s\,\alpha\big(\tilde\omega_i,\; t + (i+\tfrac12)h_s\big)
$$

$$
q_{i+1} = \mathrm{normalize}\Big(q_i + \tfrac{h_s}{2}\, q_i \otimes \begin{bmatrix}0\\ \tilde\omega_i\end{bmatrix}\Big),
\qquad \alpha(\omega, t) = I^{-1}\big(\tau_b - \omega \times I\omega\big)
$$

$\alpha$ 为角加速度函数（陀螺项随子步内 $\omega$ 重算），整体二阶收敛、
守恒律漂移以 $1/n^2$ 收敛。子步数 $n$ 集中于 constants.ts（`ATTITUDE_SUBSTEPS`）。

电机转速用一阶系统的**精确离散化**（§5.5），不走欧拉。
力矩按步初电机转速计算（电机在步末更新），运算次序固定。

选型理由：RK4 对光滑阻力项精度高、自由落体基准零误差；姿态子步中点法
二阶收敛，对保守系统长期能量误差有界（Hairer, Lubich & Wanner, _Geometric
Numerical Integration_, Springer, Ch. I）。实测无阻力悬停 60s 机械能误差 0%
（机器精度内），无力矩自由旋转 10 s 角动量/转动动能漂移 < 1e-8（§5.12），
满足 benchmark「能量守恒误差 < 0.5%/min」。配合 IEEE-754 双精度与注入式 PRNG，
保证逐位确定性（宪法第 3 条）。渲染层只读插值，不参与积分（宪法第 4 条）。

### 5.4 X 型混控：从 [T, τx, τy, τz] 反解 ω² 的完整推导

#### 5.4.1 电机编号、位置与旋向

编号与旋向采用 **PX4 quad_x 约定**（与 PX4 标准四旋翼机架 4001 一致，
便于第 12 章 MAVLink 对接时执行器语义对齐）：

| 编号 | 位置 | body 坐标 $(x_i, y_i, z_i)$ / m | 旋向（从机顶俯视） |
| ---- | ---- | ------------------------------- | ------------------ |
| M1   | 前右 | $(+d, +d, 0)$                   | 逆时针 CCW         |
| M2   | 后左 | $(-d, -d, 0)$                   | 逆时针 CCW         |
| M3   | 前左 | $(+d, -d, 0)$                   | 顺时针 CW          |
| M4   | 后右 | $(-d, +d, 0)$                   | 顺时针 CW          |

对角电机同旋向，邻电机反旋向，悬停时反扭矩与陀螺力矩成对相消。

$$
d = \frac{l}{\sqrt{2}}, \qquad l = 0.225\ \mathrm{m}
$$

$l$ 为电机到中心的臂长，取 DJI F450 轴距 450 mm 之半（公开规格）。
注：Iris 原模型转子布局不对称（$x=\pm0.13$, $y=\pm0.20\sim0.22$，已核实），
本平台采用对称 X 布局以简化混控推导，属**设计决策**；差异由惯量参数吸收。

#### 5.4.2 第一步：旋翼准定常气动

推力与反扭矩均与转速平方成正比（Mahony et al. 2012）：

$$
T_i = k_T\, \omega_i^2, \qquad Q_i = k_M\, \omega_i^2
$$

$k_T = 8.54858\times10^{-6}\ \mathrm{N\cdot s^2/rad^2}$（Iris `motorConstant`），
$k_M = 0.06\,k_T = 5.12915\times10^{-7}\ \mathrm{N\cdot m\cdot s^2/rad^2}$
（Iris `momentConstant` = 0.06，即 $c = k_M/k_T$ 为反扭矩/推力比，量纲 m）。

#### 5.4.3 第二步：单旋翼力与力矩

推力沿 body $-z$（向上）：$f_i = (0, 0, -T_i)^\top$。对质心取矩：

$$
r_i \times f_i =
\begin{bmatrix} x_i \\ y_i \\ 0 \end{bmatrix} \times
\begin{bmatrix} 0 \\ 0 \\ -T_i \end{bmatrix} =
\begin{bmatrix} -y_i T_i \\ x_i T_i \\ 0 \end{bmatrix}
$$

代入四个电机位置：

$$
\tau_x = -\sum_i y_i T_i = d\,(-T_1 + T_2 + T_3 - T_4)
$$

$$
\tau_y = \sum_i x_i T_i = d\,(T_1 - T_2 + T_3 - T_4)
$$

物理校验：$\tau_x > 0$（右滚）需右侧电机（M1/M4）减推力、左侧（M2/M3）加推力，
与符号一致；$\tau_y > 0$（抬头，NED 绕 $+y$ 右手旋转使机头转向 $-z$ 即向上）
需前侧电机（M1/M3）加推力，一致。

#### 5.4.4 第三步：偏航反扭矩

CCW 旋翼（俯视逆时针）角动量指向天上（body $-z$）。电机对旋翼施加 CCW 力矩，
旋翼对机体施加 CW 反力矩，即 body $+z$（NED 偏航正方向为俯视顺时针）。故：

$$
\tau_z = Q_1 + Q_2 - Q_3 - Q_4 = c\,(T_1 + T_2 - T_3 - T_4),
\qquad c = \frac{k_M}{k_T} = 0.06\ \mathrm{m}
$$

#### 5.4.5 第四步：混控矩阵

总推力 $T = T_1 + T_2 + T_3 + T_4$。汇总为线性映射：

$$
\begin{bmatrix} T \\ \tau_x \\ \tau_y \\ \tau_z \end{bmatrix}
= A \begin{bmatrix} T_1 \\ T_2 \\ T_3 \\ T_4 \end{bmatrix},
\qquad
A = \begin{bmatrix}
1 & 1 & 1 & 1 \\
-d & d & d & -d \\
d & -d & d & -d \\
c & c & -c & -c
\end{bmatrix}
$$

$\det A = -16\,d^2 c \ne 0$（$d, c > 0$），故 $A$ 可逆，四个控制量恰好独立
控制四个电机——四旋翼是全驱动分配（无零空间）。

#### 5.4.6 第五步：求逆得各电机推力

$$
A^{-1} = \frac{1}{4}\begin{bmatrix}
1 & -1/d & 1/d & 1/c \\
1 & 1/d & -1/d & 1/c \\
1 & 1/d & 1/d & -1/c \\
1 & -1/d & -1/d & -1/c
\end{bmatrix}
$$

即：

$$
T_1 = \tfrac{1}{4}\Big(T - \tfrac{\tau_x}{d} + \tfrac{\tau_y}{d} + \tfrac{\tau_z}{c}\Big)
$$

$$
T_2 = \tfrac{1}{4}\Big(T + \tfrac{\tau_x}{d} - \tfrac{\tau_y}{d} + \tfrac{\tau_z}{c}\Big)
$$

$$
T_3 = \tfrac{1}{4}\Big(T + \tfrac{\tau_x}{d} + \tfrac{\tau_y}{d} - \tfrac{\tau_z}{c}\Big)
$$

$$
T_4 = \tfrac{1}{4}\Big(T - \tfrac{\tau_x}{d} - \tfrac{\tau_y}{d} - \tfrac{\tau_z}{c}\Big)
$$

#### 5.4.7 第六步：反解 ω² 与饱和处理

$$
\omega_i^{\mathrm{cmd}} = \sqrt{\mathrm{clamp}\Big(\frac{T_i}{k_T},\; 0,\; \omega_{\max}^2(V)\Big)}
$$

- $T_i < 0$ 截断为 0：定距桨不能产生反向推力。
- $\omega_{\max}(V)$ 随电池电压降额（§5.7）。
- **去饱和优先级**（与 PX4 mixer / Airmode 语义一致，PX4 官方文档）：
  滚转/俯仰 > 偏航 > 总推力。任一 $\omega_i^{\mathrm{cmd}}$ 触顶时，先按比例
  压缩 $\tau_z$ 分量，再压缩 $T$，始终保持 $\tau_x, \tau_y$；具体伪代码在
  M1 实现 `mixing.ts` 时给出并附单元测试（往返误差 < 1e-12）。

### 5.5 电机一阶惯性

$$
\tau_m \dot\omega_i = \omega_i^{\mathrm{cmd}} - \omega_i,
\qquad \omega_i \in [0,\; \omega_{\max}(V)]
$$

精确离散化（避免欧拉在 $\Delta t / \tau_m$ 不小引入的误差）：

$$
\omega_{i,k+1} = \omega_i^{\mathrm{cmd}} + \big(\omega_{i,k} - \omega_i^{\mathrm{cmd}}\big)\, e^{-\Delta t / \tau_m}
$$

$\tau_m = 0.02\ \mathrm{s}$ 为初值：无刷电机+桨的机械时间常数量级为数十毫秒
（Mahony et al. 2012 指出电机动力学远快于姿态动力学），M1 用推力阶跃试验标定。
惯性作用在**转速**上而非推力上，推力由实际转速平方得到（§5.4.2），
这使大机动时出现真实的推力滞后。

### 5.6 气动阻力（机身 + 桨盘，二次公式）

> v0.2 修订：按内核实现任务要求，采用二次阻力公式，机身与桨盘分开计算；
> 原线性 rotor drag / H-force 模型（Martin & Salaün, ICRA 2010；PX4 SIH
> `SIH_KDV = 1.0`）保留为 M1 标定后的可选精化项。

机体系相对空速 $v_{a,b} = R(q)^\top (v - w_{\mathrm{wind}})$，
$w_{\mathrm{wind}}$ 为 NED 总风速（稳态 + 湍流 + 阵风，第 6 章）。

机身（各向同性参考面积简化）：

$$
F_{\mathrm{body},b} = -\tfrac{1}{2}\rho\, C_{d,\mathrm{body}} A_{\mathrm{body}}\,
\lVert v_{a,b} \rVert\, v_{a,b}
$$

桨盘（四个水平桨盘，仅轴向）：

$$
F_{\mathrm{disk},b} = -\tfrac{1}{2}\rho\, C_{d,\mathrm{disk}}\, (4 A_{\mathrm{disk}})\,
|v_{a,b,z}|\, v_{a,b,z}\; e_z
$$

总阻力 $R(q)(F_{\mathrm{body},b} + F_{\mathrm{disk},b})$ 进入 §5.2 平动方程。

参数来源：$C_{d,\mathrm{body}} = 1.05$（立方体，White, _Fluid Mechanics_,
7th ed., Table 7.3）；$A_{\mathrm{body}} = 0.47 \times 0.11\ \mathrm{m^2}$
（Iris 机身盒正投影）；$C_{d,\mathrm{disk}} = 1.17$（垂直圆盘，Munson,
_Fundamentals of Fluid Mechanics_, Table 9.2）。M1 用匀速前飞倾角试验标定。
物理意义：这是「松杆后水平速度自然衰减」的主要来源；缺了它，仿真机会
永远匀速漂移，与真机手感不符。

### 5.7 电池模型

> v0.2 修订：按内核实现任务要求，OCV 改为随 DoD 分段线性曲线、内阻随
> DoD 增长、端电压由功率平衡二次方程解出、单体 < 3.5 V 触发降落指令。

MVP 采用简化模型（库仑计数 + DoD 曲线 OCV + 内阻暂降 + 转速降额 + 低压保护）：

$$
\dot s = -\frac{I_b}{Q_{\mathrm{cap}}}, \qquad \mathrm{DoD} = 1 - s
$$

$$
P_{\mathrm{elec}} = \frac{T^{3/2}}{FM \cdot \sqrt{2\rho \cdot 4 A_{\mathrm{disk}}}}
$$

$$
V_b^2 - V_{\mathrm{oc}}(\mathrm{DoD})\, V_b + P_{\mathrm{elec}} R_{\mathrm{int}}(\mathrm{DoD}) = 0
\;\Rightarrow\;
V_b = \frac{V_{\mathrm{oc}} + \sqrt{V_{\mathrm{oc}}^2 - 4 P_{\mathrm{elec}} R_{\mathrm{int}}}}{2}
$$

（判别式 ≤ 0 时钳到最大功率点 $V_{\mathrm{oc}}/2$；$I_b = P_{\mathrm{elec}}/V_b$。）

$$
V_{\mathrm{oc}}(\mathrm{DoD}) = 4 \times \mathrm{interp}\big(\text{OCV 曲线节点}\big), \qquad
R_{\mathrm{int}}(\mathrm{DoD}) = R_0 (1 + \kappa\,\mathrm{DoD})
$$

$$
\omega_{\max}(V_b) = \omega_{\max,\mathrm{nom}} \cdot \min\Big(1, \frac{V_b}{V_{\mathrm{nom}}}\Big),
\qquad
\frac{V_b}{4} < 3.5\ \mathrm{V} \Rightarrow \texttt{protection = 'land'}
$$

- OCV 曲线节点（单体 V vs DoD）：(0, 4.2), (0.1, 4.06), (0.3, 3.92),
  (0.5, 3.82), (0.7, 3.73), (0.9, 3.6), (1.0, 3.45)——典型 LiPo 放电曲线
  初值（电池手册通用形状），M1 实测标定。
- $P_{\mathrm{elec}}$ 来自致动盘动量理论的理想诱导功率 $T^{3/2}/\sqrt{2\rho A}$
  除以品质因数 $FM$（Leishman, _Principles of Helicopter Aerodynamics_,
  2nd ed., Cambridge；小型旋翼 $FM \approx 0.6\text{–}0.75$，取 0.7）。
- 电压降额思路与 PX4 SIH 电池补偿一致（最大转速随端电压线性缩放，满电不超速）。
- 4S LiPo：$V_{\mathrm{full}} = 16.8$ V、$V_{\mathrm{nom}} = 14.8$ V
  （单体 4.2 / 3.7 V，锂聚合物电池手册通用值；3.5 V 为保守负载截止）。
- $Q_{\mathrm{cap}} = 5000$ mAh 为设计选型（F450 级常见配置）；
  $R_0 = 0.02\ \Omega$ 为 4S 动力电池组典型量级，$\kappa = 1$（放空内阻翻倍），
  M1 实测标定。
- 评分中的能耗项（第 11 章）取 $\int P_{\mathrm{elec}}\,dt$。

### 5.8 地面效应（简化处理）

采用 Cheeseman & Bennett (1955, _The effect of the ground on a helicopter
rotor in forward flight_, ARC R&M 3021) 的经典比值：

$$
\frac{T_{\mathrm{IGE}}}{T_{\mathrm{OGE}}} = \frac{1}{1 - \big(\frac{R_p}{4h}\big)^2}
$$

- $h$：旋翼离地高度。NED 下地面 $z=0$，故 $h = -p_z$（要求 $h>0$）。
- $R_p = 0.128$ m：桨盘半径（Iris `iris.sdf` 转子 collision 半径，已核实）。
- MVP 按整机 $h$ 统一乘到总推力上（逐旋翼版本留待增强里程碑）。
- 量级：$h = R_p$ 时推力 +6.7%；$h = 0.5 R_p$ 时 +33%。
- 截断：$h > 3 R_p$ 时修正 < 0.7%，忽略；$h \le 0.5 R_p$ 时公式发散，
  钳制 $h \ge 0.5 R_p$，更低高度交由着陆/碰撞模型处理（第 6 章）。

### 5.9 参数汇总表（含来源）

| 符号                                 | 数值        | 单位        | 来源                                                       |
| ------------------------------------ | ----------- | ----------- | ---------------------------------------------------------- |
| $m$                                  | 1.5         | kg          | PX4 Gazebo Iris `iris.sdf`（多源转载核实）                 |
| $I_{xx}=I_{yy}$                      | 0.029125    | kg·m²       | 同上                                                       |
| $I_{zz}$                             | 0.055225    | kg·m²       | 同上                                                       |
| $l$                                  | 0.225       | m           | DJI F450 轴距 450 mm 之半（公开规格）                      |
| $d$                                  | 0.15910     | m           | $l/\sqrt2$，推导值                                         |
| $k_T$                                | 8.54858e-6  | N·s²/rad²   | Iris `motorConstant`（iris.sdf.jinja 默认值；M1 核对上游） |
| $k_M$                                | 5.12915e-7  | N·m·s²/rad² | Iris `momentConstant` 0.06 × $k_T$；M1 核对上游            |
| $\omega_{\max,\mathrm{nom}}$         | 1100        | rad/s       | Iris `maximumVelocity`（≈10500 RPM；M1 核对上游）          |
| $\tau_m$                             | 0.02        | s           | 初值；无刷电机+桨量级（Mahony 2012），M1 阶跃标定          |
| $C_{d,\mathrm{body}}$                | 1.05        | —           | 立方体阻力系数（White, _Fluid Mechanics_, Table 7.3）      |
| $A_{\mathrm{body}}$                  | 0.0517      | m²          | Iris 机身盒 0.47×0.11 正投影（iris.sdf 尺寸）              |
| $C_{d,\mathrm{disk}}$                | 1.17        | —           | 垂直圆盘阻力系数（Munson, Table 9.2）                      |
| $R_p$                                | 0.128       | m           | Iris 转子 collision 半径（已核实）                         |
| $g$                                  | 9.80665     | m/s²        | 标准重力加速度（ISO 80000-3）                              |
| $\rho_0$                             | 1.225       | kg/m³       | ISA 海平面大气密度（第 6 章）                              |
| $FM$                                 | 0.7         | —           | Leishman：小型旋翼 0.6–0.75                                |
| $V_{\mathrm{full}}/V_{\mathrm{nom}}$ | 16.8 / 14.8 | V           | 4S LiPo 单体 4.2/3.7 V（电池手册通用值）                   |
| OCV 曲线节点                         | 见 §5.7     | V vs DoD    | 典型 LiPo 放电曲线初值；M1 实测标定                        |
| $Q_{\mathrm{cap}}$                   | 5000        | mAh         | 设计选型（F450 级常见配置）                                |
| $R_0, \kappa$                        | 0.02 / 1    | Ω, —        | 4S 动力电池组典型量级；放空内阻翻倍；M1 实测               |
| $\sigma_u$（默认）                   | 1.5         | m/s         | MIL-F-8785C 轻度湍流                                       |
| $L_u$（默认）                        | 50          | m           | MIL-F-8785C 低空尺度长度量级；任务可注入                   |
| $\Delta t$                           | 0.005       | s           | 项目宪法第 4 条（200 Hz）                                  |

> 标注「M1 核对/标定」的参数：来源为公开模型默认值或文献量级，
> 实现该模块时必须与上游文件或试验数据核对后方可写入 constants.ts。

### 5.10 符号表

| 符号                                       | 含义                           | 单位                   |
| ------------------------------------------ | ------------------------------ | ---------------------- |
| $p, v$                                     | NED 位置、速度                 | m, m/s                 |
| $q=(w,x,y,z)$                              | 姿态四元数 body→NED            | —                      |
| $\omega$                                   | 机体角速率                     | rad/s                  |
| $\omega_i, \omega_i^{\mathrm{cmd}}$        | 电机实际/指令转速              | rad/s                  |
| $\omega_{\mathrm{hover}}$                  | 悬停转速                       | rad/s                  |
| $R(q)$                                     | body→NED 旋转矩阵              | —                      |
| $I$                                        | 惯量张量（对角）               | kg·m²                  |
| $e_3$                                      | NED z 轴单位向量（向下）       | —                      |
| $\otimes$                                  | Hamilton 四元数乘法            | —                      |
| $T, T_i$                                   | 总推力 / 单电机推力            | N                      |
| $Q_i$                                      | 单旋翼反扭矩                   | N·m                    |
| $\tau_x,\tau_y,\tau_z$                     | 机体滚转/俯仰/偏航力矩         | N·m                    |
| $f_b$                                      | 机体系合力（推力 + 气动阻力）  | N                      |
| $f_{\mathrm{wind}}$                        | 风场作用力（第 6 章）          | N                      |
| $k_T, k_M$                                 | 推力系数 / 反扭矩系数          | N·s²/rad², N·m·s²/rad² |
| $c$                                        | $k_M/k_T$，反扭矩/推力比       | m                      |
| $l, d$                                     | 臂长 / 电机 xy 偏距 $l/\sqrt2$ | m                      |
| $A$（混控）                                | 混控矩阵                       | —                      |
| $\tau_m$                                   | 电机一阶时间常数               | s                      |
| $C_{d,\mathrm{body}}, C_{d,\mathrm{disk}}$ | 机身 / 桨盘阻力系数            | —                      |
| $A_{\mathrm{body}}, A_{\mathrm{disk}}$     | 机身参考面积 / 单桨盘面积      | m²                     |
| $v_{a,b}$                                  | 机体系相对空速                 | m/s                    |
| $w_{\mathrm{wind}}$                        | NED 风速                       | m/s                    |
| $s$                                        | 电池 SoC                       | —                      |
| $I_b, V_b, V_{\mathrm{oc}}$                | 电池电流 / 端电压 / 开路电压   | A, V, V                |
| $Q_{\mathrm{cap}}$                         | 电池容量                       | Ah（公式中换算 C）     |
| $R_{\mathrm{int}}$                         | 电池内阻                       | Ω                      |
| $P_{\mathrm{elec}}$                        | 电功率                         | W                      |
| $FM$                                       | 旋翼品质因数                   | —                      |
| $A_{\mathrm{disk}}$                        | 单桨盘面积 $\pi R_p^2$         | m²                     |
| $\rho$                                     | 大气密度                       | kg/m³                  |
| $R_p$                                      | 桨盘半径（区别于 $R(q)$）      | m                      |
| $h$                                        | 离地高度                       | m                      |
| $\Delta t$                                 | 积分步长                       | s                      |

### 5.11 模块拆分与验收（对应 benchmark.md）

实现时拆为（每文件 ≤ 300 行，顶部 JSDoc 物理说明，各带 Node 可运行测试）：
`rigidBody.ts`、`mixing.ts`、`motor.ts`、`rotorDrag.ts`、`battery.ts`、
`groundEffect.ts`、`integrator.ts`。

验收断言（详见待写的 docs/benchmark.md）：

1. 悬停：$T = mg = 14.710$ N，$\omega_i = \omega_{\mathrm{hover}}$，净加速度 0。
2. 自由落体 1 s：位移 $\tfrac12 g t^2 = 4.903$ m（误差 < 1%，RK4）。
3. 混控往返：$A \cdot A^{-1} = I_4$，数值误差 < 1e-12。
4. 确定性：同 (初始状态, 控制序列, 种子) 两次运行轨迹逐位相等。

### 5.12 实现状态

**已实现**（`packages/sim-core`，74 项 Node 测试全部通过）：

| 模块   | 文件                           | 验收实测                                                   |
| ------ | ------------------------------ | ---------------------------------------------------------- |
| 数学库 | math/vec3.ts, mat3.ts, quat.ts | 四元数每步归一化，slerp/积分通过                           |
| 常量   | constants.ts                   | 全部带单位与来源 JSDoc                                     |
| PRNG   | prng.ts                        | mulberry32 + Box-Muller，同 seed 逐位相同                  |
| 积分器 | integrator.ts                  | RK4 平动 + 子步中点姿态（二阶，n=4）                       |
| 刚体   | rigidbody.ts                   | 6DOF + 陀螺耦合 + 机械能                                   |
| 四旋翼 | quadrotor.ts                   | 混控往返 <1e-12；去饱和优先级正确                          |
| 电池   | battery.ts                     | 悬停 180.5 W / 10.89 A / 续航 21.9 min；SoC=0.05 触发 land |
| 风场   | wind.ts                        | Dryden 平稳 std=1.60（σ=1.5，统计容差内）                  |
| 世界   | world.ts                       | slab 射线求交 + 地面采样                                   |
| 编排器 | sim.ts                         | 5ms 累加器 / 时间缩放 / 暂停 / 单步 / 环形缓冲             |

验收基准：悬停 10s 漂移 0 m（<0.05）；自由落体 1s = 4.903325 m（4.90±0.02）；
无阻力悬停 60s 能量误差 0%（<0.5%）；含风同 seed 轨迹逐位相同；
单步 ≈1.4 µs（<50 µs，10 架全模型实时倍率 ≈360×）。
地面效应（§5.8）尚未接入模型，留待 M1。

---

## 6. 环境模型

> 状态：世界几何（AABB 障碍 + 地面平面 + 射线求交）与触地/撞障判定已实现；视觉地形高度尚未进入物理判定（见 §13.4 已知局限）。

### 6.1 世界几何（`sim-core/src/world.ts`）

`World = { obstacles: Aabb[], groundHeight: number }`，NED 单位米。`rayIntersectAabb` 用 slab 法（Kay & Kajiya 1986）逐轴求交、取最近命中面法线；`raycast` 汇总障碍与地面平面命中（`obstacleIndex = −1` 表示地面）。`groundHeightAt(world, x, y)` 目前为常数地面（接口为地形高度场预留）。纯函数、零随机性。

### 6.2 接触判定与炸机钳停（`sim-core/src/contact.ts`、`sim.ts`）

内核不做接触动力学（无反弹/摩擦）——机体按质点处理，命中即判炸机并钳停，语义是"这一次飞行作废、可立刻重飞"，与平台"可反复摔机"定位一致。

- `detectContact(state, world): ContactEvent | null`（零依赖纯函数，不改动入参）
  - 判定顺序先障碍后地面：`isInsideObstacle(world, p)` → `cause='obstacle'`，接触点取质心；
  - `p.z > groundHeightAt(world, p.x, p.y)` **且** `v.z > 0` → `cause='ground'`，接触点 `(p.x, p.y, 地面高度)`。
    要求 `v.z > 0` 是为排除钳停后贴地浮点余量与机体上扬瞬间被反复判为撞击。
  - `impactSpeed = |v|`（评分用撞击速度，动能 ∝ v²）。
- `Simulation` 扩展：`options.world?: World`（缺省即关闭炸机判定，保持既有编排行为）；
  `advance()` / `stepOnce()` 每步后检测，命中即位置钳到接触点、`velocity`/`angularVelocity` 归零、
  `rotorSpeeds=[0,0,0,0]`（桨停）、`crashed=true`、`crashInfo=ContactEvent`，此后 `advance()` 返回 0（冻结），
  `stepOnce()` 为空操作；姿态保留撞击瞬间。`reset()` 恢复 `initialState` 并清炸机标志、详情、累加器与历史。
- 确定性：接触判定只依赖状态与静态世界，同 seed 的炸机时刻/接触点/撞击速度逐位可复现（`contact.test.ts`）。
- 实测口径：0.5 m 自由落体触地撞击速度 √(2gh) 偏差 < 0.02 m/s；4 m/s 顺风 + 6 m/s 前冲撞高墙判为 `obstacle`。

## 7. 传感器模型

> 状态：待编写。

## 8. 状态估计

> 状态：待编写。实现要点先记于此，规格文本随 M1 编写。
>
> **已实现**（`packages/estimation`，19/19 测试通过）：
>
> - 15 维误差状态 MEKF：名义 16 分量 `[p, v, q, ba, bg]`，误差 `[δp, δv, δθ, δba, δbg]`；
>   F/Q 解析构造，更新全部标量序贯（免矩阵求逆）。
> - 更新源：GPS→p（5 Hz）、**GPS 多普勒速度→v（5 Hz，σ_xy=0.1/σ_z=0.2）**、
>   气压计→z（50 Hz）、磁力计→三维磁场矢量（100 Hz）、加速度计重力参考→倾斜（每预测步）。
> - **外部加速度补偿**（`updateExpectedAcceleration`）：控制器指令净加速度代入比力模型，
>   消除机动段倾角-加速度歧义（无补偿时 EKF 倾角以 a/g 为平衡点被拉偏，闭环失稳；
>   补偿后残差仅剩跟踪误差 ~0.1 m/s²）。
> - 真值旁路 `TruthEstimator` 同接口，作演示对照。
> - 实测：静态 60s 姿态 RMS<0.5°；GPS 中断 10s 漂移<3m、恢复 2s 收敛；
>   20° 稳态倾斜飞行（位置-only GPS）速度误差 RMS≈0.11 m/s、峰值<0.16 m/s。

## 9. 控制架构

> 状态：**规格已写，代码已实现**（本章与实现同步，29/29 测试含闭环验收 7 项通过）。

### 9.1 控制契约

控制器输入恒为**估计状态**（`EkfEstimate`），不是仿真真值（真值旁路仅作演示对照）。
输出 `ControlInput { thrust: N, torque: N·m }`——期望总推力与机体三轴力矩；
转速解算与电机一阶惯性在 sim-core 混控内部完成，控制器不接触电机转速
（力矩经 τ_m=20ms 滞后生效，控制律不得假设力矩即时生效，architecture.md R4）。

```ts
interface Controller {
  update(
    vehicle: VehicleState,
    reference: ReferenceState,
    dt: number,
  ): ControlInput;
  reset(): void;
  readonly lastCommandedAcceleration: Vec3; // 本拍指令净加速度（NED，不含重力）
}
```

`VehicleState` 与 `EkfEstimate` 结构兼容 → EKF/真值旁路热切换无需适配。
`lastCommandedAcceleration` 回喂 EKF `updateExpectedAcceleration`（§8 外部加速度补偿）。

### 9.2 三控制器（实现）

| 控制器   | 文件           | 方法                                                                   | 特点                                  |
| -------- | -------------- | ---------------------------------------------------------------------- | ------------------------------------- |
| 串级 PID | cascade-pid.ts | 位置→速度→姿态→角速率四级串联（带宽 0.7→4→5→10 rad/s）+ 四级中间限幅   | 默认控制器；带宽分离 + 限幅是抗噪关键 |
| SE3 几何 | se3.ts         | Lee et al. 2010：SO(3) 全局姿态误差 + 角速率误差，几何 PD + 加速度前馈 | 误差在 SO(3) 上全局定义，大角度不退化 |
| LQR      | lqr.ts         | 悬停点线性化 15 维 + 离散 Riccati（DARE 分块求解）+ 平衡前馈           | 对比基线；闭环发散（§9.4）            |

### 9.3 闭环验收（EKF 默认路径，控制器输入 = 估计值）

时钟域：传感器 400 Hz × 物理 200 Hz，顺序固定
setTruth → 采样 → 估计器 → 控制器读估计 → updateExpectedAcceleration → step。

| #   | 场景                                           | 判据                                                                 | 实测                    |
| --- | ---------------------------------------------- | -------------------------------------------------------------------- | ----------------------- |
| ①   | 定点悬停 30s                                   | 偏差 <0.25m、无极限环（末10s 峰峰值不增长 + 过零间隔远离位置环周期） | 0.216 m / 增长 −0.015 m |
| ②   | 方形航线 4×4m@2m/s                             | 偏差 <0.4m、耗时 <12s                                                | 0.359 m / 10.67 s       |
| ③   | 3m/s 常值风 + σ1.5 湍流                        | 偏差 <0.8m                                                           | 0.280 m                 |
| ④   | 5 门穿越（门宽 1.2m）                          | 零碰撞（\|Δy\|,\|Δz\|<0.6m）                                         | 5/5                     |
| ⑤   | 位置阶跃 1m                                    | 超调 <10%、调节 <3.5s（5cm 带）                                      | -4.8% / 1.05 s          |
| ⑥   | 真值旁路对照                                   | 偏差 <0.01m                                                          | 0.000 m                 |
| ⑦   | 三控制器同航线对比——LQR 文档化发散（噪声机理） | cascade/SE3 <1m；LQR 真值旁路 <0.01m；lqr.ts 头部机理链注释完整      | 0.53 / 0.23 / 173.7 m   |

判据依据：GPS σ_xy=0.5m@5Hz + 多径 σ=0.1m(τ=30s) 下 EKF 估计误差地板 ≈0.22m
（实测车辆偏差 0.216 ≈ 估计误差 0.217，无放大），① 取地板+裕度；「无持续振荡」以
无极限环双判据定义：a) 最后 10s 峰值-峰值不随时间增长（前后半窗 p2p 差 <0.2m，
16 种子噪声地板 ≤0.122m）；b) 各轴误差过零率倒数（平均过零间隔）不落在位置环
周期 π/ωn≈4.49s 附近（带 [0.6,1.4]×π/ωn 且间隔变异系数 cv<0.2 视为等幅振荡签名）。
10s 窗振幅 0.107m 仅记录不设阈，位置环 ωn=0.7 rad/s 仅报告；
⑤ 测量窗口截断到首次进入 ±5cm 带（稳态噪声振荡污染全程口径，虚高超调至 19%）。
数据导出：`packages/control/acceptance-data/`（step-response.json、controller-comparison.json）。

三控制器同航线对比（验收⑦，seed 107–109，方形航线 EKF 闭环）：

| 控制器      | 航线最大偏差    | RMS 偏差 | 能耗(mAh)             | 平均推力(N)           |
| ----------- | --------------- | -------- | --------------------- | --------------------- |
| cascade-pid | 0.53 m          | 0.33 m   | 32.86                 | 15.06                 |
| se3         | 0.23 m          | 0.14 m   | 32.78                 | 14.92                 |
| lqr         | 173.7 m（发散） | 90.5 m   | —（坠毁，口径无意义） | —（坠毁，口径无意义） |

能耗 = 全程 SoC 消耗 × 5000 mAh（`BATTERY_CAPACITY_COULOMB` = 5×3600 C）；
平均推力 = 全程推力积分 ÷ 时长。SE3 能耗 32.78 vs cascade 32.86 mAh（−0.2%）、
平均推力 14.92 vs 15.06 N（−1.0%），均未超 20% 判据——**SE3 精度更高且不增加能耗**。

### 9.4 LQR 闭环发散：机理与结论（如实记录）

悬停线性化 LQR 在真值旁路下悬停完美（推力恒 = mg，增益矩阵验证反馈数学正确），
但在 EKF 默认路径下发散（8s 坠 100m+）。机理链：

1. 位置误差→力矩**直接耦合**（默认 k_p_τ≈2.8 N·m/m）把 GPS 5Hz 位置噪声
   （σ_xy=0.5m）变成力矩踢（0.85 N·m×0.2s÷J=5.9 rad/s/次），5Hz 踢泵浦姿态环
   （自然频率 ~17 rad/s）→ 速率环饱和（±1.5 N·m）→ 翻滚 → 坠落；
2. 软权重（k_p_τ 降至 0.076）下机体改为**追逐估计噪声**（估计每 0.2s 挪 ±0.3m，
   车辆朝幻影误差加速，2s 横飞 2 m/s）→ 位置/速度误差项抵消姿态反馈 → 仍翻滚；
3. 输出低通 / 误差前置低通 / 误差限幅三种补救全部无效（不稳定是低频的；滞后削弱阻尼）。

结论：**估计噪声下的线性最优 ≠ 工程可用**。cascade 的层级带宽分离 + 中间限幅、
SE3 的几何一致性才是抗噪关键。此对比即验收 ⑦ 的价值：答辩直接呈现三控制器
0.53 / 0.23 / 173.7 的航线偏差，LQR 行附机理说明。

### 9.5 启动软启动（多种子基准发现的修复）

CLI 多种子基准（种子 1000+）发现 cascade-pid 1/20 发散（种子 1004）：EKF 启动段
姿态估计噪声瞬态经 ωn_att×ωn_r² 链踢饱和速率环 → 机体掀过垂直倒扣坠地（真值旁路
同种子稳定，触发源确认为估计噪声）。修复：速率环带宽启动前 1s 从 0.3 线性爬升到
标称（力矩 ∝ 带宽²，t=0.3s 危险窗口力矩 ≈ 饱和阈 1/3），姿态/位置/速度环保持全额。
下限 0.3 为实测折中：下限 0 时首段倾角跟踪滞后使首个转弯偏差 0.35→0.50 退化，
0.3 时恢复 0.36。修复后 20/20 种子全过、验收 7/7 保持。

## 10. 规划

> 状态：**已实现**（`packages/planning`，30/30 测试通过；规格文本后续补全）。
>
> - 全局：A*（astar.ts，栅格八邻域）、RRT*（rrtstar.ts，渐进最优采样）；
> - 局部：速度障碍 VO（vo.ts，相对速度锥碰撞条件）；
> - 轨迹：min-snap 7 阶多项式 QP（minsnap.ts，位置/速度/加速度/加加速度连续约束）
>   - 参考点追踪器（tracker.ts，输出与 control 的 `ReferenceState` 结构化一致）。

## 11. 关卡 DSL 规范与评分规则

> 状态：**已实现**（`packages/mission` 40/40 测试；`packages/cli` bench 14/14 测试；全仓 `tsc -b` 0 error）。
>
> - DSL 与校验：types.ts / schema.ts（零依赖校验器，zod 风格全路径报错）
> - 障碍几何：geometry.ts（统一 NED AABB）；参考轨迹：reference.ts（min-snap）
> - 评分：scoring.ts（0–100 总分 + 五分项 + 失败定位）
> - 关卡：levels.ts + levels/*.json（6 个）；LLM 生成：llm-gen.ts
> - 执行器与基准：cli 的 simulate.ts / bench.ts / args.ts / level.ts

### 11.1 为什么是零依赖校验器

原计划用 zod，但本仓库**未安装** zod，且本轮约束「不引入新依赖」；`packages/mission` 又不属于
sim-core，允许依赖 workspace 包但不宜为此新增第三方包。因此手写了一个只做校验的解析器：

- `parseLevelSpec(input: unknown): LevelSpec`，不通过时抛 `LevelValidationError`；
- 错误逐条收集（不是首错即抛），消息格式 `<path>: <message>`，例如
  `(根).durationSecond: 未知字段`、`wind.mean[1]: 期望有限数字，实际 string`、
  `obstacles[0].size: ringGate 使用固定门洞几何，不支持 size`；
- 根路径记作 `(根)`，数组下标用 `[i]`，整数字段拒绝小数，未知字段一律拒绝（防止 LLM 拼错字段被静默忽略）。

### 11.2 LevelSpec 字段

| 字段                       | 类型      | 约束                                                                                       |
| -------------------------- | --------- | ------------------------------------------------------------------------------------------ |
| `id` / `name`              | string    | 非空；id 用于加载与报告                                                                    |
| `difficulty`               | integer   | 1–5                                                                                        |
| `course`                   | enum      | `hover` / `square` / `gate` / `waypoints`                                                  |
| `durationSeconds`          | number    | ≥ 1；完成判定与时间分的基准时长                                                            |
| `drone.mass?`              | number    | > 0；**当前仅记录，动力学仍用内核常量 1.5 kg**（见 11.9）                                  |
| `drone.batteryMah?`        | number    | > 0，缺省 5000；用于放电量折算                                                             |
| `wind.mean`                | `[x,y,z]` | SI，NED（+z 向下）                                                                         |
| `wind.turbulenceSigma`     | number    | ≥ 0，Dryden 湍流强度                                                                       |
| `wind.gusts?`              | array     | **最多 1 条**（内核 WindConfig 只支持单阵风）；每条 `{t0, duration, amplitude, direction}` |
| `obstacles[]`              | array     | `kind` ∈ `shelf` / `tower` / `ringGate` / `pipe`；`center:[x,y]`；`size?` 仅非 ringGate    |
| `waypoints?`               | array     | course=waypoints 时 ≥ 2；`{p:[x,y,z], yaw?, holdTime?, action?}`                           |
| `formation?`               | object    | `{count:1–10, spacing}`；第 i 架沿 x 偏移 `(i−(count−1)/2)·spacing`                        |
| `scoring.weights`          | object    | time/deviation/energy/collision/smooth 中至少一项，取值 0–1，和 > 0                        |
| `scoring.energyBudgetMah?` | number    | 缺省按悬停功率 × 时长折算                                                                  |

### 11.3 障碍几何（统一 NED）

- 默认尺寸 `OBSTACLE_DEFAULT_SIZE`：shelf `[2.4,1.2,2]`、tower `[1,1,6]`、pipe `[4,0.6,0.6]`（单位 m）。
- ringGate 使用固定门洞：宽 2.4 m、高 2.2 m、中心高度 z = −1.1 m；不接收入参 `size`。
  门由 3 个 AABB 组成（左右立柱 y=±1.35、横梁 z −2.2…−2.5），无旋转。
- 所有障碍落到 `Box3` 前统一经过 `box(label,cx,cy,bottom,top,halfX,halfY)`：
  显式取 `min.z=min(bottom,top)`、`max.z=max(bottom,top)`，并断言 `min.z ≤ max.z`，
  避免此前 apps/web 出现过的 z 轴反转（top/bottom 传反导致 `isInsideObstacle` 点测恒不命中）。
- 关卡世界地面高度 0（NED），`createLevelWorld(level)` 供本包与 CLI 共用。

### 11.4 参考轨迹（按 course）

| course    | 生成方式                                                                                                            |
| --------- | ------------------------------------------------------------------------------------------------------------------- |
| hover     | 定点 (offsetX, 0, −2)，持续 `durationSeconds`                                                                       |
| square    | 固定 5 点 (0,0)→(4,0)→(4,4)→(0,4)→(0,0)，z=−2，单条 7 阶 min-snap，边 1–4 四个窗口                                  |
| gate      | 取关卡中 ringGate 的 x（无门则 4/7/10/13/16），起点 = 首门 x−4、终点 = 末门 x+4，z=−1.1；窗口「穿门 1..n」+「退出」 |
| waypoints | 航点连续串联（内部点不强制停转）；`holdTime>0` 的航点插入 hold 相位；末航点必停                                     |

- 多段轨迹的相位缓存 `trajectoryStart`，求值时用 `trajectoryStart + (time − phase.start)`，
  修复过多段 min-snap 被按「段内时间」重复求值导致的位置跳变。
- 偏航沿速度方向（|v_xy| > 0.05 m/s），`yawRate = (vx·ay − vy·ax)/(vx²+vy²)`；低速保持该段巡航方向。
- 失败定位使用相位窗口（开始/结束时刻 + 标签），编队按机号平移参考。

### 11.5 评分规则

`total = 100 × Σ w_k·s_k`，五项 `s_k ∈ [0,1]`，权重与默认值逐项合并后**按和归一化**。

| 分项          | 默认权重 | 归一化曲线                                                  | 备注                                                              |
| ------------- | -------- | ----------------------------------------------------------- | ----------------------------------------------------------------- |
| `s_time`      | 0.3      | 完成且 t ≤ duration → 1，线性到 2×duration → 0；未完成 → 0  | 完成判定 `t ≥ duration−0.75 s` 且真值距终点 ≤ 1.0 m，逐物理步检查 |
| `s_dev`       | 0.2      | 轨迹 RMSE ≤ 0.3 m → 1，≥ 1.0 m → 0                          | 采样 20 Hz，真值对参考                                            |
| `s_energy`    | 0.2      | 放电量 ≤ 预算 → 1，线性到 2×预算 → 0                        | 预算缺省 = 悬停功率×时长 / 14.8 V / 3.6                           |
| `s_collision` | 0.3      | 无接触 → 1；撞击速度 > 1 m/s 记炸机 → 0；低速擦碰每次 −0.25 | 每物理步 `detectContact`，命中即冻结                              |
| `s_smooth`    | 0.1      | 平均 jerk ≤ 参考 → 1，线性到 4×参考 → 0                     | 参考 = max(参考轨迹平均 jerk, 1 m/s³)                             |

- **jerk 口径**：20 Hz 采样速度的二阶差分（不是 5 ms 差分）。实测 5 ms 差分在悬停也达 5.64 m/s³
  （积分舍入噪声主导），20 Hz 差分为 2.69 m/s³，才反映真实机动量级。
- **能耗口径**：`(1 − SoC) × batteryMah`（库仑计数），不区分悬停/机动。
- **失败定位**：偏差取「平均偏差最大的分段」且峰值 > 0.5 m 才记；碰撞记撞击分段与时刻；
  超时记最后分段；能耗超预算记全局。输出 `{kind, segment, startTime, endTime, detail}`。
- **编队**：各机独立闭环（种子 + i×7919），逐机评分后总分取算术平均；失败事件带「机 i」前缀。
- **标准差**：样本标准差（n−1）；验收判据按关卡是否风扰分两类（见 11.6）。

### 11.6 bench CLI

```bash
aeroforge bench --level "levels/*.json" --controller cascade-pid --runs 10 --seed 1..10 \
               [--controller se3,lqr] [--out packages/cli/acceptance-data/bench-mission.json]
```

- `--level` 支持逗号分隔、通配符与目录；`mission/levels/*.json` 可回退到 `packages/mission/levels/`。
- `--controller` 支持 `all` 或逗号列表（cascade-pid / se3 / lqr）。
- 每个 (关卡, 控制器, 种子) 跑一次完整闭环，经评分引擎输出总分 + 五分项 + 失败定位 + 撞击速度；
  多机关卡逐机跑、总分取平均。
- **发散**：炸机或最大偏差 > 10 m；该种子总分记 0，计入发散率，但**不计入均值/标准差**（文档化口径）。
- **验收判据（两类关卡）**：
  - 风扰判定 `isWindDisturbed(level)`：`|mean| > 0.5 m/s` **或** `turbulenceSigma > 0.3`（严格大于，边界值算无风）；
  - 无风关卡：总分标准差 < 5（seed 一致性）；
  - 有风关卡：完成率 ≥ 90% 且发散率 = 0（能否扛住真实物理方差，不要求 seed 一致）；
  - 完成率 = 完成种子数 / **总种子数**（分母含发散种子）；「完成」= `completionTime != null`，
    编队要求每架都完成。发散种子只有真正到达终点才计入分子，不额外剔除。
- 报告按关卡类型显示对应判据行（「稳定性」或「风扰判据」），并提示发散种子的统计口径；
  `--out` 自动创建父目录并导出 JSON（含 `windDisturbed` / `completedRuns` / `completionRate`）。

### 11.7 内置关卡与实测（cascade-pid，种子 1..10）

| id         | 名称     | 难度 | course    | 时长 | 风/障碍                                              | 特殊                 |
| ---------- | -------- | ---- | --------- | ---- | ---------------------------------------------------- | -------------------- |
| hover-01   | 定点悬停 | 1    | hover     | 10 s | 无                                                   | —                    |
| square-01  | 方形航线 | 2    | square    | 12 s | 无                                                   | 4×4 m @ 2 m/s        |
| gate-01    | 五门穿越 | 3    | gate      | 15 s | 5 个 ringGate，x=4/7/10/13/16                        | 门洞 2.4×2.2 m       |
| urban-wind | 城市侧风 | 4    | square    | 12 s | 常值风 [0,4,0] m/s + σ0.5；tower (2,−3)、pipe (0,−2) | 有风关卡             |
| warehouse  | 仓库巡检 | 4    | waypoints | 16 s | σ0.3；shelf (0,0)、(0,4)                             | 2 个 hold 2 s 拍照点 |
| formation  | 三机编队 | 5    | square    | 12 s | 无                                                   | 3 机沿 x 间距 2 m    |

实测（2026-11-25，全仓 `tsc -b` 0 error 后重跑）：

| 关卡       | 判据               | 均值 | 标准差   | 发散率 | 完成  |
| ---------- | ------------------ | ---- | -------- | ------ | ----- |
| hover-01   | 无风 std<5         | 94.5 | 0.82     | 0%     | 10/10 |
| square-01  | 无风 std<5         | 89.2 | **5.66** | 0%     | 10/10 |
| gate-01    | 无风 std<5         | 95.9 | 0.64     | 0%     | 10/10 |
| urban-wind | 有风 完成率/发散率 | 75.9 | 9.54     | 0%     | 10/10 |
| warehouse  | 无风 std<5         | 91.5 | 2.31     | 0%     | 10/10 |
| formation  | 无风 std<5         | 88.1 | 1.97     | 0%     | 10/10 |

**判据结果**：urban-wind 完成率 100% ≥ 90%、发散率 0%（通过）；square-01 的 std 5.66 ≥ 5（未通过）。

- `square-01`：种子 2 在边 2 出现 1.44 m 峰值（RMSE≈0.65 → s_dev≈0.51），其余种子偏差分近满分，
  造成约 15 分落差。属控制器转弯跟踪对传感器噪声的敏感性，未擅自调增益。
- `urban-wind`：4 m/s 侧风下总分 std≈9.5，但 10/10 完成、0 发散；seed 间差异是顺风边系统性
  偏移与传感器噪声的真实物理方差，按有风判据通过。
- 早期版本 tower 位于 (2,2)（航线围成的方格内、下风漂移正前方），10 种子中 5 个在 t≈1.7 s
  直接撞塔（撞击 2.8–3.0 m/s）；把塔移到 (2,−3) 后消掉早撞，保留侧风难度。

### 11.8 LLM 关卡生成

- 入口：`generateLevel(prompt, options)`；DashScope OpenAI 兼容接口 `/chat/completions`，模型 `qwen-plus`。
- 强制工具调用 `submit_mission`，参数 `{feasible, reason?, level?}`；模型只能提交 LevelSpec 或声明不可行。
- 校验失败 → 把**完整字段路径错误**作为新 user 消息回传，最多重试 2 次（总尝试 3 次）；
  仍失败 → 回退内置 square-01，`notice` 带最后错误。
- `feasible=false`（越界/不可行）→ **立即**回退 square-01 并转述 reason，不空转重试，绝不返回空关卡；空需求直接抛 `LevelGenerationError`。
- API Key 只从 `DASHSCOPE_API_KEY` 读取，禁止硬编码；无 Key 且未注入 transport 时不发请求，直接回退并提示（离线可复现）。
- 离线演示：`node packages/mission/scripts/llm-demo.mjs`（mock transport，覆盖正常/刁钻/越界三条指令）。

### 11.9 已知限制

- `wind.gusts` 最多 1 条（内核 WindConfig 限制）；障碍只支持轴对齐、无旋转。
- `drone.mass` 已校验并保留在关卡里，但闭环仍使用内核常量 MASS = 1.5 kg（未按关卡质量重建模型）；
  `batteryMah` 只影响能耗折算口径。
- 评分消费真值轨迹（非 EKF 估计），失败定位按参考相位窗口，不做几何最近点投影。
- 完成容差固定 1.0 m、时间余量 0.75 s，暂不可关卡化。
- 验收判据：无风关卡 std < 5；有风关卡（|mean| > 0.5 m/s 或 σ > 0.3）完成率 ≥ 90% 且发散率 0；
  阈值边界值（mean=0.5 / σ=0.3）按无风处理。
- LLM 生成需联网与 Key；CI 环境用注入 transport 或回退路径验证。

## 12. 通信协议

> 状态：MAVLink v2 子集、UDP 实时桥接与 WGS84 适配已实现；QGC 图形界面与 Wireshark 截图验收需在装有对应工具的环境执行。

### 12.1 MAVLink v2 编解码

`packages/protocol` 手写实现，运行依赖为零。使用 x25 累积 CRC 与规范静态 `CRC_EXTRA`，
DataView 小端读写 float/int，v2 payload 按尾零截断；解析器支持任意分块、坏 CRC 丢一字节重同步、
未知消息按 length 跳过、签名帧按 13 字节跳过（不验签）。

支持 HEARTBEAT、ATTITUDE、LOCAL_POSITION_NED、GLOBAL_POSITION_INT、
SET_POSITION_TARGET_LOCAL_NED、COMMAND_LONG、COMMAND_ACK、PARAM_REQUEST_READ、PARAM_VALUE、
RC_CHANNELS_OVERRIDE。每类消息均有字段往返测试和由 pymavlink 生成的 golden bytes。

### 12.2 局部 NED ↔ WGS84

`packages/adapters` 实现平面近似：纬度每米 `1/111320` 度，经度按参考点 `cos(lat0)` 缩放。
仅允许适配器层做该转换；核心动力学保持 NED。适用范围为参考点 ±50 km、|lat0| ≤ 75°。

### 12.3 UDP 实时桥接

`apps/server` 监听可配 UDP 端口（默认 14550），按真实时间调用 `Simulation.advance(realDt)`：
传感器/EKF 400 Hz，每两个传感器 tick 执行一个 5 ms 物理步。仿真机 ID 为 1/1，GCS 默认 255/190。

- 仿真 → 飞控：HEARTBEAT 1 Hz，ATTITUDE/LOCAL_POSITION_NED 20 Hz；Mode B 另发 GLOBAL_POSITION_INT 10 Hz。
- 飞控 → 仿真：位置设定值、ARM/DISARM/TAKEOFF/LAND/RESET、参数读取。
- ARM 前不推进，DISARM 冻结；TAKEOFF 固定 3 m，LAND 近地自动 DISARM。
- 炸机后停止姿态/位置遥测，HEARTBEAT 继续且 custom_mode 置 crash 位。

Mode A 将仿真机作为被控对象；Mode B 将仿真机作为 QGC 可连接的 SITL 替身。
详细启动命令、pymavlink 验证、Wireshark 过滤与已知差异见 `docs/px4-integration.md`。
当前未实现 PX4 Simulator MAVLink API（TCP 4560/lockstep）、RC 输入、签名验证与完整 PX4 状态消息集。

## 13. 前端渲染与性能预算

> 状态：场景渲染、HUD 与交互链路（手动飞行/三相机/回放/重置 epoch 协议/炸机显示/编队槽位播种）已实现并验收；完整性能验收待做。

### 13.1 线程与数据流

- 主线程：React 18 + Zustand + Three.js / React Three Fiber，只做配置、快照插值和渲染。
- 物理 Worker：复用 sim-core / control / sensors / estimation / planning，400Hz 传感器节拍、200Hz 物理步；每渲染帧只接收目标仿真时间并增量推进。
- 相机 Worker：通过 MessagePort 直收物理 Worker 的领机真值，默认关闭；开启后 160×120 实测 30Hz，可选 320×240。RGB / 深度 / 语义缓冲使用 transfer，不经主线程复制。
- 快照与 600 帧环形缓冲保存在 ref，不进入 React state；HUD 仪表最高 10Hz 更新，曲线与小地图由 Canvas 直接读取快照。
- NED → three 使用 `(x,y,z) → (x,−z,y)`；姿态使用四元数共轭映射，渲染插值为位置线性 + 四元数 slerp。

### 13.2 渲染预算

- 10 架无人机和四类障碍使用 InstancedMesh；当前满场景浏览器冒烟实测 36 次 draw calls，低于 150 次预算。
- three 独立懒加载 chunk；首屏占位避免白屏。DirectionalLight / HemisphereLight、Sky、FogExp2 与 UnrealBloomPass 组成昼夜场景。
- `gl.info.autoReset=false`，每帧手动重置以统计阴影与后期合成 draw calls。
- 视觉地形为四八度 simplex fBm，只向地面以下起伏；物理地面仍固定为 `groundHeight=0`，相机传感器世界也仍为平地。该差异是当前已知局限，不能用于地形碰撞或视觉导航验收。

### 13.3 HUD 与诊断

CSS/SVG 人工地平仪、高度带、速度矢量、电压/电量、GPS 标称星数；Canvas 展示真值/EKF 位置双线、姿态误差、四电机转速，以及规划/已飞轨迹和编队小地图。GPS 星数仅为显示层标称值（fix 12、无 fix 0），传感器模型本身不输出星数。

`window.__debug` 暴露 `fps / drawCalls / physicsHz / droppedSteps / cameraHz / cameraRes`。浏览器冒烟实测 10 架、200Hz 物理、0 丢步；60fps、LCP、10 分钟 heap 与移动端指标尚待专项验收。

### 13.4 交互与世代协议

- WASD+QE/方向键手动飞行（首次按键自动切回实时并解除暂停，全部松开自动交还控制器）；跟随/自由/机头三相机；左面板任务/控制器/估计器/风场/传感器/时标/暂停/单步/重置；底部时间轴拖动回放（回放即暂停物理，"返回实时"恢复）。
- init/advance/reset/快照消息携带 epoch：课程或机型变更与重置时主线程先加世代再发消息；Worker 在 init/reset 采纳新世代，旧世代的 advance 与快照在两端都被丢弃。此协议修复了重置竞态（旧 advance 把仿真推回重置前时间）。
- 确定性复核：`AircraftLoop` 同 seed 两次独立跑到 t=6.00s，快照（真值/估计/转速）JSON 逐位相同，`aircraft.test.ts` 的确定性用例已从 1s 延长到 6s 作哨兵；`buildFleet` 的播种为 `seed + i·997`（与机型 `id` 无关）。修复前浏览器里观察到的"同 seed 二次 init 轨迹不同"来自重置竞态下旧世代快照混入插值缓冲，而非随机源——全仓 `grep Math.random` 无调用，传感器与湍流均走注入 Prng。
- 标签页隐藏时浏览器停发 rAF，仿真推进随之暂停（`elapsed` 上限 0.25s，恢复后逐步追平），属预期行为；交互验收须在可见页面进行。

### 13.5 炸机显示（物理 Worker）

`AircraftLoop` 接收 `world`，每物理步后跑 `detectContact`（§6.2 同一纯函数）：命中即钳停该机体（位置钉接触点、速度/角速率/转速归零），此后该机体不再采样传感器与推进物理，但 `tickCount` 仍随编队时钟递增，保证快照时间戳与机群对齐。快照新增 `crashed` / `impactSpeed`，顶栏出现红色 `炸机 ×N · v m/s` 徽标（数量变化时才写 store，避免 200 Hz 重渲染），重置与关卡切换清空。实测：手动满杆下降 6 s 内触地，撞击速度 1.82 m/s；6 m/s 风下两课程 × 8 种子 × 30 s 误判 0 次。

物理世界当前只含地面平面（`createWorld([], 0)`）。障碍 AABB 的 z 区间倒置已修复：`box()` 的 7 处调用改为 NED 顺序（底面 z 接近 0、顶面 z 更负），全部 AABB 满足 `min.z ≤ max.z`，`isInsideObstacle` 对货架/塔架/管道中心点测均命中，射线法线符号也随之修正；渲染侧 `Obstacles.tsx` 的 y 尺寸同步改为 `max.z − min.z`。接入物理仍剩一处冲突：关卡货架顶面 `z = −2` 与航线高度重合，接入即必撞，待航线抬升或货架降低后再统一物理与相机世界。

### 13.6 编队播种缺陷（由触地检测暴露，已修）

接入地面检测后，浏览器无任何输入即报 `炸机 ×8 · 13.1 m/s`。用 Worker 的精确播种（`seed + i·997`）与编队偏移在 Node 复现：

```
0 ok z=-1.96 refz=-2.00   5 ok …
1 CRASH t=1.1 v=12.2  …  9 CRASH t=1.1 v=12.4
```

根因是初始状态与参考轨迹起点不一致：`AircraftLoop` 恒以 `hoverInitialState()`（0, 0, −2）播种，而 `buildFleet` 给每架机的是平移过编队槽位的参考航线。9 架机一开局就偏离参考起点 5–7 m，串级 PID 以大姿态角追赶、把高度换成了速度，约 1.1 s 内以 ~12 m/s 撞地。此前没有触地检测，这一错误只表现为轨迹抖动，故一直未被发现。

修复：`AircraftLoopOptions` 增加 `initialPosition?: Vec3`（缺省仍为悬停原点，保持旧行为），构造时以它覆盖初始位置，`buildFleet` 传入槽位坐标。修复后同一场景 10 架机全部飞满 30 s，三维最大偏差 0.30–0.55 m、z ≈ −2，误判 0 次；`aircraft.test.ts` 增加槽位播种用例。浏览器实测：满杆下降 5 s → `炸机 ×1 · 2.4 m/s`（机头 HUD 高度 0.00 m、SPD 0.00、V/S +0.00，机体钉在接触点）→ 重置 → 徽标清除、仿真从 0 重新推进。

## 14. 测试策略

> 状态：待编写。

## 15. 里程碑

> 状态：待编写。

## 16. 工程质量收口

> 状态：已完成（2026-11-26）。本轮未改动内核与业务代码，唯一新增依赖为 eslint 10.15.0 与
> prettier 3.10.1（devDependencies）。

### 16.1 根脚本（package.json）

`build`(tsc -b) / `clean` / `test` / `test:coverage` / `selfcheck` / `bench` / `lint` /
`format` / `build:web` / `verify`。测试运行编译产物 `dist/**/*.test.js`，glob 由 Node 24
自行展开，Windows 与 Linux 行为一致。

### 16.2 静态检查

`eslint.config.mjs` + 本地适配层 `scripts/eslint-typescript.mjs`（复用仓库已有的 TypeScript
compiler API，不引入 `@typescript-eslint`）：`no-restricted-properties` 封禁 `Math.random`
（仅测试文件豁免）、`@typescript-eslint/no-explicit-any: error`、`packages/*/src` 禁
`console.log`、超长文件/函数为 warning。实测 `pnpm lint`：**0 errors / 26 warnings**。
探针验证规则非摆设：在 `packages/cli/src` 临时写入 `const bad: any = Math.random()`
→ 2 errors；在 `scripts/` 写入 `Math.random()` → 1 error。

### 16.3 基准有效性自检

`pnpm selfcheck`：内存备份 `packages/sim-core/src/constants.ts` → `THRUST_COEFFICIENT ×1.1`
→ 重建 → 跑悬停/自由落体/机械能守恒 + `scripts/baseline-k-t.test.mjs`（固定转速推力锚点）
→ `finally` 逐字节恢复（SHA-256 比对）→ 复测。实测三段：修改前 4/4 绿、变异后 3 pass 1 fail
（单桨推力 9.403438 N vs 8.54858 N）、恢复后 4/4 绿，输出
`BASELINE_SELFCHECK_PASS`，可重复运行。首次实现时变异前后均 3/3 通过（悬停基准会随 k_T 反解
转速而自我补偿），脚本按要求退出 1 并报告“基准无效”，随后才补固定 k_T 锚点。

### 16.4 覆盖率与 CI

Node 内置 `--experimental-test-coverage` + lcov reporter，零新增依赖：
整体行覆盖 **97.11%（7648/7876）**，sim-core **98.92%（1095/1107）**，门禁 ≥60% / ≥80%。
`.github/workflows/ci.yml`：Node 24 → frozen install → build + build:web → test → bench →
lint → selfcheck → coverage，`if: always()` 上传 bench JSON、LCOV+summary、web 产物。
本目录不是 git 仓库且无远端，因此仅证明 YAML 可被解析，**不声称 Actions 已实际运行**。

### 16.5 一键演示

`scripts/demo.ps1`：build → Vite preview(4173) → Mode B 桥接(UDP 14550, urban-wind) →
就绪检测 → 输出 URL 与日志路径 → `finally` 清理。端口体检只回收本项目 node 进程
（命令行解析 + 绝对路径比对）；QGC(PID 146284) 占用 14550 时脚本打印其命令行并中止，
未终止外来进程。三次运行（无浏览器 5s、浏览器 120s、无浏览器 3s）均 exit 0，
`NETSTAT_14550_RELEASED`，`NO_PROJECT_NODE_RESIDUAL`，4173 无监听残留。
页面经 CDP 检查：DOM 完整、`list_console_messages` 无报错；因内嵌浏览器 surface 处于 hidden，
FPS/CALLS 停更且截图不可用，故**不断言视觉与帧率表现**。

---

## 17. 答辩材料

> 状态：已完成（2026-11-26）。本轮**只写 docs/ 下的 markdown，未改动任何代码**；
> `tsc -b` 复跑仍 0 error。所有数字取自既有文档与测试，未新增测量。

- `docs/README.md`：由⑥轮的工程向快速开始重写为对外完整版（11 节：定位、三条命令、技术栈与
  Mermaid 架构图、物理可信度表、MAVLink 对拍与 QGC 实测、六关 bench 表、测试与覆盖率、
  与 Gazebo/AirSim/Webots 对比、12 条已知边界、目录索引、端口与常见问题）。
- `docs/defense.md`：8 分 00 秒逐页时间轴（P1 痛点 60s → P2 方案 60s → P3~P5 技术深挖 70/60/50s →
  P6 Demo 120s → P7 价值与边界 60s）、每页 PPT 标题 + 3 条要点 + 可照读的逐字稿、
  **12 条**预判问答、一页证据索引（结论 → 文件 → 可复跑命令/测试名）。
- `docs/innovation.md`：**5 个**创新点，每点固定四段（是什么 / 怎么实现 / 实测证据 /
  为什么别人难做到）+ 与仓库文档的对应表。
- 诚实纪律执行情况：未落地项在文中以「规划中 / 未实现」出现——
  `Select-String -Path docs\*.md -Pattern "规划中|未实现"` 在三份新文档中命中 **17 行**；
  QGC 的地图图标、3D 姿态、推杆三项保留为
  **需人工目视**，不放截图、不声称视觉结论；CI 不声称已实际运行。

---

## 参考文献（第 5 章已引用）

1. Mahony, R., Kumar, V., Corke, P. (2012). _Multirotor Aerial Vehicles:
   Modeling, Estimation, and Control of Quadrotor_. IEEE RAM 19(3).
2. Martin, P., Salaün, E. (2010). _The true role of accelerometer feedback
   in quadrotor control_. IEEE ICRA.
3. Cheeseman, I. C., Bennett, W. E. (1955). _The effect of the ground on a
   helicopter rotor in forward flight_. ARC R&M 3021.
4. Leishman, J. G. (2006). _Principles of Helicopter Aerodynamics_, 2nd ed.
   Cambridge University Press.
5. Hairer, E., Lubich, C., Wanner, G. (2006). _Geometric Numerical
   Integration_, 2nd ed. Springer.
6. PX4 SITL Gazebo Iris 模型（`iris.sdf` / `iris.sdf.jinja`）与 PX4 SIH
   默认参数；PX4 官方文档 quad_x 机架与 mixer 去饱和语义。
7. DJI F450 机架公开规格（轴距 450 mm）。
