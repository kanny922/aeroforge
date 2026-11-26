# @aeroforge/control — 控制器与闭环验收

控制输入恒为**估计状态**（`EkfEstimate`），不是仿真真值（任务 #18 闭环要求）。
真值旁路（`TruthEstimator`）只是演示对照开关，与 EKF 同接口热切换。

## 三控制器对比（EKF 默认路径，方形航线 4×4m@2m/s，GPS 5Hz σ_xy=0.5m）

| 控制器 | 方法 | 航线最大偏差 | RMS 偏差 | 能耗(mAh) | 平均推力(N) | 发散机理 |
|---|---|---|---|---|---|---|
| `CascadePidController` | 串级 PID（位置→速度→姿态→角速率）+ 四级限幅 | **0.53 m** | 0.33 m | 32.86 | 15.06 | —（稳定） |
| `Se3Controller` | Lee 几何控制器（SO(3) 全局姿态误差） | **0.23 m** | 0.14 m | 32.78 | 14.92 | —（稳定） |
| `LqrController` | 悬停线性化 + 离散 Riccati（DARE） | **173.7 m（发散）** | 90.5 m | —（坠毁，口径无意义） | —（坠毁，口径无意义） | GPS 5Hz 噪声→位置误差-力矩直接耦合→泵浦姿态环→速率环饱和翻滚（机理链见 lqr.ts 头部 JSDoc） |

> 数字为 `node --test packages/control/dist/acceptance.test.js` 实测（seed 107–109）。
> 能耗 = 全程 SoC 消耗 × 5000 mAh（电池模型 `BATTERY_CAPACITY_COULOMB` = 5×3600 C）；
> 平均推力 = 全程推力积分 ÷ 时长。SE3 能耗 32.78 vs cascade 32.86 mAh（−0.2%）、
> 平均推力 14.92 vs 15.06 N（−1.0%），均未超过 20% 判据——**SE3 精度更高且不增加能耗**。
> JSON 数据：`packages/control/acceptance-data/controller-comparison.json`。

### LQR 为什么发散（如实记录，答辩讲这个）

悬停线性化 LQR 在真值旁路下悬停完美（推力恒 = mg），但在 EKF 默认路径下发散。
机理链（完整推导见 lqr.ts 头部 JSDoc）：

1. LQR 位置误差→力矩**直接耦合**（默认 k_p_τ ≈ 2.8 N·m/m），把 GPS 5 Hz 位置噪声
   （σ_xy=0.5 m）变成力矩踢（0.85 N·m × 0.2 s ÷ J = 5.9 rad/s/次）；
2. 5 Hz 踢泵浦姿态环（自然频率 ~17 rad/s）→ 速率环饱和（±1.5 N·m）→ 翻滚 → 坠落；
3. 软权重（k_p_τ 降至 0.076）下机体改为**追逐估计噪声**（估计每 0.2 s 挪 ±0.3 m，
   车辆朝幻影误差加速，2 s 横飞 2 m/s）→ 位置/速度误差项抵消姿态反馈 → 仍翻滚；
4. 输出低通 / 误差前置低通 / 误差限幅三种补救全部无效（不稳定是低频的；滞后削弱阻尼）。

对比：cascade 靠**层级带宽分离**（0.7→4→5→10 rad/s）+ 四级中间限幅存活；
SE3 靠几何一致性（误差在 SO(3) 上全局定义，无线性化死角）。

## 闭环验收（acceptance.test.ts，7 项全过）

| # | 场景 | 判据 | 实测 |
|---|---|---|---|
| ① | 定点悬停 30s | 偏差 <0.25m、无极限环（末10s 峰峰值不增长 + 过零间隔远离位置环周期） | **0.216 m / 增长 −0.015 m** |
| ② | 方形航线 4×4m@2m/s | 偏差 <0.4m、耗时 <12s | **0.359 m / 10.67 s** |
| ③ | 3m/s 常值风 + σ1.5 湍流航线 | 偏差 <0.8m | **0.280 m** |
| ④ | 5 门穿越（门宽 1.2m、门心距 3m） | 零碰撞（\|Δy\|,\|Δz\|<0.6m） | **5/5 通过** |
| ⑤ | 位置阶跃 1m | 超调 <10%、调节 <3.5s（5cm 带） | **-4.8% / 1.05 s** |
| ⑥ | 真值旁路对照 | 偏差 <0.01m | **0.000 m** |
| ⑦ | 三控制器同航线对比——LQR 文档化发散（噪声机理） | cascade/SE3 <1m；LQR 真值旁路 <0.01m；机理链注释完整 | cascade 0.53/0.33、SE3 0.23/0.14、LQR 173.7（发散） |

判据依据：GPS σ_xy=0.5m@5Hz + 多径 σ=0.1m(τ=30s) 下 EKF 估计误差地板 ≈0.22m，
① 取地板+裕度；「无持续振荡」以无极限环双判据定义（末 10s 峰峰值增长 <0.2m、
各轴误差过零间隔不落在位置环周期 π/ωn≈4.49s 附近且规整 cv<0.2），10s 窗振幅
0.107m 仅记录不设阈，位置环 ωn=0.7 rad/s 仅报告；⑤ 测量窗口截断到首次进入
±5cm 带（稳态噪声振荡会污染全程口径）。

数据导出（前端画图用）：`packages/control/acceptance-data/step-response.json`。

## 时钟域（闭环推进顺序）

传感器/IMU 400 Hz × 物理 200 Hz（architecture.md §3.2）：每 2 次迭代推 1 步物理。
顺序固定：setTruth → 采样 → 估计器 → 控制器读估计 → updateExpectedAcceleration → step。

## 接口契约

```ts
interface Controller {
  update(vehicle: VehicleState, reference: ReferenceState, dt: number): ControlInput;
  reset(): void;
  readonly lastCommandedAcceleration: Vec3;  // 本拍指令净加速度（NED，不含重力）
}
```

- `VehicleState` 与 `EkfEstimate` 结构兼容 → EKF/真值旁路热切换无需适配。
- `lastCommandedAcceleration` 喂给 EKF 的 `updateExpectedAcceleration`，
  消除机动段「倾角-加速度」歧义下的幻影拉拽（无补偿时 EKF 倾角被拉到 a/g）。
- 转速解算与电机一阶惯性在 sim-core 混控内部完成，控制器不接触电机转速。

## 测试

```bash
node --test packages/control/dist/**/*.test.js   # 29 项（含验收 7 项 + 检测器标定 1 项）
npx aeroforge bench --level levels/square.json --controller all --runs 5   # CLI 多种子对比
```

多种子基准（`packages/cli`，种子 1000+）发现：cascade-pid 在方形航线 20 个种子中
1 个发散（种子 1004，机理：EKF 启动段姿态噪声瞬态经 ωn_att×ωn_r² 链踢饱和速率环
→ 机体掀过垂直倒扣坠地；真值旁路同种子稳定，确认触发源是估计噪声瞬态）。
修复：**启动软启动**——速率环带宽前 1s 从 0.3 线性爬升到标称（力矩 ∝ 带宽²，
t=0.3s 危险窗口力矩 ≈ 饱和阈 1/3），姿态/位置/速度环保持全额（实测下限为 0 时
首个转弯偏差 0.35→0.50 退化；0.3 时恢复 0.36）。修复后 20/20 全过，种子 1004
偏差 0.19 m。se3 20/20 全过。详见 `docs/architecture.md` 与 bench 输出。

调试脚本（先 `pnpm --filter @aeroforge/control build`）：

- `node packages/control/scripts/wind-course.mjs <seed> [风速m/s]` — 风扰航线手动测试：
  风速 >0 时注入沿 +x 常值风（湍流强度 1.5），输出轨迹采样与最大偏差
