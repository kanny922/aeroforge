# 翼境 AeroForge — 参赛作品提交说明

> 赛事：**2026 Qoder 高校创造力大赛**（官方页面标签：`#信息技术`、`#教育`）  
> 官方页面：<https://tianchi.aliyun.com/competition/entrance/532536/forum>  
> 官方页面显示：报名截止与提交结果截止均为 **2026-11-30 18:00:00**。

## 提交信息

| 项目           | 内容                                                 |
| -------------- | ---------------------------------------------------- |
| 作品名称       | 翼境 AeroForge                                       |
| 作品定位       | 面向低空经济的无人机算法验证与评测平台               |
| 在线体验       | <https://aeroforge-drone-lab-hms8i7hmb9a.qoder.zone> |
| 体验方式       | 浏览器直接打开，无需登录、无需安装                   |
| 团队名称       | 待填写                                               |
| 团队成员与分工 | 待填写                                               |
| 学校 / 专业    | 待填写                                               |
| 联系方式       | 待填写                                               |
| 源码仓库       | 待填写                                               |

## 1. 一句话介绍

**让无人机算法在浏览器里以 200 Hz 固定步长反复“炸机”，而不是用真机试错。**

AeroForge 把六自由度物理、传感器、EKF、控制器、任务评分和三维交互放进一个可复跑的工程系统。给定初始状态、控制序列和随机种子，同一次仿真可以逐位复现，因此它不仅是演示动画，也可以作为算法回归基准和强化学习环境。

## 2. 在线体验

**点击打开：<https://aeroforge-drone-lab-hms8i7hmb9a.qoder.zone>**

建议使用桌面版 Chrome 或 Edge，并开启硬件加速。页面打开后默认运行“方形航线 / 单机 / Cascade PID / 15 维 EKF / 无风”。

### 60 秒体验路线

1. 观察顶栏的 `PHYS HZ`、`DROP`、`CALLS`，确认物理与渲染正在实时运行。
2. 在左侧“训练关卡”切换 **方形航线 / 穿门**。
3. 切换 **Cascade PID / SE(3)**，或打开 **真值旁路** 对比估计误差的影响。
4. 拖动 `meanWind` 加入 0–8 m/s 北向风，观察航线跟踪变化。
5. 使用 **暂停 / 单步 / 重置**，拖动底部时间轴回放历史状态。
6. 切换 **白昼 / 夜间 / 地形起伏 / 跟随 / 自由 / 机头** 视角。
7. 在视口内按 **WASD + QE** 手动接管，方向键控制偏航；再次操作可切回自动控制。

### 在线版与完整版的边界

- 在线静态站点提供 **方形航线、穿门** 两个可交互场景。
- **六关加权评分基准**由本地 CLI 运行：`pnpm bench`。
- **MAVLink / QGC 桥接**需要本地启动 `apps/server`，不在静态在线站点中运行。
- LQR 在 EKF 噪声闭环下已实测发散，因此在线界面将其禁用；相关机理与对照实验保留在文档中。

## 3. 作品截图

![AeroForge 公网在线体验截图](https://aeroforge-drone-lab-hms8i7hmb9a.qoder.zone/screenshots/public-site.png)

![穿门场景近景：圆柱管道、法兰、箍、货架与门架](https://aeroforge-drone-lab-hms8i7hmb9a.qoder.zone/screenshots/gate-closeup.png)

## 4. 核心能力

| 能力                   | 实现方式                                                                                    | 可验证证据                                                                                                 |
| ---------------------- | ------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------- |
| 确定性 200 Hz 物理内核 | TypeScript 严格模式；5 ms 固定步长；平动 RK4；姿态四元数子步中点法并逐步归一化；注入式 PRNG | 同 seed 含风全模型 2000 步轨迹逐位一致；来源 `docs/benchmark.md §5.1`、`packages/sim-core/src/sim.test.ts` |
| 零依赖物理核心         | `packages/sim-core` 运行时第三方依赖为 0，向量、矩阵、四元数自写                            | `package.json`、`docs/architecture.md §2`、项目宪法约束 2                                                  |
| 传感器与估计           | 7 类传感器、故障注入、400 Hz 采样、15 维误差状态 EKF、真值旁路                              | `docs/spec.md §7–§9`、`packages/sensors`、`packages/estimation`                                            |
| 控制器同场对比         | 统一 `Controller.update(...)` 契约；Cascade PID、SE(3)、LQR 共用估计输入与噪声环境          | `packages/control/README.md`、`packages/control/src/acceptance.test.ts`                                    |
| 浏览器实时三维         | React + Three.js / R3F；物理与相机独立 Web Worker；渲染只读插值快照                         | `apps/web`、`docs/spec.md §13.2`                                                                           |
| 类型化障碍与场地标记   | 从碰撞 AABB 派生视觉构件；InstancedMesh 合批；程序化草地、1 m 网格、停机坪与航线框          | `apps/web/src/core/obstacle-visuals.test.ts`、`apps/web/src/core/ground-markings.test.ts`                  |
| 手写 MAVLink v2        | 自研编解码与分帧；x25 CRC + 规范 `CRC_EXTRA`；10 类消息 golden bytes                        | `packages/protocol/src/*.test.ts`、`docs/spec.md §12`                                                      |
| 六关评测基准           | 五分项加权 0–100；无风看标准差，有风看完成率与发散率                                        | `packages/cli/src/bench.ts`、`packages/mission/levels/*.json`、`docs/spec.md §11.6–§11.7`                  |
| LLM 关卡输入           | OpenAI 兼容调用 + 强制 `submit_mission` 工具 + 零依赖 JSON 校验器；无 Key 直接回退          | `docs/spec.md §11.8`、`packages/mission`                                                                   |

## 5. 关键技术证据

| 验证项             | 实测结果                                                 | 来源                                              |
| ------------------ | -------------------------------------------------------- | ------------------------------------------------- |
| 自由落体 1 s       | 4.9033 m，相对解析解误差 < 1e-12                         | `docs/benchmark.md §3/§4.1`；`integrator.test.ts` |
| 平动收敛阶         | 3.994（理论 4）                                          | `docs/benchmark.md §4.2`                          |
| 姿态收敛阶         | 2.00                                                     | `docs/benchmark.md §4.3`                          |
| 混控矩阵往返误差   | 8.882e-16 N                                              | `docs/benchmark.md §4.4`；`quadrotor.test.ts`     |
| 10 s 无力矩旋转    | 角动量漂移 1.630e-8，转动动能漂移 1.879e-10              | `docs/benchmark.md §3`；`integrator.test.ts`      |
| Dryden 湍流自相关  | 与理论指数衰减 5 点逐点比较，偏差 < 1%                   | `docs/benchmark.md §5.4`；`wind.test.ts`          |
| GPS-only 静态悬停  | 车辆偏差 0.216 m，EKF 估计误差 0.217 m                   | `packages/control/README.md`；`docs/spec.md §9.3` |
| MAVLink 字节级对拍 | 10 类消息均有 pymavlink golden bytes 断言                | `packages/protocol/src/*.test.ts`                 |
| QGC 在线链路       | 心跳平均间隔 1.007805 s，CRC 失败 0 次                   | `docs/qgc-acceptance.md`                          |
| QGC TAKEOFF        | NED z 从 −2.000000 收敛至 −3.032298，高度误差 0.032298 m | `docs/qgc-acceptance.md`                          |

## 6. 六关加权评分基准

运行命令：`pnpm bench --out artifacts/bench.json`  
条件：Cascade PID，种子 1–10，2026-11-26 实测。

| 关卡                | 难度 | 均值 | 标准差 | 发散率 | 完成率 | 判定口径                          |
| ------------------- | ---: | ---: | -----: | -----: | -----: | --------------------------------- |
| hover-01 定点悬停   |    1 | 94.5 |   0.82 |     0% |  10/10 | 无风：复现性                      |
| square-01 方形航线  |    2 | 89.2 |   5.66 |     0% |  10/10 | 无风；已超原 std<5 判据，如实记录 |
| gate-01 五门穿越    |    3 | 95.9 |   0.64 |     0% |  10/10 | 无风：复现性                      |
| urban-wind 城市侧风 |    4 | 75.9 |   9.54 |     0% |   100% | 有风：完成率 + 发散率             |
| warehouse 仓库巡检  |    4 | 91.5 |   2.31 |     0% |  10/10 | 无风：复现性                      |
| formation 三机编队  |    5 | 88.1 |   1.97 |     0% |  10/10 | 无风：复现性                      |

数据来源：`artifacts/bench.json`、`docs/spec.md §11.6/§11.7`、`docs/innovation.md §3`。

## 7. 三控制器同场对比

同一方形航线、同一 EKF 噪声环境、同一接口，种子 107–109：

| 控制器      | 航线最大偏差 |    RMS |      能耗 | 结论                         |
| ----------- | -----------: | -----: | --------: | ---------------------------- |
| Cascade PID |       0.53 m | 0.33 m | 32.86 mAh | 稳定基线                     |
| SE(3)       |       0.23 m | 0.14 m | 32.78 mAh | 精度更高，能耗未增加         |
| LQR         |      173.7 m | 90.5 m |      坠毁 | EKF 噪声闭环下发散，已文档化 |

来源：`packages/control/acceptance-data/controller-comparison.json`、`packages/control/README.md`、`docs/spec.md §9.4`。

LQR 的发散不是矩阵求解错误：真值输入下其悬停稳态推力恒等于 `mg`、力矩接近 0；发散来自“线性化 + 高频位置噪声 + 无带宽分离”的组合。完整机理链见 `packages/control/src/lqr.ts` 头部注释与 `docs/architecture.md §10 R7`。

## 8. 工程质量与公网验收

- `pnpm test`：**366 项通过，0 失败**（2026-11-26 本仓实测）。
- `pnpm test:coverage`：整体行覆盖 **97.11%**，`sim-core` **98.92%**；来源 `coverage/summary.json`。
- `pnpm lint`：**0 error**；历史 warning 保留，不通过放宽规则掩盖。
- `pnpm build`、`pnpm build:web`、Web 全量 `tsc --noEmit`：均通过。
- `pnpm selfcheck`：故意将 `THRUST_COEFFICIENT ×1.1`，测试必须变红；恢复后复绿，否则脚本自身失败。
- 公网无缓存浏览器验收（2026-11-26）：物理 **198.69 Hz**、**0 丢步**、**53 draw calls**、控制台错误 **0**、失败请求 **0**。

## 9. 本地运行

环境要求：Node.js ≥ 24，pnpm 12.16.1。

```powershell
pnpm install --frozen-lockfile
pnpm build
pnpm test
pnpm bench
pnpm build:web
```

只启动纯浏览器仿真：

```powershell
pnpm --dir apps/web exec vite dev --host 127.0.0.1
# http://127.0.0.1:5173/
```

启动完整演示（包含 MAVLink Mode B 桥接与浏览器）：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/demo.ps1
```

完整说明见 [docs/README.md](README.md) 与根目录 `README.md`。

## 10. 技术栈与架构

TypeScript 5.9.3 严格模式、ESM / NodeNext、pnpm workspace、Node 24 原生 `node --test`、React 18、Three.js / R3F、Zustand、Tailwind CSS 4。

核心依赖方向保持单向：`sim-core → sensors → estimation → control / planning → mission / protocol / adapters / server / web`。`sim-core` 不感知上层模块；NED 与 ENU / WGS84 的转换只允许出现在 adapter 层。

架构图与时钟域见 [docs/architecture.md](architecture.md)。

## 11. 已知边界

1. **未做真实飞行日志对拍**：当前物理准确性属于 Verification（解析解、收敛阶、守恒律、量级对标），不等同于真实世界 Validation。
2. **LQR 在 EKF 噪声闭环下发散**：真值旁路下稳态正确；在线界面禁用 LQR，避免把已知发散包装成可用能力。
3. **MAVLink 是子集**：10 类消息、单远端、不验签、无 RC 控制映射；未实现 PX4 Simulator MAVLink API（TCP 4560 / lockstep）。
4. **地理转换为平面近似**：适用于参考点 ±50 km、`|lat0| ≤ 75°`。
5. **相机默认关闭**：高分辨率相机成本高，默认 160×120 且不参与物理。
6. **动态障碍与曲面地形物理未实现**：视觉地形不等于碰撞地形。
7. **前端性能专项未完成**：60 fps 稳态、LCP、10 分钟 heap、移动端 30 fps 仍为规划中；当前只报告公网冒烟数据，不夸大为完整性能验收。

## 12. 证据索引

| 主题           | 文档 / 测试                                                                                           |
| -------------- | ----------------------------------------------------------------------------------------------------- |
| 物理验证与湍流 | `docs/benchmark.md`、`packages/sim-core/src/integrator.test.ts`、`packages/sim-core/src/wind.test.ts` |
| 确定性与性能   | `packages/sim-core/src/sim.test.ts`、`docs/benchmark.md §0/§5.1`                                      |
| EKF 与控制对比 | `packages/control/README.md`、`packages/control/src/acceptance.test.ts`、`docs/spec.md §9`            |
| MAVLink / QGC  | `packages/protocol/src/*.test.ts`、`docs/qgc-acceptance.md`、`docs/px4-integration.md`                |
| 六关评分       | `packages/cli/src/bench.ts`、`packages/mission/levels/*.json`、`docs/spec.md §11`                     |
| 浏览器架构     | `apps/web`、`docs/spec.md §13`、`docs/architecture.md`                                                |
| 创新点与答辩   | `docs/innovation.md`、`docs/defense.md`                                                               |
