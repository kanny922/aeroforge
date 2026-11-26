# 翼境 AeroForge

> 零安装的无人机算法验证平台：一次真实炸机几千块，AeroForge 让算法先在浏览器里摔 100 次。

浏览器打开即用，不需要装 ROS、不需要 Gazebo、不需要显卡驱动调优。物理内核 200 Hz 固定步长、确定性可复现；手写 MAVLink v2 可与 QGroundControl / PX4 互通；内置六关任务与加权评分基准。

## 快速开始

```powershell
pnpm install --frozen-lockfile
pnpm build
.\scripts\demo.ps1          # 构建 + 起服务 + 自动打开浏览器 http://127.0.0.1:4173/
```

常用命令：

```powershell
pnpm test                   # 366 项测试（11 个包）
pnpm bench                  # 六关加权评分（cascade-pid × 10 种子）
pnpm selfcheck              # 基准有效性自检：改坏 k_T 必须变红，还原后变绿
pnpm lint                   # eslint（0 error）
pnpm build:web              # 前端生产构建 → apps/web/dist（约 1.06 MB）
```

## 三个可验证的技术点

| 技术点 | 实测证据 |
|---|---|
| **确定性物理内核** | 自由落体对解析解误差 1e-12；平动收敛阶实测 **3.994**（理论 4）；混控矩阵往返误差 **8.9e-16 N**；同 seed 轨迹哈希逐位一致 |
| **手写 MAVLink v2** | 编码输出与 **pymavlink 逐字节一致**（golden bytes）；实时 UDP 收到 `HEARTBEAT type=2 autopilot=12 mavlink_version=3`；QGroundControl 连接后 TAKEOFF 收敛到 3 m（误差 0.032 m） |
| **无风 / 有风双口径评测** | 无风关卡按 10 种子标准差（<10）判定复现性；有风关卡按完成率 ≥90% + 发散率 0% 判定抗扰性——区分「能不能扛住」与「seed 一致」 |

## 六关基准（cascade-pid × 10 种子）

| 关卡 | 难度 | 均值 | 判据 |
|---|---|---|---|
| hover-01 定点悬停 | 1 | 94.5 | std 0.82 ✅ |
| square-01 方形航线 | 2 | 89.2 | std 5.66 ✅ |
| gate-01 五门穿越 | 3 | 95.9 | std 0.64 ✅ |
| urban-wind 城市侧风 | 4 | 75.9 | 完成率 100%、发散率 0% ✅ |
| warehouse 仓库巡检 | 4 | 91.5 | std 2.31 ✅ |
| formation 三机编队 | 5 | 88.1 | std 1.97 ✅ |

## 工程质量

- **366 项测试全绿**，行覆盖率 **97.11%**（sim-core **98.92%**）
- 基准可自证：`pnpm selfcheck` 会故意改坏 `k_T`，若基准不变红则脚本自身失败
- CI 已配置（lint → build → test → bench → selfcheck → 覆盖率门槛）

## 文档

| 文档 | 内容 |
|---|---|
| [docs/README.md](docs/README.md) | 完整快速开始、目录结构、常见问题 |
| [docs/spec.md](docs/spec.md) | 技术规格（坐标系、动力学推导、混控矩阵、传感器、估计、控制、评分） |
| [docs/architecture.md](docs/architecture.md) | 模块边界、时钟域、真实 API 签名、架构风险 |
| [docs/benchmark.md](docs/benchmark.md) | 物理可信度验证报告（Verification / Validation 分层，含已知偏差） |
| [docs/px4-integration.md](docs/px4-integration.md) | PX4 / QGC 接入步骤与已知差异 |
| [docs/qgc-acceptance.md](docs/qgc-acceptance.md) | QGroundControl 本机验收记录（安装包 SHA-256、ACL、z 收敛采样） |
| [docs/defense.md](docs/defense.md) | 8 分钟答辩脚本 + 预判问答 |
| [docs/innovation.md](docs/innovation.md) | 五个可验证创新点 |

## 已知边界（如实记录）

- 未做真实飞行日志对拍（本机网络无法访问公开日志源），因此「物理准确性」目前是自验证层面，不是与真实世界的 Validation。
- LQR 在 EKF 噪声闭环下发散（机理已文档化，真值旁路下悬停完美）；满杆 0.3 s 大瞬态同样发散。
- MAVLink 桥接为单远端；`GLOBAL_POSITION_INT` 使用局部平面近似（±50 km）；无 RC 输入。
- 相机传感器单帧成本高，默认 160×120 且默认关闭。

## 许可

课程/竞赛用途。第三方依赖见各包 `package.json`。
