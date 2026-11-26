# QGroundControl 本机验收

## 环境与版本

- 验收日期：2026-11-25。
- 操作系统：Windows 11，版本 `10.0.26200.0`，x64。
- Node.js：`v24.16.0`；pnpm：`12.16.1`；TypeScript：`5.9.3`。
- AeroForge：当前工作区，Mode B，物理步长 5 ms，仿真机 `sysid=1/compid=1`。
- QGroundControl：`v5.2.0-dev-251-g19e4246b2`。
- QGC 可执行文件：`D:\qgc\QGroundControl\bin\QGroundControl.exe`。
- 安装包：`C:\Users\yolo\Downloads\QGroundControl-installer-AMD64.exe`，大小 `116695681` 字节，SHA-256 `F6485B1A75C261BD0245661E349C1739EC2B2A6E24EAFE854EAD79B3326A612F`。
- 安装包 Authenticode 状态：`NotSigned`；验收使用用户指定的 CloudFront 直链下载，并以已安装二进制和注册表卸载项核对落点。
- QGC 通信链接配置写入 `C:\Users\yolo\AppData\Roaming\QGroundControl\QGroundControl Daily.ini`：

```ini
[LinkConfigurations]
count=1

[LinkConfigurations\Link0]
name=AeroForge
type=1
auto=true
high_latency=false
port=14551
hostCount=1
host0=127.0.0.1
port0=14550
```

## 机器可验证证据

**【已机器验证】端口、心跳、对端、ARM、TAKEOFF、z 收敛。**

1. AeroForge server 以 Mode B 启动，监听 `0.0.0.0:14550`；QGC 启动后监听 `0.0.0.0:14551`。server 合并日志 `_qgc-server.log` 出现：

```text
模式 B：仿真机作为 SITL 替身（等待 QGroundControl）
监听：0.0.0.0:14550，仿真机 sysid=1 compid=1
对端上线：sysid=255（127.0.0.1:14551）
```

2. QGC 连接期间没有 CRC 错误刷屏。日志中的 `跳过未知 MAVLink 消息 #110/#21/#43` 是当前手写子集未实现的消息；`COMMAND_LONG 512 → result=3` 是 QGC 请求当前未支持的消息能力，不属于 CRC 失败。

3. 临时取证脚本使用 UDP `127.0.0.1:14552`，先发送 HEARTBEAT 让 server 学习对端，再执行 RESET、ARM、TAKEOFF。实际 ACK 输出：

```text
COMMAND_ACK command=246 result=0 target=255/190 from=127.0.0.1:14550
RESET_Z -2.000000
COMMAND_ACK command=400 result=0 target=255/190 from=127.0.0.1:14550
COMMAND_ACK command=22 result=0 target=255/190 from=127.0.0.1:14550
```

4. TAKEOFF 目标为 NED `z=-3`。15 秒 LOCAL_POSITION_NED 采样输出：

```text
SAMPLE t=0.000 z=-2.000000
SAMPLE t=0.480 z=-2.176992
SAMPLE t=1.494 z=-2.563881
SAMPLE t=2.507 z=-2.799170
SAMPLE t=3.507 z=-2.925697
SAMPLE t=4.517 z=-2.953370
SAMPLE t=5.529 z=-2.931989
SAMPLE t=6.541 z=-2.920944
SAMPLE t=7.552 z=-2.899101
SAMPLE t=8.563 z=-2.909809
SAMPLE t=9.575 z=-2.931178
SAMPLE t=10.590 z=-2.955112
SAMPLE t=11.598 z=-2.990248
SAMPLE t=12.612 z=-3.029033
SAMPLE t=13.624 z=-3.052052
SAMPLE t=14.637 z=-3.032298
```

5. 15 秒计数与收敛结果：

```text
COUNTS_15S {"ATTITUDE":250,"LOCAL_POSITION_NED":250,"GLOBAL_POSITION_INT":125,"COMMAND_ACK":3,"HEARTBEAT":15}
HEARTBEAT_MEAN_INTERVAL_SECONDS 1.007805
FINAL_Z -3.032298
ALTITUDE_ERROR_METERS 0.032298
QGC_PROTOCOL_ACCEPTANCE_PASS
```

脚本同时断言 `parser.checksumFailures === 0` 通过。15 秒内 HEARTBEAT 约 1 Hz，ATTITUDE/LOCAL_POSITION_NED 各约 16.7 Hz。临时脚本 `apps/server/qgc-acceptance.mjs` 已完成取证并删除。

6. 最终构建命令 `.\node_modules\.bin\tsc.cmd -b` 退出码为 0，无 TypeScript 错误。

7. 已知差异：`GLOBAL_POSITION_INT` 使用 NED↔WGS84 平面近似，适用范围为 ±50 km 且 |纬度| ≤75°；传感器没有真实硬件时延；当前版本无 RC 输入，`RC_CHANNELS_OVERRIDE` 可解码但未映射到控制。

## 端口拓扑

```text
QGroundControl（UDP 客户端式链接）
  绑定 0.0.0.0:14551
  发送 127.0.0.1:14550
        |
        v
AeroForge UDP server
  监听 0.0.0.0:14550
  仿真机 sysid=1/compid=1
  遥测回发最近合法对端 127.0.0.1:14551
```

QGC 自己绑定 14551、向 14550 发送，避免与 AeroForge 同时绑定 14550。取证时关闭 QGC，临时客户端改用 14552，避免 server 的单远端地址被两个进程交替抢占。该单远端限制是当前 server 的已知行为，不是 MAVLink 多链路实现。

## 人工目视检查

**【需人工目视】以下项目不能由命令行或协议断言替代。**

- [ ] 地图上出现并持续显示机体图标，位置随 LOCAL_POSITION_NED/GLOBAL_POSITION_INT 更新。
- [ ] 3D 视图中机体姿态随 ATTITUDE 更新，TAKEOFF 后相对高度上升约 1 m（从 NED `z=-2` 到 `z=-3`）。
- [ ] 推杆时观察 QGC 摇杆通道与 3D/地图响应。当前 server 未实现 RC 输入，因此不能把“摇杆界面动作”当作控制闭环通过；如需验证真实操纵响应，需另行接入并映射 RC_CHANNELS_OVERRIDE。

协议链路、ACK 和高度收敛已机器验证；上述三项保留为人工验收，不编造截图或视觉结论。
