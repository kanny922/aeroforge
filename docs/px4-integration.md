# AeroForge PX4 / QGroundControl 接入

## 1. 快速开始

先构建整个工作区：

```bash
pnpm install
pnpm build
```

启动 Mode B（AeroForge 作为 SITL 替身，QGroundControl 直接连接）：

```bash
node apps/server/dist/index.js --mode b --port 14550 --level mission/levels/square-01.json
```

启动 Mode A（AeroForge 作为被控对象，等待外部飞控/离线控制端发位置指令）：

```bash
node apps/server/dist/index.js --mode a --port 14550 --level mission/levels/square-01.json
```

仿真机身份固定为 `system_id=1 / component_id=1`；地面站默认身份为 `255 / 190`。
服务绑定 `0.0.0.0:<port>`，只实现 UDP，不监听 TCP/Serial。

### 服务端交互命令

服务运行时在 stdin 逐行输入：

```text
arm      解锁并开始推进
disarm   上锁并冻结仿真
takeoff  自动解锁，飞到 3 m AGL（NED z = -3）
land     开始降落，近地后自动 DISARM
reset    恢复初始状态、清空控制与参考，回到 DISARM
status   输出 JSON 状态
quit     停止服务
```

## 2. 模式 A：外部 PX4 发位置指令

Mode A 处理 `SET_POSITION_TARGET_LOCAL_NED(84)`，支持：

- `MAV_FRAME_LOCAL_NED=1`：直接使用目标坐标；
- `MAV_FRAME_LOCAL_OFFSET_NED=7`：目标加上本地 home；
- type mask 中 x/y/z、速度、加速度、yaw、yaw rate 的 ignore 位。

支持的 `COMMAND_LONG`：

| command | 名称 | 行为 |
|---:|---|---|
| 400 | `MAV_CMD_COMPONENT_ARM_DISARM` | param1 > 0.5 解锁，否则上锁 |
| 22 | `MAV_CMD_NAV_TAKEOFF` | 自动解锁，目标高度固定 3 m |
| 21 | `MAV_CMD_NAV_LAND` | 降落 |
| 246 | `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` | 作为 reset 命令复位 |

如果只是验证 PX4 飞控发出的离线指令，可在 PX4-Autopilot 仓库启动标准 SITL：

```bash
cd PX4-Autopilot
make px4_sitl gz_x500
```

随后把 PX4 的一个 GCS/Offboard MAVLink 实例指向 AeroForge：

```text
127.0.0.1:<AeroForge UDP port>
```

PX4 仍运行自己的内部 Gazebo 模型；AeroForge 是第二个被控对象，不是 Gazebo 的替代后端。
若目标是让 AeroForge **完整替换** PX4 的物理/传感器后端，还需要实现 PX4 的 Simulator MAVLink API
（当前文档对应 TCP 4560 与 lockstep）；本服务尚未实现该接口，不能只把 Simulator 端口改成 14550。

## 3. 模式 B：QGroundControl 直连

1. 启动上面的 Mode B 服务。
2. 在 QGroundControl 的 Application Settings → Comm Links 添加 UDP 连接，目标为
   `127.0.0.1:14550`（端口不同时同步修改服务 `--port`）。
3. 连接后等待 1 Hz `HEARTBEAT`。车辆应显示四旋翼、PX4 自动驾驶仪、MAVLink 2。
4. 地图位置来自 `GLOBAL_POSITION_INT`；3D 姿态来自 `ATTITUDE`。
5. 使用 QGC 的 Takeoff/Land 流程，或使用上面的 CLI 命令执行功能验证。

Mode B 的发送频率：

| 消息 | 标称频率 |
|---|---:|
| `HEARTBEAT(0)` | 1 Hz |
| `ATTITUDE(30)` | 20 Hz |
| `LOCAL_POSITION_NED(32)` | 20 Hz |
| `GLOBAL_POSITION_INT(33)` | 10 Hz |

事件循环繁忙时实际 UDP 频率可能低于标称值；验收只要求 ATTITUDE/LOCAL_POSITION ≥ 10 Hz。

## 4. pymavlink 交叉验证

安装仅用于验收，不是 AeroForge 运行依赖：

```bash
pip install pymavlink
```

Linux/macOS 上服务监听 14550 时，客户端使用临时源端口：

```bash
python - <<'PY'
from pymavlink import mavutil
m = mavutil.mavlink_connection('udpout:127.0.0.1:14550')
m.mav.heartbeat_send(2, 12, 0, 0, 3)
hb = m.recv_match(type='HEARTBEAT', blocking=True, timeout=5)
print(hb)
assert (hb.type, hb.autopilot, hb.mavlink_version) == (2, 12, 3)
PY
```

Windows 版 pymavlink 的 `udpout` 会尝试绑定目标端口，可能与服务端口冲突。可使用
`udpin` 绑定另一个源端口，再用 pymavlink 生成的帧直接 `sendto`：

```python
from pymavlink import mavutil
from pymavlink.dialects.v20 import common

m = mavutil.mavlink_connection('udpin:127.0.0.1:14551')
dest = ('127.0.0.1', 14550)
wire = common.MAVLink_heartbeat_message(2, 12, 0, 0, 3, 3).pack(m.mav)
m.port.sendto(wire, dest)
hb = m.recv_match(type='HEARTBEAT', blocking=True, timeout=5)
print(hb)
assert (hb.type, hb.autopilot, hb.mavlink_version) == (2, 12, 3)
```

发送 ARM / TAKEOFF：

```python
send = lambda msg: m.port.sendto(msg.pack(m.mav), dest)
send(common.MAVLink_command_long_message(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0))
print(m.recv_match(type='COMMAND_ACK', blocking=True, timeout=3))
send(common.MAVLink_command_long_message(1, 1, 22, 0, 0, 0, 0, 0, 0, 0, 0))
print(m.recv_match(type='COMMAND_ACK', blocking=True, timeout=3))
pos = m.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=3)
print(pos.x, pos.y, pos.z)
```

## 5. Wireshark

抓取 UDP 14550 后使用过滤：

```text
udp.port == 14550
```

进一步按消息过滤：

```text
udp.port == 14550 && mavlink.msgid == 0
udp.port == 14550 && mavlink.msgid == 30
udp.port == 14550 && mavlink.msgid == 32
```

重点检查：

- `HEARTBEAT` 每秒约 1 帧，sysid=1、compid=1、type=2、autopilot=12；
- `ATTITUDE` 与 `LOCAL_POSITION_NED` 合计持续 ≥ 10 Hz；
- `COMMAND_ACK` 的 command/result 与请求一致；
- 炸机后没有 ATTITUDE/位置遥测，但 HEARTBEAT 仍持续。

## 6. 炸机、降落与复位

- 物理内核 `detectContact` 命中后立即钳停；服务进入 `crashed`。
- 炸机后停止 ATTITUDE、LOCAL_POSITION_NED、GLOBAL_POSITION_INT，HEARTBEAT 继续。
- 炸机 HEARTBEAT 的 `custom_mode` 置 `0x8000`，`system_status=MAV_STATE_CRITICAL`。
- LAND 在近地且下降速度受控后自动 DISARM，避免把正常着陆误判为炸机。
- `COMMAND_LONG 246` 或 CLI `reset` 可恢复初始状态。

## 7. 已知差异与边界

- `GLOBAL_POSITION_INT` 使用局部 NED ↔ WGS84 平面近似：纬度 `1/111320` 度/米，
  经度按 `cos(lat0)` 缩放；仅适用于参考点 ±50 km、|lat0| ≤ 75° 的算法验证。
- 没有真实硬件传感器时延、总线抖动、GPS 多路径或链路丢包模型；网络层仍可能丢包/乱序。
- `RC_CHANNELS_OVERRIDE` 能解码，但没有 RC 输入链路，不会映射到控制量。
- 支持签名帧长度跳过，但不验证 MAVLink 签名。
- 只实现任务要求的 10 类消息，不是完整 PX4 飞控；QGC 高级设置、参数浏览、任务上传、
  视频、罗盘校准等流程需要额外消息与状态机。
- 尚未实现 PX4 Simulator MAVLink API、lockstep 与完整硬件在环语义。
- ARM 前不推进物理，避免地面静止状态自由落体；DISARM 后冻结。
- TAKEOFF 固定 3 m AGL，LAND 固定近地参考，不能通过 TAKEOFF param7 改高度。

## 8. 参考

- [PX4 仿真总览](https://docs.px4.io/main/zh/simulation/)
- [PX4 构建目标与 none 仿真器](https://docs.px4.io/v1.13/zh/dev_setup/building_px4)
- [QGroundControl 通信连接](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/settings_tools/comm_links.html)
