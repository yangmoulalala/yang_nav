# chassis_comm (v2)

C++20 ROS 2 零拷贝组件（`chassis_comm::ChassisCommNode`），负责上位机导航引擎与下位机 STM32H723（USB-CDC，推荐 udev 别名 `/dev/pnav_mcu`）或仿真底盘之间的导航二进制帧通信。

> 协议对齐与联调清单见 [docs/mcu_protocol_todo.md](../../../docs/mcu_protocol_todo.md)；二进制打包/解包实现在 `src/protocol_v2.cpp` 与 `include/chassis_comm/protocol_v2.hpp`。

## 统一控制边界（硬约定）

- **平移速度 `(vx, vy)`**：**`gimbal_nav`（大 yaw 雷达水平正前系）** 期望前/左平移速度（m/s），由下位机结合编码器实时投影至四轮。
- **旋转角速度 `wr`**：**仅控制底盘（`base_link`）自转角速度**（rad/s，俯视 CCW 为正）。
- **导航永远不控制云台旋转**：无论常态巡航、过矮洞、上斜坡还是双侧窄廊道，导航均不发送云台目标角，云台控制完全归下位机负责；过洞、上坡与窄廊道均仅通过 `wr` 将四向 90° 对称正方形底盘对齐到地形/廊道轴向。

## 架构与串口鲁棒特性

- **原子主通道消除跨话题竞态**：主订阅 `/chassis/command`（`localization_interfaces/msg/ChassisCommand`，50 Hz）单回调原子更新 `(yaw_mode, vx_gimbal, vy_gimbal, wr_chassis, self_x, self_y, pause_tx)` 并立即透传 `0xA3`；主发布 `/chassis/uplink`（`localization_interfaces/msg/McuUplink`，200 Hz）单帧原子发布 `(stamp, seq, goal_valid, fold_state, yaw_enc_rad, goal_x, goal_y)`。旧散列话题保留为只读兼容镜像（旧下行仅在超过 `0.25 s` 未收到新鲜 `/chassis/command` 时作为回退）。
- **`O(N)` 有界 `UplinkParser` 与单字节异常重同步**：内部滑动缓冲硬上限 `4096 B`（`kMaxBufferBytes = 4096`，`kCompactThreshold = 512` 延迟紧缩），单次喂入严格 `O(N)`；对于 **CRC16 通过但字段越界（`goal_valid > 1` / `fold_state > 4`）或含 `NaN/Inf`** 的异常帧，计入 `bad_crc` 并**仅前移 1 字节**重同步，确保不漏吞嵌套其中的合法 `0xA4` 帧。
- **非阻塞部分写入重试（Partial-Write Retry）**：下行 `write()` 遇到短写、`EAGAIN/EWOULDBLOCK` 或 `EINTR` 时，经 `poll(POLLOUT, 2 ms)` 最多重试 `3` 次（`kMaxTxWriteRetries = 3`）补发剩余字节而不误关串口（计入 `tx_partial_retries`）；仅在致命 I/O 错误或连续 `10` 次写入卡死（`kMaxConsecutiveTxStalls = 10`）后关闭端口并按 `reconnect_interval_s` 自动重连。
- **200 Hz 突发排空与 `RmppV1` 单调合成折叠步进**：上行定时器单拍非阻塞排空突发 USB-CDC 缓冲（至多 `32 × 256 B`），在合并为最新有效帧的同时严格保留 `goal_valid` 边沿跳变；兼容旧固件 `protocol=rmpp_v1` 时，按单调 `std::chrono::steady_clock`（`dt ∈ [0, 0.05] s`，满程 `0.40 s`）**每拍仅步进一次**合成 `fold_state`，绝不随突发帧数加速跳变。

## 导航下行 `0xA3`（24 字节，小端 + CRC16/MODBUS，随 `/chassis/command` 透传）

```text
0xA3 | yaw_mode:u8 | vx:f32 | vy:f32 | wr:f32 | x:f32 | y:f32 | crc:u16
  0         1          2        6        10      14      18       22
```

- `yaw_mode`（`ChassisCommand.yaw_mode`，兼容镜像 `/chassis/yaw_mode`）：
  - `0 = WIRE_FREE_SPIN`：常规巡航，下位机自由小陀螺（忽略 `wr`），请求展开（`UNFOLDED`）；
  - `1 = WIRE_NAV_WR`：上坡、近墙或双侧受限窄廊道（以及洞外锁车主动刹停），下位机停自由小陀螺并严格按 `wr` 旋转（`wr == 0` 锁向），请求展开；
  - `2 = WIRE_TUNNEL_DUCK`：过 250 mm 矮洞，下位机停自由小陀螺并严格按 `wr` 旋转，请求顺序互锁折叠（上位机等待收到 `fold_state == 2 (FOLDED)` 后再放行车体进洞）。
- `vx, vy`（`ChassisCommand.vx_gimbal / vy_gimbal`）：`gimbal_nav` 雷达正前系平移速度（m/s）。
- `wr`（`ChassisCommand.wr_chassis`）：**底盘（`base_link`）旋转角速度**（rad/s，CCW 为正）。
- `x, y`（`ChassisCommand.self_x / self_y`）：己方视角场地系自定位当前坐标（m）。
- **纯透传与 `set_lock(true)` 0.30 s 先刹停后停发契约**：收到新鲜 `/chassis/command`（`sentry_nav_core` 默认 50 Hz 发布）且 `pause_tx == false` 时立即发送一帧，不额外补发旧帧。当 WebUI 开启急停操控锁（`set_lock(true)`，真车启动默认不锁定）时，导航层**先连续 `0.30 s` 下发显式 `(0, 0, 0)` 主动刹车帧**（洞内保持 `yaw_mode = 2 (TUNNEL_DUCK)` 防卡顶，洞外切 `yaw_mode = 1 (NAV_WR)` 将平移与小陀螺同步刹零），**满 `0.30 s` 后再置位 `pause_tx = true` 停发下行帧**，对齐真车 `rmpp` STM32 500 ms 离线看门狗保护并消除直接断发导致的 `0.96–1.1 m` 惯性滑行；定位超时或 `fold_state == FAULT` 时导航层持续发显式零速，不暂停下行。

## 导航上行 `0xA4`（17 字节，小端 + CRC16/MODBUS，200 Hz 非阻塞轮询）

```text
0xA4 | goal_valid:u8 | fold_state:u8 | yaw:f32 | x:f32 | y:f32 | crc:u16
  0          1               2            3       7      11       15
```

- `goal_valid`（`uint8`，`0 | 1`）：`> 1` 拒收计入 `bad_crc` 并单字节重同步；随 `/chassis/uplink` 原子发布并镜像至 `/chassis/goal_valid`。为 `1` 时同步将己方视角场地目标坐标 `(x, y)`（含 `(0, 0)`）镜像至 `/nav/goal_xy`；为 `0` 时不伺服坐标。
- `fold_state`（`uint8`，`0..4`）：`> 4` 拒收计入 `bad_crc` 并单字节重同步；随 `/chassis/uplink` 原子发布并镜像至 `/chassis/fold_state`：
  - `0 = UNFOLDED`（已展开，不可进洞）
  - `1 = FOLDING`（折叠中，不可进洞）
  - `2 = FOLDED`（已折叠到位，允许进洞）
  - `3 = UNFOLDING`（展开中，不可进洞）
  - `4 = FAULT`（故障，下位机强制停底盘，不可进洞）
- `yaw`（`float32`，rad）：下位机已校准零位的大 yaw 相对底盘编码器实测角（底盘 `+X` 到雷达 `+X`，CCW 为正；经 `encoder_yaw_sign` 方向校验并归一化至 `[-π, π]` 后随 `/chassis/uplink` 原子发布并镜像至 `/chassis/big_yaw`）。
- 协议参数 `protocol`（默认 `v2`）：真车 `rmpp` 与 SimMaster `tunnel_sentry` 均使用 `v2`（24 字节 `0xA3` + 17 字节 `0xA4`）；仅需兼容历史 15 字节 `0xA4` 旧固件时才设为 `rmpp_v1`（自动以单调 `steady_clock` 每拍步进合成 `fold_state`）。

## ROS 话题汇总

| 话题 | 方向 | 类型 | 说明 |
| --- | --- | --- | --- |
| `/chassis/command` | **主订阅** | `localization_interfaces/msg/ChassisCommand` | **50 Hz 原子下行主通道**（单帧含 `yaw_mode`, `vx/vy_gimbal`, `wr_chassis`, `self_x/y`, `pause_tx`） |
| `/chassis/uplink` | **主发布** | `localization_interfaces/msg/McuUplink` | **200 Hz 原子上行主通道**（单帧含 `goal_valid`, `fold_state`, `yaw_enc_rad`, `goal_x/y`） |
| `/cmd_vel` | 兼容回退订阅 | `geometry_msgs/msg/Twist` | 仅当无新鲜 `/chassis/command`（`> 0.25 s`）时生效 |
| `/chassis/yaw_mode` | 兼容回退订阅 | `std_msgs/msg/UInt8` | 兼容旧下行回退通道（`0=FREE_SPIN / 1=NAV_WR / 2=TUNNEL_DUCK`） |
| `/chassis/pause_tx` | 兼容回退订阅 | `std_msgs/msg/Bool` | 兼容旧急停操控锁回退通道（`true` 暂停下行） |
| `/localization/odometry` | 兼容回退订阅 | `nav_msgs/msg/Odometry` | 兼容旧下行回退通道的自定位 `(x, y)` |
| `/chassis/sim_goal_xy` | 订阅 | `geometry_msgs/msg/PointStamped` | `transport=sim` 模式下注入仿真目标点 |
| `/chassis/big_yaw` | 只读镜像发布 | `std_msgs/msg/Float32` | 实测大 yaw 编码器角 `yaw`（rad） |
| `/chassis/fold_state` | 只读镜像发布 | `std_msgs/msg/UInt8` | 下位机车体折叠五态 `0..4` |
| `/chassis/goal_valid` | 只读镜像发布 | `std_msgs/msg/Bool` | 下位机目标有效标志（`0` 人工 / `1` 自主） |
| `/nav/goal_xy` | 只读镜像发布 | `geometry_msgs/msg/PointStamped` | 下位机下发的场地目标坐标（仅 `goal_valid == 1` 发布） |
| `/chassis/status_json` | 发布 | `std_msgs/msg/String` | 10 Hz 链路状态、`cmd_source`（`atomic/legacy`）、折叠态、部分写重试与收发统计 JSON |

## 构建与测试

```bash
cd /home/yang/yang_nav
source /opt/ros/jazzy/setup.bash
colcon build --packages-select chassis_comm --symlink-install
colcon test --packages-select chassis_comm --event-handlers console_direct+
```
