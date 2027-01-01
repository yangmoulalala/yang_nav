# chassis_comm (v2)

C++20 ROS 2 零拷贝组件（`chassis_comm::ChassisCommNode`），负责上位机导航引擎与下位机 STM32H723（USB-CDC，推荐 udev 别名 `/dev/pnav_mcu`）或仿真底盘之间的导航二进制帧通信。

> 协议对齐与联调清单见 [docs/mcu_protocol_todo.md](../../../docs/mcu_protocol_todo.md)；二进制打包/解包实现在 `src/protocol_v2.cpp` 与 `include/chassis_comm/protocol_v2.hpp`。

## 统一控制边界（硬约定）

- **平移速度 `(vx, vy)`**：**`gimbal_nav`（大 yaw 雷达水平正前系）** 期望前/左平移速度（m/s），由下位机结合编码器实时投影至四轮。
- **旋转角速度 `wr`**：**仅控制底盘（`base_link`）自转角速度**（rad/s，俯视 CCW 为正）。
- **导航永远不控制云台旋转**：无论常态巡航、过矮洞、上斜坡还是双侧窄廊道，导航均不发送云台目标角，云台控制完全归下位机负责；过洞、上坡与窄廊道均仅通过 `wr` 将四向 90° 对称正方形底盘对齐到地形/廊道轴向。

## 导航下行 `0xA3`（24 字节，小端 + CRC16/MODBUS，随 `/cmd_vel` 透传）

```text
0xA3 | yaw_mode:u8 | vx:f32 | vy:f32 | wr:f32 | x:f32 | y:f32 | crc:u16
  0         1          2        6        10      14      18       22
```

- `yaw_mode`（来自 `/chassis/yaw_mode`，`std_msgs/msg/UInt8`）：
  - `0 = WIRE_FREE_SPIN`：常规巡航，下位机自由小陀螺（忽略 `wr`），请求展开（`UNFOLDED`）；
  - `1 = WIRE_NAV_WR`：上坡或双侧受限窄廊道，下位机停自由小陀螺并严格按 `wr` 旋转（`wr == 0` 锁向），请求展开；
  - `2 = WIRE_TUNNEL_DUCK`：过 250 mm 矮洞，下位机停自由小陀螺并严格按 `wr` 旋转，请求顺序互锁折叠（上位机等待收到 `fold_state == 2 (FOLDED)` 后再放行车体进洞）。
- `vx, vy`（来自 `/cmd_vel.linear.x/y`）：`gimbal_nav` 雷达正前系平移速度（m/s）。
- `wr`（来自 `/cmd_vel.angular.z`）：**底盘（`base_link`）旋转角速度**（rad/s，CCW 为正）。
- `x, y`（来自 `/localization/odometry`）：己方视角场地系自定位当前坐标（m）。
- 纯透传机制：收到新鲜 `/cmd_vel`（当前 `sentry_nav_core` 默认 50 Hz 发布）时立即发送一帧，不额外补发旧帧；仅当显式开启急停操控锁（`/chassis/pause_tx == true`，真车启动默认不锁定，解锁由下位机控制）或节点退出/断线时暂停下行，由下位机 500 ms 离线保护处理。定位超时或 `fold_state == FAULT` 时导航层仍持续发显式零速，不暂停下行。

## 导航上行 `0xA4`（17 字节，小端 + CRC16/MODBUS，200 Hz 非阻塞轮询）

```text
0xA4 | goal_valid:u8 | fold_state:u8 | yaw:f32 | x:f32 | y:f32 | crc:u16
  0          1               2            3       7      11       15
```

- `goal_valid`（`uint8`，`0 | 1`）：`> 1` 拒收计入 `bad_crc`；发布至 `/chassis/goal_valid`（`std_msgs/msg/Bool`）。为 `1` 时将己方视角场地目标坐标 `(x, y)` 无条件发布至 `/nav/goal_xy`（含 `(0, 0)`）；为 `0` 时不伺服坐标。
- `fold_state`（`uint8`，`0..4`）：`> 4` 拒收计入 `bad_crc`；发布至 `/chassis/fold_state`（`std_msgs/msg/UInt8`）：
  - `0 = UNFOLDED`（已展开，不可进洞）
  - `1 = FOLDING`（折叠中，不可进洞）
  - `2 = FOLDED`（已折叠到位，允许进洞）
  - `3 = UNFOLDING`（展开中，不可进洞）
  - `4 = FAULT`（故障，下位机强制停底盘，不可进洞）
- `yaw`（`float32`，rad）：下位机已校准零位的大 yaw 相对底盘编码器实测角（底盘 `+X` 到雷达 `+X`，CCW 为正；经 `encoder_yaw_sign` 方向校验并归一化至 `[-π, π]` 后发布至 `/chassis/big_yaw`）。
- 协议参数 `protocol`（默认 `v2`）：真车 `rmpp` 与 SimMaster `tunnel_sentry` 均使用 `v2`（24 字节 `0xA3` + 17 字节 `0xA4`）；仅需兼容历史 15 字节 `0xA4` 旧固件时才设为 `rmpp_v1`。

## ROS 话题汇总

| 话题 | 方向 | 类型 | 说明 |
| --- | --- | --- | --- |
| `/cmd_vel` | 订阅 | `geometry_msgs/msg/Twist` | `linear.x/y` 为大 yaw 雷达系速度，`angular.z` 为**底盘** `wr` |
| `/chassis/yaw_mode` | 订阅 | `std_msgs/msg/UInt8` | `0=FREE_SPIN / 1=NAV_WR / 2=TUNNEL_DUCK` |
| `/chassis/pause_tx` | 订阅 | `std_msgs/msg/Bool` | WebUI 操控锁急停（`true` 暂停下行触发离线保护） |
| `/localization/odometry` | 订阅 | `nav_msgs/msg/Odometry` | 自定位当前坐标 `(x, y)` |
| `/chassis/sim_goal_xy` | 订阅 | `geometry_msgs/msg/PointStamped` | `transport=sim` 模式下注入仿真目标点 |
| `/chassis/big_yaw` | 发布 | `std_msgs/msg/Float32` | 实测大 yaw 编码器角 `yaw`（rad） |
| `/chassis/fold_state` | 发布 | `std_msgs/msg/UInt8` | 下位机车体折叠五态 `0..4` |
| `/chassis/goal_valid` | 发布 | `std_msgs/msg/Bool` | 下位机目标有效标志（`0` 人工 / `1` 自主） |
| `/nav/goal_xy` | 发布 | `geometry_msgs/msg/PointStamped` | 下位机下发的场地目标坐标（仅 `goal_valid == 1` 发布） |
| `/chassis/status_json` | 发布 | `std_msgs/msg/String` | 10 Hz 链路状态、折叠态与收发统计 JSON |

## 构建与测试

```bash
cd /home/yang/yang_nav
source /opt/ros/jazzy/setup.bash
colcon build --packages-select chassis_comm --symlink-install
colcon test --packages-select chassis_comm --event-handlers console_direct+
```
