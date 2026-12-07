# chassis_comm (v2)

C++20 ROS 2 零拷贝组件（`chassis_comm::ChassisCommNode`），负责上位机导航引擎与下位机 STM32H723（CherryUSB 双路 CDC，推荐 udev 别名 `/dev/pnav_mcu`）或仿真底盘之间的二进制帧通信。

> 真实硬件字节帧对齐清单见 [docs/mcu_protocol_todo.md](../../../docs/mcu_protocol_todo.md)；只需修改 `src/protocol_v2.cpp` 一处即可切换实车字节定义。

## 统一控制边界（硬约定）

- **平移速度 `(vx, vy)`**：**`gimbal_nav`（云台水平正前系）** 期望前/左平移速度（m/s），由下位机在本地 1kHz 中断内结合编码器 `yaw_enc` 实时投影至四轮。
- **旋转角速度 `wr`**：**仅控制底盘（`base_link`）自转角速度**（rad/s，俯视 CCW 为正）。
- **导航永远不控制云台旋转**：无论常态巡航、过矮洞还是上斜坡，导航均不发送云台目标角，大云台 yaw 完全归电控/自瞄控制；过洞与上坡均仅通过 `wr` 将四向 90° 对称正方形底盘对齐到地形轴向。

## 导航下行 A3（24 字节，小端 + CRC16/MODBUS）

```text
A3 | yaw_mode:u8 | vx:f32 | vy:f32 | wr:f32 | self_x:f32 | self_y:f32 | crc:u16
 0        1           2        6       10         14           18         22
```

- `yaw_mode`（来自 `/chassis/yaw_mode`，`std_msgs/msg/UInt8`）：
  - `0 = WIRE_FREE_SPIN`：常规高度，下位机自由小陀螺（忽略 `wr`）；
  - `1 = WIRE_NAV_WR`：常规高度，下位机停自由小陀螺，底盘严格按 `wr` 旋转（即使 `wr == 0` 也锁住当前底盘朝向，用于 `TERRAIN_SLOPE` 上坡 90° 四向对称对齐）；
  - `2 = WIRE_TUNNEL_DUCK`：下位机停自由小陀螺 + 机械压低至 240mm，底盘旋转严格听从 `wr`（用于过 250mm 矮洞，提前 1.0 m 触发框保证压低时间与边走边对齐，不控制云台）。
- `vx, vy`（来自 `/cmd_vel.linear.x/y`）：`gimbal_nav` 云台系平移速度（m/s）。
- `wr`（来自 `/cmd_vel.angular.z`）：**底盘（`base_link`）旋转角速度**（rad/s，CCW 为正）。
- `self_x, self_y`（来自 `/localization/odometry`）：己方视角场地系自身坐标（m）。
- 纯透传机制：收到新鲜 `/cmd_vel` 时发送一帧；仅当 WebUI 急停操控锁激活（`/chassis/pause_tx == true`）或节点退出/断线时暂停下行，由下位机 100ms 离线看门狗整车停转。

## 导航上行 A4（16 字节，小端 + CRC16/MODBUS，200Hz 非阻塞轮询）

```text
A4 | goal_valid:u8 | yaw_enc:f32 | goal_x:f32 | goal_y:f32 | crc:u16
 0         1              2            6           10          14
```

- `yaw_enc`：从底盘 `+X` 到云台 `gimbal_nav +X` 的编码器实测角（rad，CCW 为正），发布至 `/chassis/big_yaw`（`std_msgs/msg/Float32`）。
- `goal_valid` + `(goal_x, goal_y)`：当 `goal_valid != 0` 时，将己方视角场地坐标无条件发布至 `/nav/goal_xy`（`geometry_msgs/msg/PointStamped`，含 `(0, 0)` 无特殊值特判）。

## ROS 话题汇总

| 话题 | 方向 | 类型 | 说明 |
| --- | --- | --- | --- |
| `/cmd_vel` | 订阅 | `geometry_msgs/msg/Twist` | `linear.x/y` 为云台系速度，`angular.z` 为**底盘** `wr` |
| `/chassis/yaw_mode` | 订阅 | `std_msgs/msg/UInt8` | `0=FREE_SPIN / 1=NAV_WR / 2=TUNNEL_DUCK` |
| `/chassis/pause_tx` | 订阅 | `std_msgs/msg/Bool` | WebUI 操控锁急停（`true` 暂停下行触发看门狗） |
| `/localization/odometry` | 订阅 | `nav_msgs/msg/Odometry` | 自身坐标 `(self_x, self_y)` |
| `/chassis/big_yaw` | 发布 | `std_msgs/msg/Float32` | 实测编码器角 `yaw_enc`（rad） |
| `/nav/goal_xy` | 发布 | `geometry_msgs/msg/PointStamped` | 下位机下发的场地目标坐标 |
| `/chassis/status_json` | 发布 | `std_msgs/msg/String` | 10Hz 链路状态与收发统计 JSON |

## 构建与测试

```bash
cd /home/yang/yang_nav
source /opt/ros/jazzy/setup.bash
colcon build --packages-select chassis_comm --symlink-install
colcon test --packages-select chassis_comm --event-handlers console_direct+
```
