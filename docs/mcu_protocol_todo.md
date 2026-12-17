# STM32H723 USB-CDC 真车串口协议对齐 TODO

> 当前 `refactor/sentry-nav-v2` 分支已将上下位机通信逻辑解耦到 `src/platform/chassis_comm`（C++20 ROS 2 组件），并在仿真与协议编解码单元测试（`test_protocol_v2.cpp`）中验证了逻辑语义。待与电控最终确认真车字节帧定义后，**只需修改 `src/platform/chassis_comm/src/protocol_v2.cpp`（若帧头、帧长或字段结构变化，同步修改 `include/chassis_comm/protocol_v2.hpp`）即可切换至真车**。

> **统一控制边界（已与电控对齐）**：
> - 下行 `(vx, vy)` 是 **`gimbal_nav`（云台水平正前系）** 期望平移速度；
> - 下行 `wr` **仅控制底盘（`base_link`）旋转角速度**；
> - **导航永远不控制云台 yaw**（包括过洞、上坡与双侧窄廊道，云台旋转完全交由电控/自瞄控制）；
> - 过洞、上坡与双侧窄廊道均按底盘 **四面 90° 完全对称**对齐。

## 待电控确认项

- [ ] **`[TODO-MCU-1]` 敲定 STM32H723 CherryUSB 双路 CDC 上下行二进制帧定义**
  - **上行帧 `0xA4`（STM32 → MiniPC，16 字节，小端 + CRC16/MODBUS；上位机 200 Hz 非阻塞轮询接收）**：
    ```text
    A4 | goal_valid:u8 | yaw_enc:f32 | goal_x:f32 | goal_y:f32 | crc:u16
     0         1              2            6           10          14
    ```
    - `goal_valid` (`uint8`, `0|1`)：目标坐标有效标志（`> 1` 视为非法帧拒收；为 `1` 时上位机发布至 `/nav/goal_xy`，对含 `(0,0)` 在内的所有有限值无条件伺服）；
    - `yaw_enc` (`float32`, rad)：电控反馈的**已校准零位**云台 yaw 编码器夹角（实测底盘 `+X` 到云台 `gimbal_nav +X`，俯视 CCW 为正；上位机不再叠加零点偏置，仅按 `config/hardware.yaml` 的 `encoder_yaw_sign` 校验方向后归一化至 `[-π, π]`）；
    - `goal_x, goal_y` (`float32`, m)：己方视角场地坐标系目标坐标。
  - **下行帧 `0xA3`（MiniPC → STM32，24 字节，小端 + CRC16/MODBUS；纯透传随 `/cmd_vel` 发送，当前导航主循环默认 50 Hz）**：
    ```text
    A3 | yaw_mode:u8 | vx:f32 | vy:f32 | wr:f32 | self_x:f32 | self_y:f32 | crc:u16
     0        1           2        6       10         14           18         22
    ```
    - `yaw_mode` (`uint8`, `0|1|2`)：显式解耦底盘旋转与变形控制权，避免对齐后 `wr=0` 误触发小陀螺：
      - `0 = WIRE_FREE_SPIN`：下位机自由决定是否小陀螺，机身正常高度；
      - `1 = WIRE_NAV_WR`：下位机停自由小陀螺，底盘严格按 `wr` 旋转（即使 `wr == 0` 也锁定当前底盘朝向），机身正常高度（用于 `SLOPE` 上斜坡及**双侧受限窄廊道** 90° 对齐，普通平地台阶/飞坡/起伏区本身不启此模式）；
      - `2 = WIRE_TUNNEL_DUCK`：下位机停自由小陀螺 + 机械压低至 240mm，底盘旋转严格听从 `wr`（用于过 250mm 矮洞，不控制云台；压低提前量由独立缩头框 `passage.tunnel_duck_margin_m = 0.45 m` 与沿路径前瞻 `max(0.75 m, speed × 0.55 s)` 保证，不要求回传 `deform_state`）；
    - `vx, vy` (`float32`, m/s)：`gimbal_nav`（云台水平正前系）期望平移速度，由 STM32 本地 1kHz 硬件中断读取编码器实时投影至四轮；
    - `wr` (`float32`, rad/s)：**底盘（`base_link`）**期望旋转角速度（CCW 为正，**不控制云台**）；
    - `self_x, self_y` (`float32`, m)：己方视角场地系实时坐标回传（来自 `/localization/odometry`）。
  - **输出与安全原则**：
    - `ChassisCommNode` 采用纯透传机制（不设额外心跳重发或独立 TX 定时补发），仅在收到新鲜 `/cmd_vel` 时发送一帧；
    - **仅在急停操控锁激活（`/chassis/pause_tx == true`，真车启动默认锁定，需在 WebUI 手动解锁）时暂停发送下行帧**，由下位机离线看门狗整车停转；
    - 当 `/localization/odometry` 未收到或超时（默认 `controller.odom_timeout_s = 0.50 s`）时，导航层不停发帧，而是持续发送显式零速 `(vx=0, vy=0, wr=0)` 保持原地静止。
    - 确认真车下位机看门狗超时与 50 Hz 下行节拍是否匹配（若电控硬性要求 100 Hz 下行，需同步调整 `nav_node` 控制频率或在 `chassis_comm` 增加定时重发）。

- [ ] **`[TODO-MCU-2]` 真车设备固定别名与通信联调**
  - 手动配置 `/etc/udev/rules.d/99-pnav-mcu.rules` 绑定 `/dev/pnav_mcu`（`config/hardware.yaml` 中 `chassis.serial_port` 默认值；当前 WebUI 尚未实现 udev 一键生成页），防止 STM32H723 双路 CherryUSB CDC 与自瞄 `pvision` 串口号随机互换（`/dev/ttyACM0` vs `/dev/ttyACM1`）；
  - 云台 yaw 编码器零位已在电控端完成校准（上位机已移除零点偏置配置）；实车仅需核验 `yaw_enc` 逆时针正方向（对应 `config/hardware.yaml` 的 `chassis.encoder_yaw_sign`），并在双路 CDC 并发下测量 200 Hz 上行 + 50 Hz 下行的丢包率与抖动（并可补充真机/PTY 环回回归测试）。

- [ ] **`[TODO-MCU-3]` 过洞变形机构与小陀螺切换实测标定**
  - 实测下位机收到 `yaw_mode = 2 (WIRE_TUNNEL_DUCK)` 后从 ~400mm 压低至 240mm 的实际耗时，确认当前 `passage.tunnel_duck_margin_m`（默认 `0.45 m`）+ 路径前瞻 `max(0.75 m, speed × 0.55 s)` 是否留足提前量；
  - 实测从 120 RPM 小陀螺切换至停旋对齐的实际减速耗时，按实测表现微调 `config/navigation.yaml` 中的 `passage.tunnel_duck_margin_m`、`passage.tunnel_exit_hysteresis_m` 与 `controller.max_wr_radps`（默认 `2.8 rad/s`）；注：`passage.tunnel_trigger_margin_m`（默认 `1.0 m`）现仅用于隧道走廊局部代价与近场漂移射线擦除范围，不再直接触发缩头。
