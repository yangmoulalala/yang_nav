# STM32H723 USB-CDC 真车串口协议对齐 TODO

> 当前 `refactor/sentry-nav-v2` 分支已将上下位机通信逻辑解耦到 `src/platform/chassis_comm`（C++20 组件），并在仿真与 PTY 回归中完整验证了逻辑语义。待与电控最终确认真车字节帧定义后，**只需修改 `src/platform/chassis_comm/src/protocol_codec.cpp` 一个文件即可无痛切换至真车**。

> **统一控制边界（已与电控对齐）**：
> - 下行 `(vx, vy)` 是 **`gimbal_nav`（云台水平正前系）** 期望平移速度；
> - 下行 `wr` **仅控制底盘（`base_link`）旋转角速度**；
> - **导航永远不控制云台 yaw**（包括过洞与上坡，云台旋转完全交由电控/自瞄控制）；
> - 过洞与上坡均按底盘 **四面 90° 完全对称**对齐。

## 待电控确认项

- [ ] **`[TODO-MCU-1]` 敲定 STM32H723 CherryUSB 双路 CDC 上下行二进制帧定义**
  - **上行帧（STM32 → MiniPC，建议 100~200 Hz，小端 + CRC16/MODBUS）**：
    - `yaw_enc` (`float32`, rad)：实测底盘 `+X` 到云台 `gimbal_nav +X` 编码器夹角（俯视 CCW 为正）；
    - `goal_x, goal_y` (`float32`, m)：己方视角场地坐标系目标坐标（上位机对含 `(0,0)` 在内的所有有限值无条件伺服）。
  - **下行帧（MiniPC → STM32，100 Hz，小端 + CRC16/MODBUS）**：
    - `yaw_mode` (`uint8`, `0|1|2`)：显式解耦底盘旋转与变形控制权，避免上坡对齐后 `wr=0` 误触发小陀螺：
      - `0 = FREE_SPIN`：下位机自由决定是否小陀螺，机身正常高度；
      - `1 = NAV_WR`：下位机停自由小陀螺，底盘严格按 `wr` 旋转（即使 `wr == 0` 也锁定当前底盘朝向），机身正常高度（仅用于 `SLOPE` 上斜坡 90° 对齐，台阶/飞坡/起伏区不启此模式）；
      - `2 = TUNNEL_DUCK`：下位机停自由小陀螺 + 机械压低至 240mm，底盘旋转严格听从 `wr`（用于过 250mm 矮洞，不控制云台，压低时间由 `±1.0 m` 触发框保证，不要求回传 `deform_state`）；
    - `vx, vy` (`float32`, m/s)：`gimbal_nav`（云台水平正前系）期望平移速度，由 STM32 本地 1kHz 硬件中断读取编码器实时投影至四轮；
    - `wr` (`float32`, rad/s)：**底盘（`base_link`）**期望旋转角速度（CCW 为正，**不控制云台**）；
    - `self_x, self_y` (`float32`, m)：己方视角场地系实时坐标回传。
  - **输出原则**：不设额外心跳/控制新鲜度停发门控，避免抖动误杀导航；仅在 Web 手动开启急停操控锁时暂停发送下行帧。

- [ ] **`[TODO-MCU-2]` 真车设备固定别名与零位标定**
  - 使用 WebUI「通信诊断」页一键生成 `/etc/udev/rules.d/99-pnav-mcu.rules` 绑定 `/dev/pnav_mcu`，防止 STM32H723 双路 CherryUSB CDC 与自瞄 `pvision` 串口号随机互换（`/dev/ttyACM0` vs `/dev/ttyACM1`）；
  - 实车核验 `yaw_enc` 零位偏置及逆时针正方向，测量双路 CDC 并发下 200Hz 上行 + 100Hz 下行的丢包率与抖动。

- [ ] **`[TODO-MCU-3]` 过洞变形机构与小陀螺切换实测标定**
  - 实测下位机收到 `yaw_mode = 2 (TUNNEL_DUCK)` 后从 ~400mm 压低至 240mm 的实际耗时（压低时间完全靠 `±1.0 m` 外扩触发框保证，提前边走边对齐）；
  - 实测从 120 RPM 小陀螺切换至停旋对齐的实际减速耗时，微调 `config/navigation.yaml` 中的 `tunnel_trigger_margin_m` 与 `max_wr`。
