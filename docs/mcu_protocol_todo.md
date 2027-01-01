# STM32H723 USB-CDC 导航通信协议对齐与联调清单

> 当前 `main` 分支（v2 架构）已按最新导航通信协议完成上位机端对接：
> - `src/platform/chassis_comm`（`protocol_v2.hpp/.cpp`、`chassis_comm_node.hpp/.cpp`）：实现 24 字节下行 `0xA3`、17 字节上行 `0xA4`（含 `fold_state` 五态反馈）、CRC16/MODBUS 校验及参考帧单元测试；
> - `src/navigation/sentry_nav_core`（`terrain_grid`、`nav_engine`、`nav_node`）：实现过洞进洞门控（确认 `fold_state == 2 (FOLDED)` 前在洞口外停靠并对齐底盘朝向）、`fold_state == 4 (FAULT)` 停车等待与持续故障封洞绕路、以及 `goal_valid` 目标有效性管理。

> **统一控制边界**：
> - 底盘系（`base_link`）与雷达/大 yaw 正前系（`gimbal_nav`）均取 **X 向前、Y 向左、Z 向上**，俯视绕 +Z 轴**逆时针（CCW）为正**；
> - 下行 `(vx, vy)` 是 **`gimbal_nav`（大 yaw 正前系）** 期望平移速度（m/s）；
> - 下行 `wr` **仅控制底盘（`base_link`）旋转角速度**（rad/s，CCW 为正）；
> - **导航永远不控制云台 yaw**（包括过洞、上坡与双侧窄廊道，大云台旋转完全由下位机负责）；
> - 过洞、上坡与双侧窄廊道均按底盘 **四面 90° 完全对称**对齐。

## 协议定稿与联调项

- [x] **`[TODO-MCU-1]` 对齐 STM32H723 USB-CDC 导航上下行二进制帧定义与过洞握手逻辑**
  - **通用约定**：每帧 = 1 字节帧头 + 载荷 + CRC16/MODBUS（初值 `0xFFFF`，反射多项式 `0xA001`，覆盖帧头至 CRC 前全部字节，低字节在前）；浮点小端 IEEE 754 `float32`，整数小端；导航角度与角速度用 rad / rad/s，坐标用 m，速度用 m/s。
  - **下行帧 `0xA3`（上位机 → 板，24 字节，50 Hz 纯透传）**：
    ```text
    0xA3 | yaw_mode:u8 | vx:f32 | vy:f32 | wr:f32 | x:f32 | y:f32 | crc:u16
      0         1          2        6        10      14      18       22
    ```
    - `yaw_mode` (`uint8`, `0|1|2`)：
      - `0 = FREE_SPIN`：常规巡航，自由小陀螺（忽略 `wr`），请求展开（`UNFOLDED`）；
      - `1 = NAV_WR`：上斜坡 / 双侧窄廊道对齐，停自由小陀螺并严格按 `wr` 旋转（`wr = 0` 时锁向），请求展开；
      - `2 = TUNNEL_DUCK`：过 250 mm 矮洞，停自由小陀螺并严格按 `wr` 旋转，请求顺序互锁折叠（`FOLDED`）；
      - `≥ 3` 非法值下位机按 `FREE_SPIN` + 展开请求处理，上位机编码器拒绝非法枚举。
    - `vx, vy` (`float32`, m/s)：大 yaw 雷达系前/左向期望平移速度；
    - `wr` (`float32`, rad/s)：**底盘（`base_link`）**期望旋转角速度（CCW 为正）；
    - `x, y` (`float32`, m)：上位机自定位当前场地坐标（来自 `/localization/odometry`）。
  - **上行帧 `0xA4`（板 → 上位机，17 字节，200 Hz 非阻塞轮询）**：
    ```text
    0xA4 | goal_valid:u8 | fold_state:u8 | yaw:f32 | x:f32 | y:f32 | crc:u16
      0          1               2            3       7      11       15
    ```
    - `goal_valid` (`uint8`, `0|1`)：`1` 自主模式有效目标（含 `(0, 0)` 无条件伺服，发布至 `/nav/goal_xy`）；`0` 人工遥控模式无有效目标（不伺服坐标，并清除来自下位机的旧目标，不清除 WebUI 手动调试目标）；`> 1` 拒收计入 `bad_crc`；
    - `fold_state` (`uint8`, `0..4`)：车体折叠五态（`> 4` 拒收计入 `bad_crc`，发布至 `/chassis/fold_state`）：
      - `0 = UNFOLDED`（已展开，不可进洞）
      - `1 = FOLDING`（折叠中，不可进洞）
      - `2 = FOLDED`（已折叠到位，**允许进洞**）
      - `3 = UNFOLDING`（展开中，不可进洞）
      - `4 = FAULT`（故障：云台电机离线或二次超时，**下位机强制停底盘**，不可进洞）
    - `yaw` (`float32`, rad)：下位机已校准零位的大 yaw 相对底盘编码器实测角（底盘 `+X` 到雷达 `+X`，CCW 为正；上位机仅按 `config/hardware.yaml` 的 `encoder_yaw_sign` 校验方向后归一化至 `[-π, π]`，发布至 `/chassis/big_yaw`）；
    - `x, y` (`float32`, m)：己方视角场地系目标坐标。
  - **过洞握手与异常处置约定**：
    - **进洞门控**：下发 `yaw_mode = 2 (TUNNEL_DUCK)` 后，上位机必须收到新鲜 `fold_state == 2 (FOLDED)` 才放行车体进入矮洞（下位机折叠途中不主动限速）；未到位前在洞口外按 `R_circ + passage.tunnel_fold_gate_margin_m` 平滑减速停靠（`WAITING_FOLD`）并持续用 `wr` 对齐洞口朝向；
    - **`FAULT (4)` 处置**：收到 `fold_state == 4` 时上位机进入 `FOLD_FAULT` 并持续发送零速 `(vx=0, vy=0, wr=0)`（不暂停下行心跳，洞内保持 `TUNNEL_DUCK` 不提前抬头），等待下位机自恢复上报 `0 / 2`；若在洞外持续 `FAULT` 超过 `passage.fold_fault_reroute_s`（默认 `3.0 s`），临时封禁该隧道并在恢复后绕行替代路径；
    - **出洞裕量**：车身完全离开隧道缩头框 + 迟滞（`bodyCompletelyOutsideTunnel`）后再切回 `FREE_SPIN / NAV_WR`，避免过早抬头顶洞顶触发下位机 5 s 超时回退与 1 s 冷却；
    - **急停与定位超时区分**：急停操控锁激活（`/chassis/pause_tx == true`）时停发 `0xA3`（触发下位机 500 ms 断联保护；过洞/非展开态下位机锁存折叠并停转）；定位超时（`controller.odom_timeout_s = 0.50 s`）时持续发送显式零速 `(vx=0, vy=0, wr=0)` 保持心跳在线。

  - **旧固件兼容（`protocol: rmpp_v1`）**：当前 `rmpp`（`jelly_sentry`）及 SimMaster 内置 `tunnel_sentry` 固件均已采用 **v2** 协议（24 字节 `0xA3` / 17 字节 `0xA4`，含 `goal_valid` 与五态 `fold_state`），`config/hardware.yaml` 保持默认 `chassis.protocol: v2` 即可；仅在回退调试历史 15 字节 `0xA4`（`0xA4 | yaw:f32 | x:f32 | y:f32 | crc:u16`）旧固件时才需临时设为 `rmpp_v1`。

- [ ] **`[TODO-MCU-2]` 真车设备固定别名与通信联调**
  - 手动配置 `/etc/udev/rules.d/99-pnav-mcu.rules` 绑定 `/dev/pnav_mcu`（`config/hardware.yaml` 中 `chassis.serial_port` 默认值），防止 USB-CDC 串口号随机变化（`/dev/ttyACM0` vs `/dev/ttyACM1`）；
  - 云台 yaw 编码器零位已在电控端完成校准（上位机无零点偏置配置）；实车核验 `yaw` 逆时针正方向（对应 `config/hardware.yaml` 的 `chassis.encoder_yaw_sign`），并实测 200 Hz 上行 + 50 Hz 下行的丢包率、CRC 错误数与抖动。

- [ ] **`[TODO-MCU-3]` 过洞顺序互锁折叠与小陀螺切换实测标定**
  - 实测下位机顺序互锁折叠（`yaw2` 收纳 → `pitch1` 压低 → 上报 `FOLDED`）与展开耗时，按实车表现微调 `config/navigation.yaml` 中的 `passage.tunnel_duck_margin_m`、`passage.tunnel_fold_gate_margin_m`、`passage.tunnel_exit_hysteresis_m` 与 `controller.max_wr_radps`（默认 `2.8 rad/s`）；
  - 实测小陀螺切换至 `NAV_WR / TUNNEL_DUCK` 停旋对齐的实际减速耗时，以及 `FAULT` 自恢复后自动续行/绕路表现。
