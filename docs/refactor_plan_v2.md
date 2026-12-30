# `yang_nav` 哨兵导航系统重构完整版计划书（执行总纲）

> **文档定位**：本计划书是 `yang_nav` v2（现主分支 `main`，基于 `refactor/sentry-nav-v2` 重构合并）的**架构与实现权威参考文档**（已按当前代码库实际实现同步修订）。后续开发、调试与验收应遵循本文档的架构边界、接口契约与工程红线。  
> **适用赛事**：RoboMaster 3v3 高校联盟赛（RMUL，8m × 12m）与 7v7 超级对抗赛（RMUC，28m × 16m，含斜坡、台阶与 0.80m × 0.25m 矮洞）。

---

# 第一部分：确定的需求、目标与工程约束

> 本部分仅收录最终拍板确认的需求与设计目标，确保执行目标绝对单一清晰。

## 1.1 最高工程宗旨
1. **稳定压倒一切**：真实赛场几乎无容错机会且赛中无法人工救场。宁可牺牲 10% 极限巡航速度，也绝不允许出现进程崩溃、定位 `LOST` 冻死、导航拒航 Abort、洞内卡顶或死锁循环。
2. **极简线性、透明可控**：主数据流严格为单向线性管道（`传感器采集 → ZLIO 与轻量匹配/自动建图 → 2.5D 障碍与扫掠正方形 ESDF → Always-Plan A* + 50Hz Omni-MPPI → 底盘速度输出`），核心调度扁平直白，状态与卡点在 WebUI 一目了然。
3. **无官方场地也能分步验真**：通过真实历史赛场包离线回放（`real_car_bag/202611292305` 与 `202611292306`）、内置快速轻量闭环仿真、Gazebo 物理抽检及校内低成本类比实验，逐级排除赛场风险；每次验收强制产出人类一眼可查的视觉图像报告。
4. **全链路断电安全**：比赛结束整机随时直接拔电池断电，地图、黑匣子日志和已封口录包必须 100% 完整无损，无需人工点击保存。

## 1.2 硬件与平台既定条件
- **底盘几何（URDF 实测）**：`0.594 m × 0.594 m` 正方形，四全向轮分布于 `(±0.208, ±0.208) m`（轮径 `0.130 m`），具有**精确 90° 四向旋转对称性**（前后左右四个方向通行完全等效）。
- **变形与高度**：常规行驶高度约 `400 mm`；过洞时下位机执行机械压低至约 `240 mm`（对应 `250 mm` 洞高，变形动作耗时约 `1.0 s`）；雷达安装在 `yaw_link` 云台上，**变形不改变雷达安装外参**（现有 URDF 即变形后构型）。
- **雷达配置**：比赛主力为**单 Livox MID-360**，同时**必须完整维护 MID-360 + Unitree L2 双雷达融合代码**。
- **底盘运动特性与下位机硬件**：
  - **控制权硬约定**：下行 `(vx, vy)` 为 `gimbal_nav` 云台系平移速度，下行 `wr` **仅控制底盘（`base_link`）旋转角速度**；**导航永远不控制云台旋转**（过洞、上坡均不控云台，云台完全归电控/自瞄）；
  - 正常导航期间，底盘处于约 `120 RPM` 自由小陀螺模式，底盘 yaw 控制权不在导航；
  - 只有在**准备过洞 / 正在过洞（`TUNNEL`）**与**上斜坡（`SLOPE`）**时，导航才通过 `wr` 接管**底盘** yaw 控制权，且四面 90° 完全等效（台阶/飞坡/起伏区不启 yaw 对齐）；
  - 下位机为 **STM32H723（CherryUSB 双路 USB-CDC，一路自瞄 `pvision`、一路导航）**；当前阶段在仿真中完整模拟上下行协议，真车最终字节协议留作 `docs/mcu_protocol_todo.md` 后续与电控对齐。

## 1.3 系统框架与工程形态需求
1. **分支与清理**：基于 `main` 新建 `refactor/sentry-nav-v2`（本地 `real_car_bag/` 不入库）；**彻底移除 Nav2 相关包**（`nav_behaviors`、`nav_safety` 及旧 Nav2 配置/行为树）与**旧本地桌面图形化地形标注脚本**（`surface_studio.py`）。
2. **底座路线**：保留 **ROS 2 Jazzy** 生态（复用 `livox_ros_driver2`、双雷达 `lidar_fusion`、`sentry_description`、`sentry_gazebo` 与原生 MCAP），但强制执行 **3 条底线**：
   - 将 `ZLIO 前端 + 精简匹配/建图后端 + 导航引擎 + 串口通信` 收口至**单进程 ROS 2 零拷贝组件容器**，彻底消除多进程大点云跨进程序列化抖动；
   - 启动脚本统一配置 **`config/fastdds_shm.xml` 纯共享内存 FastDDS 传输（配合 `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`）**，根除赛场双网卡（雷达静态网口 + 调试 Wi-Fi）引起的 DDS 多播断流并兼容 WSL2 mirrored 网络；
   - 保留 Gazebo 用于斜坡/双洞物理抽检，同时在 Web 内置**秒开轻量闭环仿真器**用于日常高频分步验证与快速出图。
3. **单一配置真理源**：统一建立根目录 `config/`，按职责拆分为 4 份入库模板（`hardware.default.yaml`、`navigation.default.yaml`、`sim.default.yaml`、`system.default.yaml`），首次构建/运行自动复制为不入库的本机 `*.yaml`，支持 Web 在线热改保存；启动强校验，禁止代码中散落硬编码隐式默认值。
4. **顶层唯一显式状态机**：仅在最顶层调度循环（`< 200` 行）维护带物理迟滞的扁平显式状态机并在 WebUI 实时可视化；底层定位、规划、控制模块严禁私藏隐形状态机和魔法数字补丁。

## 1.4 统一坐标系、定位与建图需求
1. **全局唯一坐标系（己方视角，按赛场区分原点）**：所有地图、地形标注、目标输入与坐标回传统一使用**己方视角右手场地坐标系（`+Z` 向上）**：
   - **3v3（RMUL，8m × 12m）**：己方视角**左下角**（补给区转角）为 `(0, 0, 0)`，`+X` 沿 8m 短边指向己方右翼，`+Y` 沿 12m 长边指向敌方；
   - **7v7（RMUC，28m × 16m）**：己方视角**右下角**为 `(0, 0, 0)`，`+X` 沿 28m 长边指向敌方，`+Y` 沿 16m 短边指向己方左翼。
   哨兵实际出生位姿为固定偏移 `spawn_pose_self: [x0, y0, yaw0]`（支持 Web 一键重置）；无先验纯建图模式支持全象限自适应滑窗。
2. **无红蓝方依赖**：电控不上报红蓝方。全系统无红蓝切换开关，依靠场内低空几何的严格 180° 中心对称性，实现红方建图/训练图在蓝方零修改直接匹配。
3. **LIO 与匹配点云严格分离（硬要求）**：
   - **ZLIO 前端绝不过滤点云**：输入 100% 完整原始全高点云（保留体育馆天花板与高墙大平面，保障低空被多车围堵时里程计极稳不漂移）；
   - **匹配与 `auto_map` 严格低空带通**：统一截取场内对称低空高度 `z ∈ [match_z_min_m, match_z_max_m]`（模板默认 `0.08 ~ 0.50 m`，适配 RMUL 0.42m 矮墙；RMUC 可按需放宽至 `1.00 m`）及场地水平包络（放弃高空天花板增广，避免非对称体育馆天花板导致红蓝换边匹配失败）。
4. **多模式正交组合**：通过 3 个正交布尔开关自由组合运行形态——`use_prior_terrain_map`（是否加载先验地形图）、`match_on_startup`（是否开局匹配）、`continuous_match_correction`（是否局中后台温和软拉回）；同时支持无先验纯建图模式下在 WebUI 点击设定参考起点 Offset 后直接复用标注地形导航。
5. **先验点云来源**：采用官方 `.step / .stl` 直接按统一坐标系表面采样生成低空先验点云包（零几何漂移、秒级生成，优于 Gazebo 仿真建图）；同时支持运行中后台静默自动收集经射线清理的实测场内低空图（消除施工装配误差）及**一键「半场图 180° 对称拼全场」**。
6. **永不冻死定位与无失败匹配**：彻底取消 `SUSPECT -> LOST` 冻结 TF 与掐断速度机制；开局/手动匹配永远返回最优候选位姿、内点率、RMSE、红黄绿置信度灯与 **2D 三色点云叠图（灰先验 + 绿内点 + 红离群点）**，由人眼拍板「采用 / 拖曳微调 / 放弃切纯 LIO」。

## 1.5 导航、避障与特殊地形需求
1. **输入目标 → 持续状态流伺服输出速度**：导航不包含战术决策；50Hz 主循环永远对下位机发来的最新 `(goal_x, goal_y)`（包括 `(0, 0)` 无任何特殊值特判）持续伺服：
   - 到达容差内输出零平移速度（允许原地小陀螺）；
   - **到达后被外力/敌车撞离超过阈值，立即自动重新规划拉回目标点**；
   - **目标点被敌车占据或落入障碍内，绝不向外投影偏移**，直接向原始 `(goal_x, goal_y)` 规划并在近距离允许贴近压迫（标记 `GOAL_IN_OBSTACLE_RAM`），一旦空出自动占点。
2. **绝对永不拒航**：
   - 未知区域或地图外区域乐观通行，绝不拒航；
   - **起点被误判在障碍物内部时绝不拒航**：优先沿 ESDF 梯度脱离，若深陷障碍无梯度则直接低速直线冲出障碍区；
   - **敌方故意堵路时自动重规划换路**（绕走替代通道/隧道）；全图通路均被堵死时退化为忽略动态障碍规划，靠近伺机绕行，绝不 Abort。
3. **丝滑不停留过 250mm 矮洞与上斜坡**：
   - **绝不控制云台**：全程仅下发云台系 `(vx, vy)` 与**底盘旋转角速度 `wr`**，四面 90° 完全对称；
   - 正常地形（`FREE_CRUISE`）：底盘 yaw 权归下位机，自由小陀螺，`wr = 0, yaw_mode = 0`；
   - 过洞（`TUNNEL_DUCK`）：独立缩头触发框 `tunnel_duck_margin_m = 0.45 m`（配合路径前瞻 `≥ 0.75 m`）触发压低变形（`yaw_mode = 2`）与停小陀螺，同时通过 `WAITING_FOLD` 进洞门控确认收到下位机新鲜 `fold_state == 2 (FOLDED)` 后再放行进洞（`tunnel_trigger_margin_m = 1.0 m` 独立用于走廊局部漂移擦除框），利用正方形底盘 90° 四向对称（最大转角 `≤ 45°`）通过 `wr` 提前边走边转对齐并穿过；
   - 上斜坡（`SLOPE_ALIGN`，仅限 `SLOPE`，台阶/飞坡/起伏区不启用）：不缩头（`yaw_mode = 1`），沿路径提前 `≥ 0.85 m` 前瞻接管底盘 `wr`，按 90° 四向对称边走边对齐坡向稳健爬坡；
   - 具备**强抗漂移与抗施工误差能力**（允许 30~60cm 定位漂移或洞口微偏仍安全居中通过，且物理上绝不在洞内提前抬头卡顶）。

## 1.6 上下位机通信契约需求
- **下行（上位机 → 下位机，50Hz 随 `/cmd_vel` 透传，帧头 `0xA3`，24 字节）**：显式旋转/变形模式 `yaw_mode`（`0=FREE_SPIN`、`1=NAV_WR`、`2=TUNNEL_DUCK`）、`gimbal_nav` 云台水平正前系期望平移速度 `(vx, vy)`、**底盘（`base_link`）旋转角速度 `wr`**（rad/s，**仅控底盘、不控云台**）、当前己方视角自身坐标 `(self_x, self_y)`；由 STM32 在本地 1kHz 中断内结合编码器零延迟投影至四轮。
  - `yaw_mode == 0 (WIRE_FREE_SPIN)`：常规高度，下位机自行自由小陀螺；
  - `yaw_mode == 1 (WIRE_NAV_WR)`：常规高度，下位机停自由小陀螺，底盘严格按 `wr` 旋转（即使 `wr == 0`，用于 `SLOPE` 上坡 90° 对齐）；
  - `yaw_mode == 2 (WIRE_TUNNEL_DUCK)`：下位机同时执行停小陀螺 + 机械压低至 240mm，底盘旋转听从 `wr`（不控制云台）。
- **上行（下位机 → 上位机，200Hz，帧头 `0xA4`，17 字节）**：目标有效标志 `goal_valid`（u8）+ 车体折叠五态 `fold_state`（u8：`0=UNFOLDED, 1=FOLDING, 2=FOLDED, 3=UNFOLDING, 4=FAULT`）+ 实测底盘 `+X` 到云台 `+X` 编码器夹角 `yaw_enc`（rad，CCW 为正）+ 己方视角目标点 `(goal_x, goal_y)`。
- **唯一停发条件**：仅当 Web 开启急停操控锁（`/chassis/pause_tx == true`）或进程退出时，上位机停发下行帧触发下位机 500 ms 离线看门狗保护；定位/雷达超时或 `fold_state == FAULT` 时持续下发显式零速 `(0, 0, 0)` 保持心跳在线。

## 1.7 WebUI 与可观测性需求
1. 放弃旧零散运行界面，重构为**单端口响应式 5 页调试台（兼容 PC 与手机端）**，顶部提供「操控锁」、自动录包开关、RMUL/RMUC 仿真场地选择与 Gazebo/真车启停控制。
2. **显式绘制实时程序状态机**：直观展示系统运行处于哪个状态、若未动或降级具体被什么指标卡住（传感器、匹配进度/内点率、路径规划、地形锁存等）。
3. **完整保留并升级 WebUI 地形标注页**：支持导入官方 `.step / .stl` 或建图点云，修复 `250mm` 洞口导出净空 Bug，导出统一 2.5D 高程/净空/语义地形包（含车端零依赖 `terrain.bin` 及 `terrain.msgpack`）。

## 1.8 执行 AI 防跑偏红线清单（Anti-Drift Guardrails）
- **严禁** 重新引入任何 Nav2 包（`nav2_*`、`bt_navigator`、`costmap_2d`、`collision_monitor`）或旧桌面 GUI `surface_studio.py`。
- **严禁** 对 ZLIO 前端输入点云做高度截断或 ROI 裁剪（点云高度过滤仅允许发生在匹配与 `auto_map` 阶段）。
- **严禁** 将下行平移速度改为上位机解算的 `base_link` 系，或重新引入红蓝方切换开关 / 高空天花板增广图。
- **严禁** 在定位模块引入 `LOST` 冻结 TF 逻辑，或在导航模块引入“起点占障/终点占障/未知区拒绝规划”与 Abort 退出逻辑。
- **严禁** 编写依赖官方洞口尺寸硬阈值的专用 RANSAC 门楣拟合器替代四步纯物理过洞机制。
- **严禁** 在底层定位/规划/控制算子内私藏隐形状态机或硬编码参数默认值；所有显式状态仅在顶层 `<200` 行主循环维护，所有参数归口 `config/`。

---

# 第二部分：详细实施方案

> 本部分按模块拆解，每一节均明确写出**模块目的、解决什么历史问题、详细技术实施方案、关键参数与验收方法**，确保开发落地不走样。

---

## 2.1 工程骨架、单进程 ROS 2 容器、配置体系与断电安全存储

### 目的与解决的问题
- **解决什么问题**：旧系统拆成十几个独立 ROS 进程跨进程序列化大点云，赛场日志爆出 **`14,456×` `collision_monitor` 时间戳差 ~2s** 与双网卡 DDS 断流；配置散落在多个 launch/yaml 难维护；赛后直接拔电池极易损坏未封口的 MCAP 和正在写入的地图文件。
- **核心目的**：在保留 ROS 2 驱动与生态的前提下，获得单进程 C++ 级别的低延迟确定性、极简配置管理与拔电零损坏能力。

### 实施方案
1. **目录与包重构**（新分支 `refactor/sentry-nav-v2`）：
   - **移除**：`src/navigation/nav_behaviors`、`src/navigation/nav_safety`、`src/navigation/nav_terrain/scripts/surface_studio.py`、旧 Nav2 参数与行为树文件。
   - **保留并升级**：`sentry_description`、`sentry_gazebo`、`livox_ros_driver2`、`lidar_fusion`、`lidar_calibration`、`frontend (ZLIO)`、`offline_mapping_optimizer`（归为离线工具）、`nav_terrain`、`nav_bringup`、`bringup`、`localization_interfaces`（原 `src/localization/backend` 目录目前仅作为历史遗留保留，不再被主运行栈加载）。
   - **重写 / 新建**：
     - `src/platform/chassis_comm`（C++20 组件）；
     - `src/localization/pnav_localization`（新建轻量透明 C++20 定位匹配与自动建图组件）；
     - `src/navigation/sentry_nav_core`（全新 C++20 导航引擎组件）；
     - `config/`（4 份 `*.default.yaml` 模板 + 自动复制到本机 `*.yaml`）；
     - `tools/web_ui/`（5 页响应式工作台）；
     - `tests/`（固化回归套件 + `sentry_sim_runner` 轻量快速仿真 + 四件套视觉报告生成器）；
     - `docs/mcu_protocol_todo.md`（记录 STM32H723 USB-CDC 真车协议对齐清单）。
2. **单进程零拷贝容器与三态启动**：
   - 将 `zlio::ros::OdometryNode`、`pnav_localization::LocalizerNode`、`sentry_nav_core::NavNode`（以及真车模式下的 `chassis_comm::ChassisCommNode`）编译为 `rclcpp_components` 共享库，在 `nav_bringup/launch/navigation.launch.py` 中拉入同一个 `pnav_container`（`component_container_mt`）并启用 `use_intra_process_comms:=true`；
   - `mode:=real` 默认自动拉起 `livox_ros_driver2_node`（参数来自 `bringup/config/real/livox_driver.yaml`，并从 `config/hardware.yaml` 同步 `host_ip / lidar_ip` 生成临时 `MID360_config.json`，实现单一配置真源）；`mode:=replay` 专用于 MCAP 离线回放，按 `metadata.yaml` 自动识别真车/仿真 IMU 标度与点云话题并严格过滤旧 `/tf`、`/localization/*`、`/nav/*`、`/cmd_vel`；
   - 全栈统一采用 `config/fastdds_shm.xml` 纯共享内存 FastDDS 配置，消除双网卡断联并兼容 WSL2 mirrored 网络。
3. **单一 `config/` 四档配置真理源**：
   - `config/hardware.default.yaml`：雷达配置、串口路径/波特率/udev 别名、`sensor_timeout_s`；
   - `config/navigation.default.yaml`：3 个正交布尔开关、场地尺寸、出生偏移 `spawn_pose_self[3]`、先验图/地形路径（`terrain.bin`）、ZLIO 熔断与匹配带通参数、正方形尺寸 `0.594`、ESDF/老化/统一 21cm 障碍高度/MPPI 全部参数；
   - `config/sim.default.yaml`：仿真场地（`rmul / rmuc`）、8m 体育馆顶开关、传感器噪声、120 RPM 小陀螺、敌车干扰剧本；
   - `config/system.default.yaml`：Web 端口（8080）、推流帧率、日志级别、`logs/` 总容量配额（默认 10 GB）与保留会话数（30）。
   - 启动加载器做全量键名与取值范围强校验，缺键或越界直接打印精确报错；Web 修改参数支持“热应用到内存”与“保注释写回本机 `*.yaml`”。
4. **全链路断电安全归档（`logs/<YYYYMMDD_HHMMSS>/`）**：
   - **后台同步建图**：每 `10 s` 写入 `auto_map/prior_low.pcd.tmp` → `fsync(fd)` → 原子 `rename()` 覆盖正式文件 → `fsync(dir_fd)`；
   - **运行日志与 20Hz 飞行黑匣子 (`flight.jsonl`)**：每行独立完整 JSON，每 `1 s` 执行 `fdatasync()`；
   - **分片封口 MCAP (`bag/bag_0.mcap, bag_1.mcap, ...`)**：由 `ros2 bag record -s mcap --storage-preset-profile zstd_fast -d 10` 每 `10 s` 正常关闭当前分片写入完整 Footer/Index，再开下一分片；
   - **总容量滚动淘汰**：检查 `logs/` 总大小与会话数，超限时按时间删除最旧会话目录，绝不因磁盘满停录或影响导航。

---

## 2.2 硬件抽象、100~200Hz 通信层与仿真适配 (`chassis_comm` v2 & `sentry_gazebo`)

### 目的与解决的问题
- **解决什么问题**：
  1. 在 120 RPM（`0.72°/ms`）小陀螺下，若由上位机计算 `base_link` 速度经双路 CherryUSB CDC 往返会有 20~30ms 滞后，导致 **`14.4°~21.6°` 平移偏转（走螺旋）** 并抢占自瞄 `pvision` 带宽；
  2. 旧串口节点缺少 USB 固定别名容易与 `pvision` 串号，且旧 Python 节点受 GIL 限制稳定性弱。
- **核心目的**：以 C++20 实现低抖动、自动重连、仿真/实车同构的底盘接口，将小陀螺坐标旋转留给 STM32 本地 1kHz 硬件中断（误差仅 `0.07°`），同时为真车协议留出极简替换边界。

### 实施方案
1. **协议与抽象层分离（`chassis_comm` v2）**：
   - `protocol_v2.hpp/cpp`：小端二进制帧 + `CRC16/MODBUS` + 逐字节滑动同步 + 拒收 `NaN/Inf`；
     - **上行帧 `A4`（200Hz，17 字节）**：`SOF(0xA4)` + `goal_valid: u8` + `fold_state: u8 (0..4)` + `yaw_enc: f32`（底盘 `+X` 到 `gimbal_nav +X`，CCW 为正）+ `goal_x: f32` + `goal_y: f32` + `CRC16`；
     - **下行帧 `A3`（50Hz 事件驱动随 `/cmd_vel` 透传，24 字节）**：`SOF(0xA3)` + `yaw_mode: u8 (0=FREE_SPIN / 1=NAV_WR / 2=TUNNEL_DUCK)` + `vx: f32`、`vy: f32`（`gimbal_nav` 系）+ `wr: f32`（rad/s）+ `self_x: f32`、`self_y: f32` + `CRC16`；
   - `transport` 层：支持 `SimTransport`（直连仿真）、`PtyTransport`（自动化测试）与 `SerialCdcTransport`（真车 STM32H723 USB-CDC，断线按 `reconnect_interval_s` 自动重连）；
   - **看门狗停转机制**：收到急停操控锁（`/chassis/pause_tx == true`）时立即暂停写入下行帧，触发 STM32 500 ms 离线保护；定位/雷达超时或 `fold_state == FAULT` 时持续发显式零速保持心跳在线。
2. **`sentry_gazebo` 适配**：
   - 物理插件改为接收 `gimbal_nav (vx, vy) + wr + yaw_mode`：当 `yaw_mode == 0` 时模拟 120 RPM 自由小陀螺并在插件内部高频投影四轮；当 `yaw_mode == 1` 或 `2` 时切换底盘按 `wr` 闭环旋转（`yaw_mode == 2` 时同步模拟压低高度变化）；持续 200Hz 回传真实 `yaw_enc`（`/chassis/big_yaw`）。
3. **真车协议对接 TODO（写入 `docs/mcu_protocol_todo.md`）**：
   - `[TODO-MCU-1]` 与电控最终敲定 STM32H723 USB-CDC 帧头、字段字节序与 CRC 细节（仅需修改 `protocol_v2.cpp` 一处）；
   - `[TODO-MCU-2]` 云台 yaw 编码器零位已在电控端校准（上位机无零点偏置配置）；实车核对 `yaw_enc` 正方向（CCW），并配置 `/etc/udev/rules.d/99-pnav-mcu.rules` 固定别名 `/dev/pnav_mcu` 防止与 `pvision` 串号；
   - `[TODO-MCU-3]` 实测压低变形真实耗时与下位机小陀螺切换响应，微调提前触发裕量。

---

## 2.3 定位前端加固（ZLIO 全高输入与抗干扰保护）

### 目的与解决的问题
- **解决什么问题**：
  1. 真实赛场日志中出现 `148×` `zlio: insufficient valid cross-frame planes` 与 `7×` `IMU sampling gap exceeds maximum interval`；
  2. 场地低空仅占 4~6% 点云，一旦被敌车围堵极易失配，必须靠体育馆高空大平面撑住短时里程计；
  3. 赛前人员在车旁站立会被永久焊进前端体素平面图。
- **核心目的**：确保 ZLIO 成为永远平滑、绝不崩溃、绝不归零的高频里程计基石。

### 实施方案
1. **输入严禁过滤**：`lidar_fusion`（单 MID-360 或 MID-360 + L2）合并后的 **100% 原始全高点云** 直接喂入 ZLIO，充分利用体育馆 85% 天花板桁架与墙面提供刚性 6-DOF 约束。
2. **初始化放宽与 `InputDiscontinuity` 软衔接**：
   - 适当放宽初始化最小平面数与最弱方向特征支撑门槛，避免空旷区反复初始化；
   - 外层包裹异常/断流捕获：当出现偶发 `>100ms` 丢包、时间戳毛刺或数值异常时，**锁定异常前一帧的最后有效全局位姿作为新锚点**，原地自动执行 `resetWarm()` 软重置衔接，绝不退出进程或将坐标清零。
3. **物理速度熔断**：若单帧估计线速度 `> 5.0 m/s` 或单步位移跳变 `> 0.4 m`（如剧烈撞击致 IMU 瞬时饱和），丢弃该次观测更新并执行速度阻尼暖重置，杜绝位姿飞车。
4. **仅按射线穿透清理动态体素**：绝不按时间盲删老静态墙（避免跨半场返回后漂移）；仅当实时激光射线**明确穿过某体素并击中其后方更远表面**时，削弱并清理被穿透体素（人或敌车走开秒消），辅以高水位总容量 LRU 保护。

---

## 2.4 轻量透明匹配器与运行同步自动建图后端 (`src/localization/pnav_localization`)

### 目的与解决的问题
- **解决什么问题**：
  1. 旧 `backend` 有 44 个文件并重度绑定 `GTSAM 4.2 + PCL + VTK + MPI`，实测日志触发 `1,100+×` `recovery source accumulation limits rejected`、`350+×` `odometry prior recovery failed`、`340+×` `global/ambiguous recovery failed`，进入 `LOST` 直接冻结 TF 导致整局趴窝；
  2. 旧匹配器未对输入点云做高度带通，把 85% 天花板算进内点率分母导致 CAD 匹配必败；
  3. 赛场打完比赛来不及点保存地图。
- **核心目的**：用 **~800~1200 行透明纯 C++（`Eigen3 + nanoflann + OpenMP`）** 重写永不冻死定位后端，实现“低空对称带通匹配 + Partial-Rank 防退化软拉回 + 运行即建图断电安全落盘”。

### 实施方案
1. **三个正交布尔开关**（取代僵硬模式分支）：
   - `use_prior_terrain_map` / `match_on_startup` / `continuous_match_correction`，完整覆盖纯 LIO 兜底、纯 LIO + 先验地形、仅开局匹配、全时软拉回 4 种组合。
2. **CAD 先验点云包生成器（`tools/cad_map/cad_map_builder.py`）**：
   - 直接读取官方 `.step / .stl` 按己方视角场地坐标表面均匀采样（体素 `0.05 m`），截取场内静态几何 `z ∈ [0.05, 1.20] m`，直接输出标准先验点云与 kd-tree 索引（秒级生成、零 SLAM 漂移）。
3. **仅在匹配阶段执行的因果拼帧 + 高度带通裁剪 + 单调发布时序**：
   - 用 ZLIO 短时高精度相对里程计拼接最近 `0.3 ~ 0.4 s`（3~4 帧）去畸变点云解决 MID-360 单帧花瓣稀疏问题（超窗自动截断最新子集，彻底消灭旧累积限制拒收 Bug）；
   - `LocalizerNode` 启动时读取 `arena.terrain_file`（`PNAVTRN2`）获取各处 `z_ground(x, y)`，以 `z_ground + gimbal_height_m` 初始化/锚定 `map_z`（修复 RMUC 出生点地面 `0.30 m` 误锚至 `0.05 m` 导致 `-0.30 m` 高度偏移的问题）；先验点云与实时匹配同时采用**按当地地形高程动态缩放的上下带通 `[z_ground + match_z_min_m, z_ground + match_z_max_m]`** 并在多高程平台表面按邻域一致性剔除已知地面点（彻底避免 `0.30 m` / `0.75 m` / `> 1.25 m` 等平台地面混入低空 ICP，且不再设置硬编码 `1.25 m` 上限）；`auto_map` 独立按真实最高/最低可通行地形包络配置并在入体素前单独剔除已确认平台地面，防止高台地板污染保存的墙体地图；
   - **严格单调时间戳发布、代次保护与时钟重置恢复**：`LocalizerNode::publishPoseAndTf` 先校验 `instance_id`、`epoch` 与时间戳，**在消费 `pending_epoch_reanchor_` 或更新 `T_map_odom_` / 缓存位姿前**拒绝旧代次与同代次乱序旧帧（保证同代次 `FrontendFrame` 不回写 200Hz TF/odom），同时在检测到新前端实例（`instance_id` 变化）或仿真/录包回放时钟大幅倒退（`> 0.5 s`）时显式重置时间戳水位与累积窗口以防发布卡死，并在 `applyMapBodyPose` 中以匹配帧对应 `T_odom_body` 为参考锚定 `T_map_odom_`；
   - 经 IMU 重力整平后，**仅保留 `z_field ∈ [match_z_min_m, match_z_max_m]`（模板默认 `0.08 ~ 0.50 m`，RMUC 可按需放宽至 `1.00 m`）且在场地水平包络内的点**参与匹配，高空天花板绝不计入内点分母。
4. **无“失败锁死”的开局/手动匹配**：
   - 以 `spawn_pose_self`（或 Web 鼠标点击粗位置）为中心、半径 `match_search_radius_m`（默认 `2.5 m`，物理排除对面 180° 对称半场）做多航向粗搜索 + 双分辨率 Huber 点到面 ICP；
   - **永不报错锁死**：总是返回最优位姿、内点率、RMSE、与初值偏差、**绿/黄/红置信度警示灯**及**三色 2D 叠图数据（灰先验点 + 绿内点 + 红离群点）**，供操作手在 Web 拍板「采用 / 拖曳微调 / 放弃切纯 LIO」。
5. **Partial-Rank 退化方向截断的后台软拉回**：
   - 开启 `continuous_match_correction` 时，后台 1~2Hz 执行局部双分辨率点到面 ICP；
   - 对 6×6 信息矩阵（Hessian）做特征值分解，将低于阈值的退化方向修正量置零（防止沿长直围挡行驶时顺墙瞎滑）；
   - 单步修正限幅（平移 `≤ 0.03 m`、旋转 `≤ 1.5°`）平滑注入 `T_map_odom`；**遮挡或失配时直接静默跳过，绝不冻结位姿、绝不进入 `LOST`！** 过洞期间（`pause_match_update == true`）主动暂停写入修正防微跳。
6. **运行即建图（双路低空 + 全 3D 含地面）+ 非官方自定义场地闭环 + 半场 180° 拼全场**：
   - 后台同时以 10 s 原子落盘 `logs/<时间戳>/auto_map/prior_low.pcd`（低空墙体，专供 ICP 匹配）与 `map_full.pcd`（`z ∈ [-0.30, 1.80] m` 含地面、墙体与 250mm 模拟洞顶，供非官方自定义场地地形标注与一键平地地形生成）；
   - 关闭 `use_prior_terrain_map`（纯建图/无先验直跑）时，自动解除官方先验 ROI 裁剪与官方地形高程 Z 锚定，支持全象限自由扫图与热切换；无先验直跑时 `LocalCostmap` 自动将墙体记忆由 `0.8 s` 延长至 `no_prior_obstacle_ttl_s = 6.0 s`（动态障碍仍由 3D 射线穿透秒消）；
   - 提供 Web 一键「自动生成平地地形（同时生成可二次编辑的 `auto_terrain.surf.npz` 与 `terrain.bin`）」以及一键「半场 180° 拼全场」。

---

## 2.5 2.5D 地形标注与导出升级 (`src/navigation/nav_terrain`)

### 目的与解决的问题
- **解决什么问题**：
  1. 7v7 存在斜坡，纯 2D 固定高度切片会把上坡路面误判成墙，也无法区分 250mm 洞底与洞顶；
  2. 现有 `maps/field_models/RMUL2027_3V3_V1.0.0.surf.npz` 早期因默认 `min_clear=0.25m` 恰好等于 250mm 洞高，导致两处隧道地面高程误取到洞顶；
  3. 旧本地桌面标注 GUI 冗余且与 WebUI 割裂。
- **核心目的**：移除本地桌面 GUI，保留并修复成熟的 WebUI 地形标注管线，离线导出供车端 C++ 零开销查表的统一 2.5D 地形网格。

### 实施方案
1. **删除冗余与兼容保留**：移除旧桌面 GUI `scripts/surface_studio.py`；导出包以 `terrain.bin`（车端 C++ 零依赖主文件）与 `terrain.msgpack` 为核心，同时保留导出 `terrain.json`、`nav_map.yaml/pgm`、`speed_mask.yaml/pgm`、`zones.yaml`、`prior_low.pcd` 供 WebUI、分析脚本与兼容工具使用。
2. **修复 250mm 矮洞分割**：将默认 `min_clear` 下调至 `0.20 m`（低于 250mm 净高），确保竖直射线准确命中隧道地板，并正确记录 `clearance ≈ 0.25 m`。
3. **统一导出格式 (`terrain.bin` / `PNAVTRN2` + `terrain.msgpack`)**：
   - 当前默认导出分辨率 `0.025 m`（车端 `TerrainGrid` 按文件头自适应分辨率与原点，对齐对应赛场的己方视角坐标系），包含 5 张等尺寸二维栅格：
     - `label (uint8)`：`flat(0) / obstacle(1) / slope(2) / step_l1(3) / step_l2(4) / fly_slope(5) / step_high(6) / tunnel(7) / undulation(8) / unknown(255)`；
     - `tunnel_trigger (uint8)`：根据 `tunnel` 标签自动外扩 `±1.0 m` 生成的低净空预触发掩码；
     - `z_ground (float32)`：逐格地面高程（用于车端查表去地面与斜坡）；
     - `clearance (float32)`：头顶净空高度（`inf` 表示露天，`~0.25m` 表示矮洞）；
     - `dir_rad (float32)`：坡道上坡方向角或隧道轴向角。

---

## 2.6 永不拒航导航引擎 (`src/navigation/sentry_nav_core`，C++20)

本包是本次重构的核心，彻底替代 Nav2，单进程 50Hz 确定性运行。

### 2.6.1 顶层唯一显式迟滞状态机（`< 200` 行主循环）
- **解决什么问题**：杜绝旧系统行为树与底层插件互相套娃造成的暗箱死锁；同时满足过洞升降、上坡对齐必须具备物理迟滞锁存并在 Web 实时可视化的要求。
- **状态定义**：顶层仅维护 3 个显式通行态：
  - `FREE_CRUISE`：正常地形，底盘 yaw 权归下位机（`wr=0, yaw_mode=0`，2-DOF 平移 MPPI）；
  - `TUNNEL_DUCK`：进入独立缩头触发框（`tunnel_duck_margin_m = 0.45 m`）或路径前瞻 `≥ 0.75 m` 命中（`yaw_mode=2`，3-DOF MPPI 仅以 `wr` 控制底盘 90° 对齐，不控云台，穿洞暂停后台匹配微跳，避免路过隧道旁误缩头）；
  - `SLOPE_ALIGN`：沿路径前瞻 `≥ 0.85 m` 命中或进入 `SLOPE` 区域，或命中**双侧受限窄廊道**（对向实墙净宽 `< 2 × (R_circ + 0.04 m)`，排除单侧墙与外凸拐角，按廊道内直线段实时刷新轴向角）（`yaw_mode=1`，3-DOF MPPI 仅以 `wr` 控制底盘 90° 对称边走边对齐，不缩头、不控云台；平地台阶/飞坡/起伏区本身不启此状态）。
- **状态转换与滞回**：
  - `FREE_CRUISE → TUNNEL_DUCK`：机器人进入 `tunnel_duck_margin_m`（默认 `0.45 m`）缩头框或路径前瞻 `≥ 0.75 m` 进入缩头框即刻置位，全程不停顿；
  - `TUNNEL_DUCK → FREE_CRUISE / SLOPE_ALIGN`：采用**乐观退出策略**（规避实车底盘自遮挡导致头顶检测误锁）——不再准备进洞且整车轮廓离开隧道缩头框 + `tunnel_exit_hysteresis_m`（默认 `0.25 m`）空间迟滞持续确认时间（`≤ 0.25 s`）即抬头；雷达头顶回波计数（`overhead_hits`）保留为诊断遥测；
  - **过洞超时回退与换路保护（`TUNNEL_RETREAT`）**：在正常导航（非锁控、非里程计超时、非到点保持）下累计单次连续 `TUNNEL_DUCK` 耗时；若超过 `passage.tunnel_timeout_s`（默认 `15.0 s`）仍未通过，判定本次过洞失败——若车身仍在洞内/缩头区内，进入 `TUNNEL_RETREAT` 并**保持压低与 3-DOF 对齐**倒退至进洞前安全洞外点（若原入口亦被堵死超过 `tunnel_retreat_timeout_s = 8.0 s` 则 BFS 切换其他连通洞外安全出口）；一旦整车完全离开隧道缩头框 + 退出迟滞（或超时时本身即在洞外前瞻区），通过 `TerrainGrid` 连通分量提取**仅对当前失败隧道**写入 `TacticalBitMask` 临时软代价层（`tunnel_ban_duration_s = 30.0 s`、`tunnel_ban_cost = 60.0`，绝不误伤场内其他隧道且远低于静态实墙 `5000.0`），重置重规划防抖冷却并立即由 Always-Plan A* 规划另一条替代路线，随后立刻安全抬头恢复 `FREE_CRUISE / SLOPE_ALIGN`；
  - `FREE_CRUISE ↔ SLOPE_ALIGN`：沿路径前瞻 `≥ 0.85 m` 命中 `SLOPE` 或双侧窄廊道提前进入边走边对齐；退出带 `slope_exit_hysteresis_m`（`0.30 m`）空间与前瞻滞回（窄廊道宽度退出滞回至 `R_circ + 0.08 m`），离开后清除旧锚点，防止跨区域残留轴向角与边界抖动。
- **状态遥测**：每帧发布结构化 `/nav/status_json`（当前通行态、定位态、规划/导航状态 `IDLE/NAVIGATING/HOLDING_GOAL/TUNNEL_RETREAT/ESCAPE_STUCK/EMERGENCY_LOCKED` 及 `tunnel_duck_elapsed_s/tunnel_retreating/tunnel_timeout_count`、未动/降级精确原因与数值）供 WebUI 10Hz 绘制实时状态机图。

### 2.6.2 2.5D 地形查表、动态障碍层与先验融合
- **解决什么问题**：解决旧系统“雷达偏心把自家车角当敌车”、“斜坡被当成障碍墙”、“人走后鬼影不消”、“30cm 定位漂移造成先验墙与真实墙重影夹死通道”。
- **实施方案**：
  1. **车身矩形自遮挡剔除**：按当前底盘真实朝向 $\psi_{\text{base}} = \psi_{\text{gimbal}} - \theta_{\text{enc}}$，剔除落在车身外扩矩形框（如 `0.66m × 0.66m`）内的自遮挡点（避免偏心安装的 MID-360 将 `0.48m` 处的自家后车角当贴身敌车）。
  2. **2.5D 漂移免疫相对地面高度滤除**：以实时传感器底平面 `local_floor_z = sensor_map.z() - gimbal_height_m` 为基准，对已知可通行地形叠加先验相对高差 `z_cad_pt - z_cad_robot` 计算 $z_{\text{rel}} = z_{\text{map}} - z_g$（自动抵消 ZLIO 垂直方向漂移；注意 7v7 场地中 `STEP_L1` 等台阶地形需纳入高度补偿以避免被误判为动态障碍）。
  3. **统一低空障碍高度上限（四步过洞核心之一）**：
     - 常态与缩头默认统一为 `z_rel ∈ [0.06, 0.21] m`（`normal_obs_z_max_m = duck_obs_z_max_m = 0.21 m`，支持 WebUI 实时调节）：**250mm 洞顶自动透明，6~21cm 真实左右洞壁与敌车底盘完整保留**。
  4. **odom 系连续动态缓存 + 真实雷达光心 2.5D 坡度补偿 3D 射线清理**：在 `odom` 系维护 `64m × 64m`（`0.05m` 格）连续动态障碍缓存，每格带时间戳老化 `obstacle_ttl_s = 0.8 s` 并经过 2-hit / 8-邻域 / 时序飞点滤波；`NavNode` 透传雷达光心在 `gimbal_nav` 下的精确偏移 `sensor_origin_in_gimbal`，每帧以真实雷达光心为起点沿 3D 激光射线（`0.65 × res` 步进；动态占据清理至 `dist - 1.5 × res`，先验假墙穿透标记至 `dist - 0.75 × res` 以覆盖 8~12cm 微漂移）按先验 2.5D 地形高程补偿计算相对地面高度，仅当射线穿过障碍带时才清理中途占据格（消除光心偏移误差，下坡/上坡不漏清、高射线不误删低矮障碍），再投影融合到 `map` 系代价图。
  5. **近场局部窄廊道漂移覆盖与全局静态先验严格解耦 + 软禁行 + 乐观未知**：
     - **全局/局部职责严格解耦与分级实体先验穿透覆盖**：`LocalCostmap` 维护不可变的先验静态障碍层 `static_base_occ_`、静态 ESDF `static_signed_esdf_` 与硬安全层 `hard_safety_occ_ / hard_safety_esdf_`；官方竞赛模式（`perception.allow_free_prior_ray_clear: false`）下，`AlwaysPlanAStar` 始终强制遵守 `static_base_occ_`，绝不因单帧近场射线擦除而穿过禁行区、墙体或高台悬崖；自建场地实测（`custom_map_test` 或 WebUI 开启 `allow_free_prior_ray_clear: true`）时，仅对**非外边界、非裸悬崖、且高程明显高出周边平地（`≥ +0.08 m`，从而严格保护平地手画虚拟禁区）的实体先验障碍**，在近场 `3.0 m` 内被障碍带 3D 射线连续 `≥ 3` 帧且 `≥ 0.40 s` 穿透确认后，临时为局部 MPPI 与全局 A\* 释放通行（保持 `4.0 s`，一旦重新扫到障碍回波 1 帧内立即恢复）；隧道触发区内 2.5cm→5cm 降采样要求至少 2/4 子格为墙体，防止斜墙边角将 0.80m 洞口人为挤窄 5~10cm；
     - **局部 MPPI 近场漂移抗夹死**：在 3-DOF 窄通道/过洞模式（`TUNNEL_DUCK` 与 `SLOPE_ALIGN`）下车周 `3.0 m` 内，对隧道触发区内构成 `0.50~1.25 m` 隧道/斜坡/引道（含 `STEP_L1` 引道）窄廊道的实体加高侧壁、窄廊道入口 `0.50~0.95 m` 实体侧壁表层、距洞体 `0.35 m` 内的实体加高洞口门柱（严格排除无高出上层地面的裸高差悬崖与非廊道高台边沿）或无地势悬崖的平地洞口墙体（`0.55 m` 内），当 3D 穿透射线确认无实墙时擦除局部 `static_occ_` / `signed_esdf_` 偏移重影，仅供 `OmniMPPI` 扫掠正方形防双墙夹死与峡谷自居中；动态移动障碍物聚类在启用先验图时自动过滤质心距不可变静态墙 `< 0.22 m` 的贴墙漂移伪影（根除漂移墙边被误判为高速迎面敌车）；
     - `3.0 m` 外保留先验静态拓扑防止钻 U 型死胡同；
     - `NO_GO` 高台赋予高软代价（平时绕行，被撞上去绝不报错并自动滑回平地）；
     - **场内内部未知与场地外边界/裸落差硬安全解耦**：启用先验地形图时，`LocalCostmap` 从场外填充区与网格外沿对连通 `TERRAIN_UNKNOWN` 洪泛识别为**场外边界**，连同外沿 `0.80 m` 围挡与 `TERRAIN_FLAT` 间 `≥ 0.16 m` 无人为过渡的垂直落差/裸悬崖一起构建独立不可擦除的 `hard_safety_esdf_`（明确排除可攀爬的 `STEP_L1/STEP_L2`、`SLOPE/FLY_SLOPE` 与软禁行的 `STEP_HIGH`）；`sampleEsdf` 将场内采样值与精确场地矩形有符号距离取 `min`，确保跨边沿与四角全程连续且保守单调递减；场内孤立未知岛与无先验模式仍保持乐观可通行代价，绝不拒航。

### 2.6.3 Always-Plan A* 全局规划与持续状态流伺服
- **解决什么问题**：根除旧 Nav2 `14,636×` 未知拒航、`1,401×` Abort、起点占障瘫痪、敌车故意堵路顶死不换路、到点被撞离不回位。
- **实施方案（5~10Hz 增量重规划，RMUL `< 2 ms`）**：
  1. **持续伺服与撞离回归**：50Hz 主循环永远追踪最新 `(goal_x, goal_y)`，目标位移 `> 0.05 m` 时 `NavEngine` 与 `AlwaysPlanAStar` 同步触发重规划、释放到点锁存并刷新全局路径终点；距离 `≤ 0.15 m` 输出零平移速度（保持小陀螺）；被敌车撞离 `> 0.25 m` 自动无缝重启规划拉回。
  2. **敌车故意堵路自动换路与跨走廊防振荡**：动态占据格在全局代价图中叠加高通行惩罚；若当前主路径前方被动态障碍连续阻塞 `> 0.3 s`（`block_confirm_s`），立即切换至替代走廊并标记 `REROUTED_BLOCKED`；对于未触发阻塞确认但空间偏离 `≥ 1.5 m`（`distinct_route_deviation_m`）的跨走廊切线，除需满足 `15%` 代价滞回阈值外，还须沿车体当前位置之后的有效剩余轨迹连续持续优于当前路径 `≥ 0.6 s`（`distinct_reroute_confirm_s`）才允许切换，且每次跨走廊切线后施加主路径承诺冷却期（`reroute_cooldown_s = 4.0 s`，同目标下重复切线逐级加倍至最高 `4×`，若新路径本身被连续阻塞仍立即豁免换路；时间回拨/回放循环时自动清零冷却与切换计数；以上参数均可在 `config/navigation.default.yaml` 的 `planner` 段配置），根除窄廊道边缘动态代价抖动与 TTL 老化引发的往返振荡；若全图通路均被彻底封死，退化为“忽略动态障碍规划”，贴近缺口伺机通过，**永不 Abort**。
  3. **起点在障碍内两级兜底**：
     - 一级：不拒绝起点！在障碍内部按静态 ESDF 梯度赋予“向外走代价递减”的势能，规划最短脱困段接入正常路；
     - 二级：若起点深陷大块障碍无有效梯度，直接生成朝向最近自由格（或直接朝向目标方向）的直线冲出路径，低速冲出障碍区后切回正常规划。
  4. **目标点被占/在障碍内**：绝不将目标向外投影偏移，始终直接规划指向原始 `goal_xy`（标记 `GOAL_IN_OBSTACLE_RAM`），并在近距离允许贴近顶推压迫，敌车离开即刻占点。

### 2.6.4 扫掠正方形连续 ESDF + 50Hz 独立 C++ Omni-MPPI（2-DOF / 3-DOF 自适应）
- **解决什么问题**：解决旧 Nav2 MPPI 壳子卡死/拒发、大包络圆无法进窄洞、云台高速自瞄转头抢占平移加速度、纯势场在多敌车动态博弈时震荡。
- **实施方案**：
  1. **精确实时 2D ESDF**：每周期对融合后的局部栅格执行 $O(N)$ Felzenszwalb 欧氏距离变换，单次耗时 `< 0.5 ms`，获得任意浮点坐标的精确距离 $d(x,y)$ 与梯度 $\nabla d(x,y)$。
  2. **短制动窗扫掠正方形包络**：
     - 车体半宽 $b = 0.297\text{ m}$，外接圆半径 $R = 0.420\text{ m}$；在制动窗 $\Delta t_{\text{brake}} = 0.25\text{ s}$ 内由实测自旋角速度 $\omega_{\text{spin}}$ 计算扫掠角 $\Delta\phi = \min(\pi/2, |\omega_{\text{spin}}|\Delta t_{\text{brake}})$：
     - 自由小陀螺时（$\Delta\phi = \pi/2$）：自动等价于半径 `0.42 m` 圆查车心 ESDF，杜绝边角甩出抽墙；
     - 停旋对齐时（$\Delta\phi \to 0$）：平滑收缩为真实朝向 $\psi_{\text{base}}$ 的 `0.594×0.594 m` 正方形，采用 **20 个重叠圆盘（平齐边界零凸出）** 查 ESDF $\min_k (d(p_k) - r_k)$，单边留足 `10 cm` 裕量过 `0.80 m` 洞。
  3. **50Hz 独立 Omni-MPPI 核心（单核 `< 2.5 ms`）**：
     - **世界固定系积分、物理速度观测恢复与防反锁制动**：全部 20 步（`T = 1.0 s, dt = 0.05 s`）轨迹推演与加减速限幅均在静止 `map` 系下进行，直至发串口前最后一刻按最新 $\psi_{\text{gimbal}}$ 旋回 `gimbal_nav` 系 `(vx, vy)`，杜绝云台转头吃光加速度额度；`vel_est_` 对合法物理量程内的速度采用速率受限平滑跟踪（顶墙静止或碰撞减速能在数拍内自然收敛回真实速度、绝不永久锁死旧指令），对非有限值或超物理极速（`> 1.1 × vmax`）的撞击畸变尖峰执行安全衰减；首步约束采用沿期望方向与正交方向的物理非对称制动——正交分量严格遵守 `max_acc*dt`（绝不产生整车横向突变），而逆向分量可连续平滑制动回零（不设突变阈值、亦不锁定反向驱动，被占障碍目标仍允许贴近顶推并受 `hard_safety_esdf_` 硬约束）。
     - **2-DOF / 3-DOF 无缝自适应与坡洞复合提速**：
       - `FREE_CRUISE`（无 yaw 权）：自动切 **2-DOF 模式**，仅采样 256 条 $(v_x, v_y)$ 序列，固定输出 `wr = 0`（收敛更快、前瞻绕车丝滑）；
       - `TUNNEL_DUCK / SLOPE_ALIGN`（有 yaw 权）：无缝切 **3-DOF 模式**，联合采样 256 条 $(v_x, v_y, \omega_r)$ 序列；`TUNNEL_DUCK` 沿路径切向执行各向异性采样（保持轴向探索、适度收敛横向噪声），关闭洞内动态障碍预测避障（仅遵循窄洞地形约束），默认以 `1.8 m/s` 高速穿出（与 `slope_max_vel_mps` 一致），避免洞内拖沓或爬坡失速；
     - **确定性种子轨迹保底**：每周期在 256 条随机样本外固定注入 1 条沿路径逐步前推 lookahead 的确定性 Pure-Pursuit（+ 3-DOF 时的 90° 对称 P-角速度）参考轨迹，数学上保证最坏情况下也永不退化无解且不会在 0.55m 处回拉减速；
     - **综合软代价**：路径贴合 + **沿 A* 路径弧长测地剩余距离前瞻进度**（彻底避免 U 型发卡弯/隔墙场景下欧氏直线距跨墙拉偏进死胡同；`TUNNEL_DUCK` 下前瞻推进权重提至 `1.5×` 保证快速穿出）+ 扫掠正方形 ESDF **连续排斥**（`TUNNEL_DUCK` 下 `safe_margin = 0.045 m` 并允许 `3 cm` 轻微地形擦边软容忍，在 `cl ∈ [-0.030, +0.045] m` 区间仅以 `0.16 × weight_obstacle` 温和横向自居中、不设洞口刹车减速；`SLOPE_ALIGN` 下 `safe_margin = 0.055 m` 低于 `0.75~0.80 m` 窄廊道居中净空 `0.073~0.078 m`，避免入口形成排斥/防顶墙刹车势垒；`FREE_CRUISE` 下 `safe_margin = 0.09 m`；超出容限真撞墙时连续陡增排斥；`TUNNEL_DUCK` 期间同时关闭洞内动态障碍预测避障与 `TERRAIN_TUNNEL` 洞体内的全局动态重规划干扰）+ 加速度平滑 +（3-DOF 时）90° 四向对称最小转角代价：
       $$\Delta\psi_{\text{sym}} = \frac{1}{4}\operatorname{atan2}\!\big(\sin 4(\theta_{\text{axis}} - \psi_{\text{base}}),\ \cos 4(\theta_{\text{axis}} - \psi_{\text{base}})\big) \in \left[-\frac{\pi}{4}, +\frac{\pi}{4}\right]$$
       最大转角仅 `≤ 45°`（耗时 ~0.35s），进洞/进坡零停顿边走边对齐；洞内正方形四角受两侧真实洞壁 ESDF 峡谷对称斥力约束，**直接优化出回正 `wr` 将车身拧平居中滑出**。
  4. **卡滞脱困看门狗（逐 tick 安全复核）**：非零目标距离下连续 `1.5 s` 实际位移 `< 0.05 m` 时，使用与 MPPI 一致的 `effectiveSpinSweepRad` 扫掠足迹（含 3-DOF 降旋残余自旋包络）基于 `hard_safety_esdf_` 挑选安全脱困方向——当起点已在硬碰撞内时要求全路径中间点 `hard_min` 亦严格改善而非仅终点改善；并在脱困脉冲期间逐 50Hz 控制步复核当前与前瞻中/末端点（`0.06s / 0.12s`）的常规/硬安全净空及脱困进展，一旦净空恶化或脱离卡点立即中止脉冲并当拍重规划重求解，杜绝开环盲脉冲。

### 2.6.5 四步纯物理过洞与门控闭环总结
1. **外扩 `±0.45 m` 独立缩头触发框 + `±1.0 m` 走廊漂移擦除框 + `WAITING_FOLD` 进洞门控**：漂移 40~60cm 仍提前置 `yaw_mode=2 (TUNNEL_DUCK)` 缩头停旋，并在收到新鲜 `fold_state == 2 (FOLDED)` 后放行进洞；
2. **统一低空障碍高度上限 `0.21 m`**：250mm 洞顶透明消失，6~21cm 真实洞壁与挡路敌车完整保留；
3. **近场 `3.0 m` 实时点云 + 射线覆盖先验假墙（仅局部 MPPI 层）**：局部 ESDF 消除 20~40cm 漂移导致的双墙夹死，同时全局 A* 始终锁定不可变先验 `static_base_occ_`，绝不穿墙/穿禁行区；
4. **3-DOF MPPI 20 圆盘平齐边界正方形查实时 ESDF 自拧平居中**；
5. **门控 A**（穿洞暂停后台匹配写入防微跳）+ **乐观退出迟滞**（不再准备进洞且整车轮廓完全离开缩头框 + `0.25m` 迟滞持续确认后安全抬头，头顶回波保留作诊断监控；超时 `15s` 自动 `TUNNEL_RETREAT` 回退并封洞换路）。

---

## 2.7 双轨仿真体系（Gazebo 物理抽检 + Web 秒开轻量仿真）

### 目的与解决的问题
- **解决什么问题**：仅靠 Gazebo 启动慢、不方便 10× 批跑几百次故障注入测试；而仅靠轻量仿真缺少真实坡道重力/四轮摩擦物理。
- **实施方案**：
  1. **轻量快速闭环仿真器**（供 Web 一键切换与 `tests/scenarios/` 批跑）：读取官方 `.stl`（离线由 `.step` 转换）+ 可选 8m 体育馆顶，按 MID-360 视场做 2.5D/3D 射线采样并叠加噪声、120 RPM 小陀螺、敌车堵路/推撞、人为注入 40cm 地图漂移、围人 30s 等毒点，`< 1 s` 秒启并支持 10× 加速批跑；
  2. **Gazebo 物理抽检与陌生房间测试**：升级现有 `sentry_gazebo` 适配新 `chassis_comm` 协议，支持 `arena:=rmul`、`arena:=rmuc` 以及新增的 `arena:=custom_room`（`10×8 m` 非对称陌生房间，内含宽走廊、`0.88 m` 窄门、`0.85×0.25 m` 自搭矮洞、纸箱/悬空实验桌与巡逻动态障碍，无官方先验图），用于与真车同构演练无先验直跑、自扫建图、一键地形生成/标注、低空匹配及录包回放全流程。

---

## 2.8 新版 5 页响应式 WebUI 指挥台 (`tools/web_ui`)

### 目的与解决的问题
- **解决什么问题**：旧 WebUI 看不到程序到底卡在定位、匹配还是规划的哪一步；没有三色匹配直观校验；手机端不好操作；串口易与自瞄串号。
- **实施方案**（HTTP+JSON 单端口工作台，PC + 手机端响应式兼容，顶部常驻 **五盏健康灯、自动录包开关、实车防误触「操控锁」、RMUL/RMUC/陌生房间仿真场地选择、`启动 Gazebo 仿真 / 启动真车系统 / 停止系统`**）：
  1. **Tab 1 · 总览与定位匹配**：实时状态机拓扑 SVG 与卡点原因面板（含运行中地图不一致告警）+ **运行中地图实时热重载（`reload_map` 同步刷新 `pnav_localizer` 与 `sentry_nav_core` 的先验点云与静态障碍图，锁车状态下亦实时刷新代价地图）** + **4 档场景预设一键切换**（`RMUL 竞赛` / `RMUC 竞赛` / `自建场地实测 (2.0 m/s)` / `无先验直跑纯建图 (2.0 m/s)`，切纯建图自动归零原点与 Z=0 并清空旧体素）+ 障碍高度/匹配高度/最高平移速度实时热调 + 3 个正交开关 + 灰/绿/红三色 2D 匹配叠图与左键拖拽设初值 + 导航实时地图（无先验时自动隐藏旧官方地图并居中自适应，快捷测试目标自动切相对短距点）。
  2. **Tab 2 · 地图与离线优化**：纯建图模式切换、统一保存至 `maps/custom/<名称>/`（仅写 `prior_low.pcd` 与含地面 `map_full.pcd`，不再冗余复制 `map.pcd`）、**一键自动生成平地地形（自动将平地 Z 归一化至 `0.00 m` 并剔除地面点生成 `prior_low.pcd`，同时生成可二次编辑的 `auto_terrain.surf.npz`）**、一键「半场 180° 拼全场」以及离线地图优化入口。
  3. **Tab 3 · 地形标注**：完整保留升级的 Web 地形标注工作台（加载 `.step/.stl`/含地面 `map_full.pcd`/`.surf.npz`，修复 250mm 洞口，支持标注地图原点/方向及真实纸箱洞或平地虚拟洞/坡/禁行区；编辑 `maps/custom/<名称>/` 下的工程时默认**原地导出**并自动同步 `.surf.npz`、按地形高程严格去地面重建 `prior_low.pcd` 并热重载运行中节点，避免产生嵌套 `auto_terrain_terrain/` 子目录）。
  4. **Tab 4 · 参数配置**：全量 `config/*.yaml` 参数在线热改保存（含 `navigation.yaml`、`hardware.yaml`、`sim.yaml`、`system.yaml`）与快捷参数同步。
  5. **Tab 5 · 日志与报告**：`logs/<时间戳>/` 飞行黑匣子与分段 MCAP 管理、**真车/仿真 MCAP 录包一键离线回放（支持倍速与循环）**、一键导出诊断包、`sentry_sim_runner` 轻量仿真回归触发以及 `tests/reports/` 视觉验收报告直览。

---

## 2.9 分阶段实施路线、持久化测试与视觉报告验收规范

### 强制四件套任务视觉报告（每次阶段/回归自动生成，可在 Web Tab 5「日志与报告」直览）
1. `overview_trajectory.png`：全场俯视轨迹图（真实墙、敌车轨迹、机器人速度热力轨迹、**红圈标出全程离墙/敌车最近的 Top 3 危险点及厘米数**）；
2. `keyframe_snapshots.png`：关键帧四联图（开机三色匹配叠图、敌车堵路换路瞬间、40cm 漂移下过 0.80m 洞瞬间、被推偏 0.5m 自动回位瞬间）；
3. `metrics_curves.png`：四联时序曲线（期望 vs 实际速度、最近障碍距与安全线、匹配内点率/位姿误差、距目标距离）；
4. `replay.gif` + `report.html`：加速回放动图与量化通过表。

### 三阶段实施里程碑（分支 `refactor/sentry-nav-v2`）

| 阶段 | 核心交付内容 | 量化验收标准（全部通过方可进入下一阶段） |
| --- | --- | --- |
| **Phase 1：极简骨架、单进程容器、地形修复与精简定位后端** | 1. 完成 v2 重构并合入 `main`，移除 Nav2 相关包与 `surface_studio.py`，落地 `config/*.default.yaml`、`docs/mcu_protocol_todo.md` 与 `cli.sh`；<br>2. 修复 `nav_terrain` `min_clear=0.20m` 并导出统一 2.5D `terrain.bin`（`PNAVTRN2`）与 `terrain.msgpack`，实现 `cad_map_builder` 与半场 180° 拼图；<br>3. 加固 ZLIO 前端（全高输入、软衔接、速度熔断、射线清理），新建轻量定位匹配后端 `pnav_localization`（低空带通、Partial-Rank 软拉回、无失败三色输出、10s 断电安全 `auto_map`）；<br>4. 组装单进程 ROS 2 零拷贝容器（纯共享内存 `config/fastdds_shm.xml`）。 | 1. 成功从 `RMUL2027_3V3_V1.0.0.step` 导出正确含双 250mm 洞底与净空的 2.5D 地形包及 CAD 低空先验包；<br>2. 用 `ros2 bag play` 回放 `real_car_bag/202611292305/mapping_backup` 及历史 27 份赛场包：开机 `≤ 3 s` 锁定、**0 次 `LOST` 冻死**；<br>3. `kill -9` 模拟断电后验证 `auto_map` 文件 100% 完好，产出三色匹配叠图视觉报告。 |
| **Phase 2：通信层、`sentry_nav_core` 引擎与双轨仿真回归** | 1. C++20 重写 `chassis_comm` v2（`protocol_v2`：`gimbal_nav (vx,vy) + wr + yaw_mode` 下行、`goal_valid + yaw_enc + goal_xy` 上行 + 看门狗停转）；<br>2. 适配 `sentry_gazebo` 并实现 `sentry_sim_runner` 轻量闭环仿真器；<br>3. 完整实现 `sentry_nav_core`：顶层 `<200` 行显式迟滞状态机 + 2.5D 相对高程查表与矩形自遮挡剔除 + odom 系连续动态层与 3D 射线清理 + 扫掠正方形 ESDF + Always-Plan A*（堵路换路/起点冲障/障碍内目标直冲/持续伺服回归）+ 50Hz 2-DOF/3-DOF Omni-MPPI + 四步纯物理过洞与乐观退出迟滞。 | 跑通 `tests/run_all.sh` 全套极限场景并产出四件套视觉报告：<br>• 起点置障碍内：自动脱困 / 直线冲出；<br>• 目标被占直冲压迫 / 到点后被推偏 0.5m 自动回位；<br>• 敌车故意堵路自动换路 & 迎面平滑绕行 0 碰撞；<br>• **人为注入 40cm 漂移 + 8° 偏角**：仍零停顿丝滑通过 `0.80m × 0.25m` 矮洞、洞口站人自动绕路；<br>• Gazebo 上斜坡 90° 对称对齐稳健爬坡；<br>• 50Hz MPPI 单步 `< 3 ms`，全程 **0 Abort、0 死锁**。 |
| **Phase 3：5 页响应式 WebUI、断电黑匣子与全量收口** | 1. 落地单端口 5 页响应式 WebUI（总览与定位匹配、地图与离线优化、地形标注、参数配置、日志与报告）及顶部健康灯、自动录包开关与「操控锁」；<br>2. 落地 1s `fdatasync` JSONL 黑匣子 + 10s 分片封口 MCAP（`bag/bag_*.mcap`）+ 容量滚动清理 + 一键 60s 诊断包；<br>3. 固化 `tests/run_all.sh --fast/--full`、更新 `README.md` 与赛场 5 分钟 SOP。 | 1. PC 与手机端流畅操作全部 5 页，Web 推流延迟 `< 150 ms`；<br>2. 运行中强行 `kill -9` 模拟拔电池，验证 `auto_map`、日志、黑匣子与已封口 MCAP 100% 无损；<br>3. 全量 `colcon build`、`colcon test` 与 `tests/run_all.sh --full` 全部通过。 |
