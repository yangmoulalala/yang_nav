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
- **ROS 原子主通道 + 兼容只读镜像**：
  - 上位机内部 `sentry_nav_core ↔ chassis_comm` 统一采用**原子单话题**：下行 `/chassis/command`（`localization_interfaces/msg/ChassisCommand`，50 Hz，单条原子帧打包 `stamp, seq, yaw_mode, vx_gimbal, vy_gimbal, wr_chassis, self_x, self_y, pause_tx`）与上行 `/chassis/uplink`（`localization_interfaces/msg/McuUplink`，200 Hz，单条原子帧打包 `stamp, seq, goal_valid, fold_state, yaw_enc_rad, goal_x, goal_y`），从根源消除多话题竞态与 `goal_valid` 闪烁劫持；
  - 旧散列话题（`/cmd_vel`、`/chassis/yaw_mode`、`/chassis/pause_tx`、`/chassis/big_yaw`、`/chassis/fold_state`、`/chassis/goal_valid`、`/nav/goal_xy`）保留为只读兼容镜像供 WebUI / 录包工具使用（旧下行仅在无新鲜 `/chassis/command` 超过 `0.25 s` 时作回退）。
- **下行（上位机 → 下位机，50Hz 随 `/chassis/command` 透传，帧头 `0xA3`，24 字节）**：显式旋转/变形模式 `yaw_mode`（`0=FREE_SPIN`、`1=NAV_WR`、`2=TUNNEL_DUCK`）、`gimbal_nav` 云台水平正前系期望平移速度 `(vx, vy)`、**底盘（`base_link`）旋转角速度 `wr`**（rad/s，**仅控底盘、不控云台**）、当前己方视角自身坐标 `(self_x, self_y)`；由 STM32 在本地 1kHz 中断内结合编码器零延迟投影至四轮。
  - `yaw_mode == 0 (WIRE_FREE_SPIN)`：常规高度，下位机自行自由小陀螺；
  - `yaw_mode == 1 (WIRE_NAV_WR)`：常规高度，下位机停自由小陀螺，底盘严格按 `wr` 旋转（即使 `wr == 0`，用于 `SLOPE` / 近墙 / 窄廊道 90° 对齐及锁车主动刹停）；
  - `yaw_mode == 2 (WIRE_TUNNEL_DUCK)`：下位机同时执行停小陀螺 + 机械压低至 240mm，底盘旋转听从 `wr`（不控制云台）。
- **上行（下位机 → 上位机，200Hz，帧头 `0xA4`，17 字节）**：目标有效标志 `goal_valid`（u8）+ 车体折叠五态 `fold_state`（u8：`0=UNFOLDED, 1=FOLDING, 2=FOLDED, 3=UNFOLDING, 4=FAULT`）+ 实测底盘 `+X` 到云台 `+X` 编码器夹角 `yaw_enc`（rad，CCW 为正）+ 己方视角目标点 `(goal_x, goal_y)`。
- **`set_lock(true)` 先主动刹停后停发契约**：Web 开启急停操控锁时，导航引擎先连续 **`0.30 s`** 下发显式零速 `(0, 0, 0)` 主动刹车帧（洞内保持 `yaw_mode = 2 (TUNNEL_DUCK)` 防卡顶，洞外切 `yaw_mode = 1 (NAV_WR)` 令平移与小陀螺同步刹零），**满 `0.30 s` 后再置位 `pause_tx = true` 停发下行帧**，触发真车 `rmpp` STM32 500 ms 离线看门狗保护，彻底消除直接断发导致的 `0.96–1.1 m` 滑行失控；定位/雷达超时或 `fold_state == FAULT` 时持续下发显式零速 `(0, 0, 0)` 保持心跳在线。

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
1. **协议、原子 IPC 与串口鲁棒层（`chassis_comm` v2）**：
   - **原子 ROS 话题为主、旧话题只读镜像**：主订阅 `/chassis/command`（`ChassisCommand`，50 Hz）单回调原子更新 `(yaw_mode, vx, vy, wr, self_x, self_y, pause_tx)` 并立即透传 `0xA3`；主发布 `/chassis/uplink`（`McuUplink`，200 Hz）；旧话题（`/cmd_vel`、`/chassis/yaw_mode`、`/chassis/pause_tx`、`/chassis/big_yaw`、`/chassis/fold_state`、`/chassis/goal_valid`、`/nav/goal_xy`）保留为只读兼容镜像（旧下行仅在无新鲜 `/chassis/command` `> 0.25 s` 时接管）。
   - `protocol_v2.hpp/cpp`：小端二进制帧 + `CRC16/MODBUS` + **`O(N)` 有界 `UplinkParser`**（`4096 B` 缓冲上限、`512 B` 延迟紧缩阈值；对 **CRC 通过但字段越界或含 `NaN/Inf`** 的异常帧仅步进 **1 字节** 重同步，确保不漏吞嵌套其中的合法 `0xA4` 帧）：
     - **上行帧 `A4`（200Hz，17 字节）**：`SOF(0xA4)` + `goal_valid: u8` + `fold_state: u8 (0..4)` + `yaw_enc: f32`（底盘 `+X` 到 `gimbal_nav +X`，CCW 为正）+ `goal_x: f32` + `goal_y: f32` + `CRC16`；
     - **下行帧 `A3`（50Hz 事件驱动随 `/chassis/command` 透传，24 字节）**：`SOF(0xA3)` + `yaw_mode: u8 (0=FREE_SPIN / 1=NAV_WR / 2=TUNNEL_DUCK)` + `vx: f32`、`vy: f32`（`gimbal_nav` 系）+ `wr: f32`（rad/s）+ `self_x: f32`、`self_y: f32` + `CRC16`；
   - `transport` 与 I/O 保护：支持 `SimTransport`、`PtyTransport` 与 `SerialCdcTransport`（真车 STM32H723 USB-CDC，断线按 `reconnect_interval_s` 自动重连）；下行实现**非阻塞部分写入重试（partial-write retry）**——遇到短写或 `EAGAIN/EINTR` 时经 `poll(POLLOUT, 2 ms)` 最多重试 3 次补发剩余字节而不误关串口，仅在致命 I/O 错误或连续 10 次写入卡死后关闭重连；上行 200 Hz 轮询单拍批量排空突发缓冲（至多 `32 × 256 B`）并保留 `goal_valid` 边沿翻转合并发布；兼容旧固件 `RmppV1` 时以单调 `steady_clock` 每拍步进一次合成折叠态（绝不随突发帧数加速）。
   - **`set_lock(true)` 0.30 s 先主动刹停再停发**：收到 Web 急停操控锁时，导航层先连续 `0.30 s` 发送显式 `(0, 0, 0)` 主动刹车帧（洞内保持 `TUNNEL_DUCK`、洞外切 `NAV_WR` 刹停平移与小陀螺），随后才置位 `pause_tx = true` 暂停下行帧，精准对齐真车 `rmpp` STM32 500 ms 离线看门狗并消除 `0.96–1.1 m` 惯性滑行；定位/雷达超时或 `fold_state == FAULT` 时持续发显式零速保持心跳在线。
2. **`sentry_gazebo` 适配**：
   - 物理插件改为接收 `gimbal_nav (vx, vy) + wr + yaw_mode`：当 `yaw_mode == 0` 时模拟 120 RPM 自由小陀螺并在插件内部高频投影四轮；当 `yaw_mode == 1` 或 `2` 时切换底盘按 `wr` 闭环旋转（`yaw_mode == 2` 时同步模拟压低高度变化）；持续 200Hz 回传真实 `yaw_enc`（`/chassis/big_yaw`）。
3. **真车协议对接 TODO（写入 `docs/mcu_protocol_todo.md`）**：
   - `[TODO-MCU-1]` 与电控最终敲定 STM32H723 USB-CDC 帧头、字段字节序与 CRC 细节（仅需修改 `protocol_v2.cpp` 一处）；
   - `[TODO-MCU-2]` 云台 yaw 编码器零位已在电控端校准（上位机无零点偏置配置）；实车核对 `yaw_enc` 正方向（CCW），并配置 `/etc/udev/rules.d/99-pnav-mcu.rules` 固定别名 `/dev/pnav_mcu` 防止与 `pvision` 串号；
   - `[TODO-MCU-3]` 实测压低变形真实耗时与下位机小陀螺切换响应，微调提前触发裕量。

---

## 2.3 定位前端加固（`lidar_fusion` 清洁输入 + ZLIO 全高抗干扰与黑屏有界航位推算）

### 目的与解决的问题
- **解决什么问题**：
  1. 真实赛场日志中出现 `148×` `zlio: insufficient valid cross-frame planes`、`7×` `IMU sampling gap exceeds maximum interval` 与偏心小陀螺冷初始化固化假零偏/世界倾角；
  2. 场地低空仅占 4~6% 点云，一旦被敌车围堵极易失配，必须靠体育馆高空大平面撑住短时里程计；
  3. 激光短时遮挡/黑屏时若直接放任加速度二次积分会瞬间飞车，而旧实现缺少雷达级噪点过滤、双雷达对称故障接管及 `guard.*` 完整接线。
- **核心目的**：在绝不裁剪全高结构的前提下，从雷达合流到 ESKF 滤波建立全链路防退化、防写毒图、黑屏有界可控的里程计基石。

### 实施方案
1. **`lidar_fusion` 原始全高清洁合流与双雷达对称看门狗（`lidar_fusion/merge_node.py`）**：
   - **严禁高度/ROI 裁剪**：100% 保留体育馆高空桁架与全高墙面供 ZLIO 6-DOF 约束，仅按 `config/hardware.yaml` 同步 `min_range` 与 `max_range`（默认 `40.0 m`）；
   - **Livox `tag` 硬件噪点过滤与孤立飞点剔除**：依据 MID-360 `tag` 位域仅保留置信回波（bits 4..5 为 `0x00 | 0x10`）且无空间飞点标记（bits 2..3 为 `0x00`）的点；进一步通过 `filter_isolated_flying_points` 剔除相对相邻点（`±1` 及交织通道 4 步长 `±4`）发生剧烈测距跳变且在原位与半格偏移 `0.50 m` 3D 体素格中均完全孤立的飞点（不误删稀疏真墙），并对偏离扫描中位数 `> 2 s` 的异常点时间戳截断，防止 `uint32 offset_time` 溢出；
   - **双雷达对称降级看门狗**：双雷达模式（MID-360 + L2）同时挂接主/副看门狗（`_FALLBACK_TIMEOUT_S = 0.5 s`）——任意一路断流超时，存活一路立即单独接管输出 `/lidar/points`；当主雷达仍存活仅暂未对齐 `sync_slop` 时由主看门狗独占输出，避免两路时间戳交错。
2. **激光黑屏有界航位推算（`prediction.cpp` / `frontend/apps/node.cpp`）**：
   - `OutputPredictor` 实时跟踪 `lidar_age_s` 并在 `FrontendOdometry` 上发布 `lidar_age_s` 与 `tracking_state`：
     - `≤ 0.15 s`：`TRACKING (0)`（常规激光-惯性紧耦合）；
     - `0.15..1.5 s`：`COASTING_DEGRADED (1)`（陀螺姿态 + 衰减运动学速度先验）；
     - `> 1.5 s`：`LIDAR_BLACKOUT (2)`（**限速 `≤ 0.85 m/s` 的有界运动学航位推算**，结合陀螺积分姿态与衰减后的 `/chassis/command`〔回退 `/cmd_vel`〕平移速度先验推进位姿，**严禁无界加速度计二次积分**）。
3. **空窗快进衔接（`fastForwardAcrossGap`）与真正 `resetWarm()`（`odometry.cpp`）**：
   - 激光断流 `> 0.25 s` 恢复时，`fastForwardAcrossGap` 仅用陀螺积分跨窗保持准确倾角与航向、采纳有界运动学提示位姿/速度并膨胀不确定度，彻底避免加速度二次积分发散或冷重启黑屏；若空窗 `> 0.60 s` 则自动清空已过时的局部 `VoxelMap`，保留已标定重力与 IMU 零偏，首帧回归扫描立即重播种子图供后端无缝重定位；
   - 物理速度/跳变熔断（`> 5.0 m/s` 或单步跳变 `> 0.40 m`）触发真正 `resetWarm()`：保留已标定重力对齐与 IMU 零偏、重建新 odom 规范并将失控速度（`> 4.0 m/s`）清零/钳位，彻底杜绝把飞车速度拷贝进下一代次。
4. **门控写图、6-DOF 谱阻尼与滑窗冷初始化护栏（`odometry.cpp` / `filter.cpp` / `initialization.cpp`）**：
   - **门控 `VoxelMap::insert()`**：仅当 `update.accepted && matches >= 20`（或暖重置/黑屏恢复后的空图首帧建种）才允许写入局部体素地图，严禁失配/严重遮挡帧污染地图；
   - **6-DOF 谱退化阻尼**：`PoseObservationSystem` 在无量纲先验白化坐标系下对 6×6 观测信息矩阵做特征值分解，对强退化模态（`lambda_k / lambda_max < 0.005`）施加平滑二次谱衰减（`t²`），使被严重遮挡的方向自动退回 IMU 先验而不放大掠射噪声；
   - **滑窗冷初始化与零偏/倾角护栏**：初始化未通过时改为增量滑窗重试（不再整窗清空 20 帧拉长黑屏），并在接收前强制校验 `|b_g| ≤ 0.15 rad/s`、`|Δb_a| ≤ 0.80 m/s²`、`|v_init| ≤ 4.5 m/s` 与重力倾角漂移 `≤ 10°`，防止偏心高速小陀螺将假零偏或世界系倾角焊入初始地图；
   - **全量 `zlio_guard` 配置接线**：`navigation.launch.py` 将 `config/navigation.yaml` 中的 `guard.max_valid_speed_mps`、`guard.max_single_step_jump_m`、`guard.max_input_gap_s` 与 `guard.enable_ray_clearing` 完整透传至 ZLIO，保持“仅按射线穿透清理动态体素、绝不按时间盲删静态墙”原则。

---

## 2.4 轻量透明匹配器与运行同步自动建图后端 (`src/localization/pnav_localization`)

### 目的与解决的问题
- **解决什么问题**：
  1. 旧 `backend` 有 44 个文件并重度绑定 `GTSAM 4.2 + PCL + VTK + MPI`，实测日志触发 `1,100+×` `recovery source accumulation limits rejected`、`350+×` `odometry prior recovery failed`、`340+×` `global/ambiguous recovery failed`，进入 `LOST` 直接冻结 TF 导致整局趴窝；
  2. 旧匹配器未对输入点云做高度带通，把 85% 天花板算进内点率分母导致 CAD 匹配必败；
  3. 赛场打完比赛来不及点保存地图。
- **核心目的**：用 **~800~1200 行透明纯 C++（`Eigen3 + nanoflann + OpenMP`）** 重写永不冻死定位后端，实现“低空对称带通匹配 + Partial-Rank 防退化软拉回 + 运行即建图断电安全落盘”。

### 实施方案
1. **四个正交布尔开关**（取代僵硬模式分支）：
   - `use_prior_terrain_map` / `match_on_startup` / `continuous_match_correction` / `mid_match_relocalization`（默认 `true`，完全解耦可随时热切），完整覆盖纯 LIO 兜底、纯 LIO + 先验地形、仅开局匹配、全时软拉回与局中自动全局重定位组合。
2. **赛场故障可运行健康契约（`/localization/health`）与开局不罢工降级**：
   - 以 25 Hz（及 `health_mode` / `map_epoch` 跳变时即时）发布 `/localization/health`（`localization_interfaces/msg/LocalizationHealth`），暴露 `odom_instance_id`、`odom_epoch`、`map_epoch`、`health_mode`（`MODE_LOCKED=0`、`MODE_STARTUP_UNLOC=1`、`MODE_DEGRADED_LIO=2`、`MODE_COASTING_IMU=3`、`MODE_LIDAR_BLACKOUT=4`、`MODE_FRONTEND_FAILED=5`）、`locked`、`diverged`、`lidar_age_s`、`inlier_ratio`、`rmse_m` 与 `recommended_max_vel_mps`；
   - **开局不罢工降级**：若开局匹配超过 `2.0 s` 仍未锁定 `GREEN`，自动发布 `MODE_STARTUP_UNLOC`（`locked=false, recommended_max_vel_mps=1.4`），放行下游按 `spawn_pose_self + LIO` 安全起跑，同时后台每 `2.0 s` 持续重试匹配直至锁定切入 `MODE_LOCKED`；
   - **雷达黑屏优雅限速**：随 ZLIO `lidar_age_s` 平滑进入 `MODE_COASTING_IMU`（`0.15..1.5 s`，推荐 `1.2 m/s`）与 `MODE_LIDAR_BLACKOUT`（`> 1.5 s`，推荐 `0.8 m/s`），绝不冻结 TF 或进入 `LOST`。
3. **CAD 先验点云包生成器（`tools/cad_map/cad_map_builder.py`）与多高程对称带通**：
   - 直接读取官方 `.step / .stl / .blend` 按己方视角场地坐标表面均匀采样，输出标准先验点云与 2.5D `terrain.bin`（`PNAVTRN2`）；
   - `TerrainElevation` 加载 `terrain.bin` 时预计算 O(1) 局部高程带与地面掩码：`localBandAt` 通过多源 BFS 让厚墙与外围挡继承最近可通行地面高程；`isConfirmedFloorPoint` 采用可通行邻域包络剔除平地/斜坡地面（修复墙脚与坡边 `9.4%..30.4%` 地面点漏滤，同时在 `OBSTACLE` / `HARD_FORBIDDEN (9)` 及陡坎处保持保守）；`groundZAt` 仅查可通行格网、永不回退到障碍物顶高；
   - 仅在匹配阶段对因果拼帧点云（`accum_window_s = 0.35 s`，超窗截断最新帧）执行与先验严格对称的逐点局部带通 `[z_ground + match_z_min_m, z_ground + match_z_max_m]`（模板默认 `0.08 ~ 0.50 m`，RMUC 可放宽至 `1.00 m`），高空天花板绝不计入内点分母；
   - **严格单调发布、代次保护与时钟重置恢复**：独立 `MutuallyExclusive` 回调组 200 Hz 转发 `/frontend/odometry`（绝不被 10 Hz 点云或后台 ICP 阻塞）；ZLIO 代次切换按 4-DOF（yaw + 平移）无缝重锚并将 Z 锚回局部地形地面高程 + `gimbal_height_m`，同图 `reload_map` 自动重锚坏 Z，时钟回退 `> 0.5 s` 自动重置水位。
4. **原则化 `LowBandMatcher`、自旋安全 `apply_pose` 与隔离 `pending_candidate_`**：
   - **Spatial + Yaw NMS 粗搜 + 2 线程 OpenMP 上限**：在 `search_radius_m`（默认 `2.5 m`）内粗搜后经空间（`≥ 0.70 m`）+ 航向（`≥ 25°`）NMS 保留前 10 个独立局部峰；OpenMP 严格限 2 线程避免抢占 50 Hz MPPI；
   - **Schur 解耦水平 3×3 Partial-Rank + 置信域限幅**：双分辨率 Huber 点到面 ICP 先对 Z 自由度做 Schur 消元，仅在纯粹水平 3×3 `(x, y, yaw)` 子系统执行 Partial-Rank 退化截断（根除 Z 先验权重拉高最大特征值误截断水平约束的问题），并对单种子施加平移/航向置信域限幅；
   - **收紧绿灯门槛与歧义裁决**：`good_inlier_ratio = 0.72`、`good_rmse_m = 0.050`（且要求 `inlier_count >= 35 && !degenerate_truncated`）；引入尺度感知多峰歧义检查与提示先验平局裁决，且 `summary` 始终在最终降级裁决之后格式化输出，杜绝文本与灯色自相矛盾；
   - **操作手交互与状态隔离**：手动匹配尊重前端拖拽航向（带 `"yaw"` 时默认 `full_yaw_sweep = false`），自动应用严格门控 `offset_from_hint_m <= search_radius_m + 0.60 m`；`apply_pose` 省略 `"yaw"` 时原子保留小陀螺实时旋转航向；`pending_candidate_` 独立封存自身 `T_odom_body_ref` 绝不被 2 Hz 软拉回覆写（根除 `apply_candidate` 瞬移隐患）；异步匹配请求忙时排队而非静默丢弃；永不报错锁死，始终输出红黄绿灯与三色 2D 叠图数据。
5. **Partial-Rank 后台温和软拉回与加固局中全局重定位（`MidMatchRelocalizer`）**：
   - 开启 `continuous_match_correction` 时，后台 2 Hz 执行局部点到面 ICP（水平 3×3 Partial-Rank 截断 + 单步限幅平移 `≤ 0.03 m`、旋转 `≤ 1.5°`、地形参考 Z `≤ 0.02 m`），微小修正（`< 0.05 m`）不递增 `map_epoch`，遮挡或失配静默跳过；过洞（`/nav/pause_match_update == true`）主动暂停；
   - **`mid_match_relocalization: true`（默认开启）**：独立纯策略状态机，对 `offset > 0.50 m` 的局中大跳变强制执行 **2-of-2 时序一致性门控**（相邻两帧经里程计递推一致于 `0.30 m / 12°`，或满足超高置信单帧快速通道 `inlier ≥ 85%, rmse ≤ 4.5 cm, inliers ≥ 60, offset ≤ 3.0 m`），OpenMP 同样限 2 线程；在 **ZLIO 代次重置或雷达黑屏恢复瞬间** 自动武装全局重定位（黑屏恢复搜索半径按黑屏时长动态缩放 `clamp(1.5 + 1.2 × dur, 2.5, 5.5) m`），单帧弱 `YELLOW` 不清除挂起触发。
6. **运行即建图（双路低空 + 全 3D 含地面）+ 非官方自定义场地闭环 + 半场 180° 拼全场**：
   - 后台同时以 10 s 原子落盘 `logs/<时间戳>/auto_map/prior_low.pcd`（低空墙体，专供 ICP 匹配）与 `map_full.pcd`（`z ∈ [-0.30, 1.80] m` 含地面、墙体与 250mm 模拟洞顶，供非官方自定义场地地形标注与一键平地地形生成）；
   - 关闭 `use_prior_terrain_map`（纯建图/无先验直跑）时，自动解除官方先验 ROI 裁剪与官方地形高程 Z 锚定，支持全象限自由扫图与热切换；无先验直跑时 `LocalCostmap` 自动延长静态墙体记忆（基线 `no_prior_obstacle_ttl_s = 6.0 s`，持续命中墙体延至 `18.0 s`，动态障碍仍由 3D 射线穿透秒消）；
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

### 2.6.1 顶层唯一显式迟滞状态机、`NavEngine` 与 `NavNode` 并发隔离
- **解决什么问题**：杜绝旧系统行为树与底层插件互相套娃造成的暗箱死锁；消除 200 Hz 里程计、10 Hz 大点云、50 Hz 控制、10 Hz 遥测与管理命令间的线程阻塞；分离“单洞被堵”与“折叠机构全局失效”。
- **状态定义**：顶层仅维护 3 个显式通行态：
  - `FREE_CRUISE`：正常地形，底盘 yaw 权归下位机（`wr=0, yaw_mode=0`，2-DOF 平移 MPPI）；
  - `TUNNEL_DUCK`：进入独立缩头触发框（`tunnel_duck_margin_m = 0.45 m`）或路径前瞻 `≥ 0.75 m` 命中（`yaw_mode=2`，3-DOF MPPI 仅以 `wr` 控制底盘 90° 对齐，不控云台，穿洞暂停后台匹配微跳，避免路过隧道旁误缩头）；
  - `SLOPE_ALIGN`：沿路径前瞻 `≥ 0.85 m` 命中或进入 `SLOPE` 区域、命中**双侧受限窄廊道**（对向实墙净宽 `< 2 × (R_circ + 0.04 m)`）或**近墙受限区（净空 `< 0.51 m`，弥合 `FREE_CRUISE` `R_circ + 0.09 m = 0.51 m` 安全边际与窄廊道间的 3-DOF 死区）**（`yaw_mode=1`，3-DOF MPPI 仅以 `wr` 控制底盘 90° 对称边走边对齐，不缩头、不控云台；平地台阶/飞坡/起伏区本身不启此状态）。
- **状态转换、滞回与故障分级降级**：
  - `FREE_CRUISE → TUNNEL_DUCK`：机器人进入 `tunnel_duck_margin_m`（默认 `0.45 m`）墙体感知测地缩头框或路径前瞻 `≥ 0.75 m` 进入即刻置位，全程不停顿；
  - `TUNNEL_DUCK → FREE_CRUISE / SLOPE_ALIGN`：采用**乐观退出策略**（规避实车底盘自遮挡导致头顶检测误锁）——不再准备进洞且整车单次测地膨胀轮廓离开真实 `TERRAIN_TUNNEL` 洞体 `≥ R_circ + tunnel_exit_hysteresis_m`（`≈ 0.67 m`）持续确认时间（`≤ 0.25 s`）即抬头；雷达头顶回波计数（`overhead_hits`）保留为诊断遥测；
  - **局部单洞阻塞与全局折叠机构失效严格分离**：
    - **局部单洞超时（`TUNNEL_RETREAT`）**：单次连续 `TUNNEL_DUCK` 超过 `passage.tunnel_timeout_s`（默认 `15.0 s`）判定该洞受阻——若仍在洞内则保持压低与 3-DOF 对齐倒退回洞外安全点（入口亦被堵超过 `tunnel_retreat_timeout_s = 8.0 s` 则 BFS 切其他洞外安全出口）；完全离洞后通过 `TerrainGrid` 测地连通分量**仅封禁该单条隧道**（`tunnel_ban_duration_s = 30.0 s`、`tunnel_ban_cost = 60.0`），立刻抬头由 A* 改道；
    - **全局折叠机构降级（`fold_capability_degraded`）**：在洞口外 `WAITING_FOLD` 连续等待超过 `fold_wait_timeout_s = 3.5 s`，或安全离开门楣（`≥ R_circ + 0.10 m`）时持续收到 MCU `fold_state == 4 (FAULT)` 超过 `min(fold_fault_reroute_s, 0.85 s)`（适配真车 `rmpp` `1.0 s` `FAULT` 脉冲窗口）或在 `15.0 s` 内出现 `≥ 2` 次独立 `FAULT` 脉冲，则判定折叠机构全局降级——经 `collectAllTunnelPoints` 临时软封禁**全场所有矮洞**（`45.0 s`，代价 `120.0`）并立即退出 `TUNNEL_DUCK` 改走开放/斜坡通道，冷却期满且 MCU 恢复健康 `UNFOLDED` 时自动复原；
  - **流式目标保活与离屏阻塞记忆**：连续微调目标流（streaming goal）时保留 MPPI 动量、卡滞看门狗与重规划节奏而不误清空；每次触发 `REROUTED_BLOCKED` 时将首处阻塞坐标写入 `TacticalBitMask` 临时瓶颈软封禁（`dyn_bottleneck_*`，半径 `0.75 m`、代价 `75.0`、TTL `10.0 s`），防止绕开出雷达视场后遗忘阻塞立刻折返，当机器人抵近可见范围（`≤ 5.5 m`）确认该处已空出时立即早清并触发重规划；
  - `FREE_CRUISE ↔ SLOPE_ALIGN`：沿路径前瞻 `≥ 0.85 m` 命中 `SLOPE`、双侧窄廊道或 `< 0.51 m` 近墙区平滑切入 3-DOF 对齐；退出带 `slope_exit_hysteresis_m`（`0.30 m`）空间与 `slope_exit_confirm_s`（`0.45 s`）驻留滞回，防止单格雷达抖动。
- **`NavNode` 四隔离回调组、逐点点云运动去畸变与零嵌套锁纪律**：
  - 在 `component_container_mt` 内拆分 **4 个独立 `MutuallyExclusive` 回调组**（`control_cb_group_` 50 Hz 控制、`cloud_cb_group_` 10 Hz 点云摄入、`admin_cb_group_` 重载/命令管理、`telemetry_cb_group_` 10 Hz 遥测与代价图发布）+ 默认超轻量回调组（200 Hz odom、`/localization/health`、`/chassis/uplink`、TF）；`mtx_`、`engine_mtx_` 与 `telemetry_mtx_` 严格禁止嵌套加锁，遥测线程通过 `LocalCostmap::makeSnapshot()` 零阻塞读取快照；
  - **`onCloud` 逐点 `offset_time` 运动去畸变（`~50 µs/帧`）**：维护独立小锁保护的 200 Hz `OdomPoseHistory`（512 帧连续 `lio_odom -> gimbal_nav` 位姿环，隔离 2 Hz `T_map_odom` 软拉回并识别 `odom_epoch`/运动学跳变），在 `cloud_cb_group_` 内无锁按 `1 ms` 分桶做精确外参共轭 SE(3) 变换至扫描末位姿 `t_ref`（支持 `UINT32/INT32/FLOAT32/FLOAT64` 时间字段，缺省/全零/异常/跳变自动安全回退刚体），彻底根除 `2.5–4.1 rad/s` 小陀螺导致的 `25–63 cm` 墙体与洞口门楣拉花幽灵障碍并降低约 `100 ms` 感知延迟。
- **状态遥测**：每帧经原子 `/chassis/command` 下发控制，并 10 Hz 发布结构化 `/nav/status_json`（通行态、定位健康、导航态 `IDLE/NAVIGATING/HOLDING_GOAL/WAITING_FOLD/FOLD_FAULT/TUNNEL_RETREAT/ESCAPE_STUCK/EMERGENCY_LOCKED`、折叠降级与刹车标志、未动/降级精确原因）供 WebUI 实时绘制状态机图。

### 2.6.2 `TerrainGrid` 墙体感知测地场与 `LocalCostmap` 分层实时感知
- **解决什么问题**：解决旧系统“平行隧道跨墙误触发/双重膨胀”、“CAD 接缝 2.5 cm 单格坑洞”、“52.4 MB 固定 odom 栅格超 L3 缓存”、“全图重算 EDT 耗时长”、“雷达偏心把自家车角当敌车”、“人走后鬼影不消”与“30 cm 定位漂移双墙夹死”。
- **实施方案**：
  1. **`TerrainGrid` 预计算可通行测地 Dijkstra 与 CAD 接缝去坑洞**：
     - 加载 `terrain.bin`（或 `rebuildTunnel*`）时单次预计算**仅穿过可通行格网的有界测地 Dijkstra 场**（`tunnel_geo_dist_`、`tunnel_comp_id_`、`tunnel_axis_rad_`、`slope_geo_dist_`、`slope_axis_rad_`，复用 O(1) 戳记暂存零每帧堆分配），从根源一次性根除 5 类平行隧道跨墙/双重膨胀缺陷（触发/缩头框跨隔墙串扰、`bodyCompletelyOutsideTunnel` 二次叠加膨胀、连通分量提取串洞、`tunnelOutwardDir` 指向隔墙、坡洞复合区 `dir_rad_` 覆盖）；
     - `loadBin` 内置 **1 像素（`2.5 cm`，`≤ 0.04 m`）CAD 三角接缝坑洞去噪器**，自动修复平地甲板上的孤立单格高程尖坑。
  2. **车身矩形自遮挡剔除与 2.5D 漂移免疫相对地面高度滤除**：
     - 按真实底盘朝向 $\psi_{\text{base}} = \psi_{\text{gimbal}} - \theta_{\text{enc}}$ 剔除车身外扩矩形框内自遮挡点，结合帧级地面残差自校准与 3D 可通行表面椭球静态减除（不减除实体墙与敌车），并按 `local_floor_z` 与先验相对高差计算 $z_{\text{rel}}$；
     - **洞内独立障碍上限 `duck_obs_z_max_m`**：常规开阔区 `normal_obs_z_max_m = 0.45 m` 完整识别敌车车体，矮洞/缩头区独立使用 `duck_obs_z_max_m = 0.21 m`（互不覆盖、均可热调），保证 250 mm 洞顶自动透明且 6~21 cm 真实洞壁与洞内敌车留存。
  3. **不可变 `StaticLayerCache` + 1.6 MB 环形 odom 缓存 + Q8 Log-Odds 与对称 6.0 m 3D 射线清理**：
     - 静态先验层封装于共享不可变 `std::shared_ptr<StaticLayerCache>`，配合 `LocalCostmap::makeSnapshot()` 仅拷贝可查询地图层（跳过环形缓冲与暂存），实现 O(1) 无阻塞快照；
     - 在 `odom` 系用 **`1.6 MB`（`320×320 × 16 B`）`16×16 m` 环形滚动缓冲** 取代旧 `52.4 MB`（`64×64 m`）固定大数组，常驻 CPU L3 缓存；每格维护 **Q8 Log-Odds**（`int16_t ∈ [-1024, +2048]`）、持续命中计数（无先验持续墙体自动延寿至 `18.0 s`）与 **对称 `6.0 m` 真实光心 3D 射线清理**（与 `6.0 m` 动态插入半径严格对称，消除远环鬼影）；
     - **显式 `odom_epoch` / `map_epoch` 跳变冲刷**：区分前端 ZLIO odom 重置与后端离散地图重定位，分别精准冲刷/重映射动态层而绝不残留错位重影；
     - **odom 系 2D 恒速卡尔曼滤波（CV-KF）多目标移动障碍物跟踪**：在连续 odom 系跟踪移动敌车位置与速度矢量，启用先验时过滤贴近不可变静态墙（`< 0.22 m`）的漂移伪影。
  4. **局部 ROI 转置 2D 双重有符号 EDT（`~1.5 ms` @ RMUC `564×304`）**：
     - 对动态变化区域采用缓存友好的**局部 ROI 转置 2D Felzenszwalb 双重有符号欧氏距离变换**，在 RMUC `564×304` 栅格上将单次更新稳定控制在 `~1.5 ms` 内，动态层未变化时直接命中缓存跳过重算。
  5. **高度校验分级先验穿透清理与硬安全层解耦**：
     - 默认 **`allow_free_prior_ray_clear: false`**（官方竞赛 CAD 模式下 `AlwaysPlanAStar` 始终严守不可变 `static_base_occ_`，绝不误穿墙体、高台悬崖或规则禁区）；自建场地开启时仅允许对**非外边界、非 `HARD_FORBIDDEN`、非裸悬崖且高出周边地面 `≥ +0.08 m` 的实体先验障碍**，经**高度校验（CAD 校准射线 Z 穿透障碍高度带）**连续多帧确认后临时释放（保持 `4.0 s`，复扫 1 帧恢复）；
     - 近场 3-DOF 窄廊道/洞口偏移重影擦除仅作用于局部 `signed_esdf_` 供 `OmniMPPI` 居中防夹死；`TERRAIN_HARD_FORBIDDEN (9)`、场外边界与无过渡裸落差独立构成永不可擦除的 `hard_safety_occ_ / hard_safety_esdf_`，场内孤立未知与无先验模式保持乐观可通行。

### 2.6.3 Always-Plan 分层全局 A* 与 O(1) `TacticalBitMask`
- **解决什么问题**：根除旧 Nav2 未知拒航、Abort、大图搜索截断、跨走廊代价比较失真、目标落入硬禁区/图外与敌车堵路死顶。
- **实施方案（5~10 Hz 增量重规划，RMUC `< 2 ms`）**：
  1. **对齐廊道感知严格单调 `CostView` + 墙面掩码规划 ESDF + 2× 粗到细双层分层搜索**：
     - `StaticLayerCache` 启动预计算 `aligned_corridor_mask`（`tunnel_mask ∪ slope 0.35 m 测地邻域 ∪ 静态四轴双侧窄廊道`），`LocalCostmap::CostView` 区分对齐通道平滑居中代价与开阔区平衡旋转代价（`spin_w = 4.5`），保证全段 `C⁰` 连续严格单调非增，避免 1 m 窄坡/引道被错误折算成十余米绕路；常规与规划侧 ESDF 基于墙面掩码后的 `dyn_occ_` 构建（并对 `aligned_corridor_mask` 抑制 `esdf_s < 0.18 m` 贴墙擦碰），消除隐形贴墙噪点挤压窄道与误触发 `GOAL_IN_OBSTACLE_RAM`；
     - 静态图 `0.025 m → 0.05 m` 降采样严守 `TERRAIN_HARD_FORBIDDEN` `≥ 1/4` 不泄漏，对斜坡与静态窄廊道普通障碍采用 `≥ 2/4` 避免窄道过度腐蚀；`AlwaysPlanAStar` 采用 **2×2 粗网格拓扑搜索 → 走廊掩码精细 A* → 全图加权兜底救援（含针对混合动态/窄墙粗格可疑大绕路的有界投机精细核验）** 三级架构与 O(1) 代次戳记复用缓冲，在 **RMUC V1.1.0 全场 2,550 组起终点对上实现 0.00% 截断**、593 组 RMUC + 755 组 RMUL 随机点对 **0 次异常大绕路** 且单次均值 `< 4 ms`。
  2. **严格硬安全不可穿越与 OOB/`HARD_FORBIDDEN` 目标投影 + 合法地面目标直冲压迫**：
     - 严禁规划穿过 `hard_safety_occ_`（`TERRAIN_HARD_FORBIDDEN` / 场外围挡 / 裸悬崖）；若目标落于图外（OOB）或 `HARD_FORBIDDEN` 内，经 `projectGoalFromHardSafety` 投影至最近合法可达点并置 `hard_safety_projected`；
     - 若目标位于合法可通行地面但被敌车占据或落入常规软障碍内，**绝不向外投影**，直接指向原始 `goal_xy`（标记 `GOAL_IN_OBSTACLE_RAM`）并近距离贴近压迫，敌车让出即刻占点；起点在障碍内保持 ESDF 梯度脱困 + 直线冲出两级兜底，**永不 Abort**。
  3. **单调守卫后处理路径代价比较与非对称大绕路恢复**：
     - 原始路径统一经 ESDF 安全 Douglas-Peucker 化简 + 弹性带/B-Spline 光滑（窄道 `d < R_circ + 0.06` 收紧内切余量并附加 `≤ +2%` 代价/安全带单调回退守卫）+ `0.10 m` 等距重采样后，**统一使用后处理平滑路径计算 `evaluatePathCost`** 进行 15% 滞回比较（彻底消除原始折线与已平滑现役路径代价口径不一的抖动偏差）；
     - 路径前方被动态障碍连续阻塞 `> 0.30 s`（`block_confirm_s`）立即切换替代走廊（`REROUTED_BLOCKED`）并由 `NavEngine` 写 10 s 瓶颈软封禁；未堵死跨走廊换线（偏离 `≥ 1.5 m`）需连续占优 `≥ 0.60 s` 且受 `4.0 s` 承诺冷却约束；当绕行解除出现明显更短且无阻通路（`len_cand < 0.70 * len_active` 且缩短 `≥ 10 m`、代价 `< 0.75 * cost_active`）时豁免振荡冷却并避免 `REROUTED_BLOCKED` 推高振荡计次，实现瞬时堵路清除后立刻切回最短路；`TacticalBitMask` 版本变更自动触发重评；全路封死时退化忽略动态障碍伺机绕行。
  4. **O(1) 缓存代价脏盒 `TacticalBitMask`**：
     - 可自动扩展超 64 层的多层定时软禁区掩码，按每层脏包围盒与联合包围盒增量更新连续 `cached_cost_`，为 A* 提供 **O(1)** 单格代价查询；内置 `handleClockRewind` 在仿真/录包时钟回拨时重基准剩余 TTL 并保护永久层，防止封禁被意外拉长或清空。

### 2.6.4 扫掠正方形连续 ESDF + 50Hz 独立 C++ Omni-MPPI（2-DOF / 3-DOF 自适应）
- **解决什么问题**：解决旧 Nav2 MPPI 壳子卡死/拒发、大包络圆无法进窄洞、云台高速自瞄转头抢占平移加速度、50 Hz 控制步与 20 Hz 推演步长错位、爬坡重力倒溜以及横穿快速敌车时抢行撞车。
- **实施方案**：
  1. **短制动窗扫掠正方形包络与前瞻 `spin_sweep` 衰减**：
     - 车体半宽 $b = 0.297\text{ m}$，外接圆半径 $R = 0.420\text{ m}$；自由小陀螺时（$\Delta\phi = \pi/2$）查半径 `0.42 m` 圆；3-DOF 停旋对齐时采用 **20 圆盘平齐边界覆盖** 查 ESDF，并在前瞻时域内沿预测停旋过程平滑衰减 `spin_sweep_h[t]`，提前释放对齐后的窄洞净空而不提前虚刹。
  2. **50Hz 独立 Omni-MPPI 核心（单核 `< 2.5 ms`）**：
     - **解耦控制斜率锚点（`u_prev_cmd`）+ 真实 20 ms 分数热启动移位**：将第 0 步加速度斜率锚点 `u_prev_cmd` 与真实车体速度观测 `vel_est_` 解耦（防顶墙/爬坡积分饱和），热启动轨迹按真实控制周期比例 `control_dt_s / dt_s`（`20 ms / 50 ms`）精确分数移位，彻底消除 50 Hz 控制与 50 ms 推演步的相位错位；
     - **斜坡扰动观测器（DOB：`vel_drag_est_`）**：在斜坡/坡洞复合段实时估计指令与实测速度缺口并限幅平滑融入种子与前瞻动力学，主动补偿上坡重力倒溜与摩擦阻力；
     - **2-DOF / 3-DOF 自适应 + 确定性双种子保底**：`FREE_CRUISE` 自动 2-DOF（`wr = 0`），`TUNNEL_DUCK / SLOPE_ALIGN` 自动 3-DOF（`(vx, vy, wr)`，90° 四向对称转角 $\Delta\psi_{\text{sym}} \in [-\pi/4, +\pi/4]$，最大 `45°`）；在 256 条随机轨迹外固定注入确定性 Pure-Pursuit 与解析 **Cubic BVP 最优时间 Shot 种子轨迹** 并施加混合后安全护栏；
     - **逐阶段测地推进、定向目标足迹 RAM 与快速横穿绕后偏好**：代价融合路径贴合 + **逐阶段（stage-wise）沿 A* 弧长测地进度** + 20 圆盘 ESDF 连续排斥 + `raw_goal_map` 定向目标足迹 RAM 掩码（仅精准放行被占合法目标的局部顶推，绝不放松 `hard_safety_esdf_`）+ **快速移动障碍物前锥绕后偏好（pass-behind）与 `t=0` 防双重计费** + 3-DOF 90° 对称对齐与通道轴向速度平滑。
  3. **3-DOF 斜率受限 `ESCAPE_STUCK` 脱困看门狗（逐 tick 安全复核）**：
     - 非零目标距离下连续 `1.5 s` 实际位移 `< 0.05 m` 时，使用与 MPPI 一致的 `effectiveSpinSweepRad` 足迹基于 `hard_safety_esdf_` 挑选脱困方向，脱困期间保持 **3-DOF 朝向对齐与加速度斜率平滑（slewed）**，并逐 50 Hz 控制步复核当前与前瞻中/末端点（`0.06 s / 0.12 s`）的常规/硬安全净空与脱困进展，净空恶化或脱困立即中止并当拍重规划。

### 2.6.5 四步纯物理过洞与门控闭环总结
1. **墙体感知测地缩头触发框（`0.45 m`）+ 走廊漂移擦除框（`1.0 m`）+ `WAITING_FOLD` 进洞门控**：漂移 40~60 cm 仍提前置 `yaw_mode=2 (TUNNEL_DUCK)` 缩头停旋且绝不跨平行隔墙误触发，收到新鲜 `fold_state == 2 (FOLDED)` 后放行进洞；洞外等待超 `fold_wait_timeout_s = 3.5 s` 或持续/重复 `FOLD_FAULT` 触发全局折叠降级，绕走开放/斜坡通道；
2. **洞内独立低空障碍上限 `duck_obs_z_max_m = 0.21 m`（与开阔区 `normal_obs_z_max_m = 0.45 m` 解耦）**：250 mm 洞顶透明消失，6~21 cm 真实洞壁与洞内敌车完整保留；
3. **近场实时点云 + 高度校验 3D 射线覆盖先验假墙（仅局部 MPPI 层，默认 `allow_free_prior_ray_clear: false`）**：局部 ESDF 消除 20~40 cm 漂移导致的双墙夹死，同时全局 A* 始终锁定不可变先验 `static_base_occ_` 与 `hard_safety_occ_`，绝不穿墙/穿硬禁区；
4. **3-DOF MPPI 20 圆盘平齐边界正方形（含前瞻 `spin_sweep` 衰减）查实时 ESDF 自拧平居中**；
5. **门控 A**（穿洞暂停后台匹配写入防微跳）+ **单次测地膨胀乐观退出迟滞**（不再准备进洞且整车距真实 `TERRAIN_TUNNEL` 洞体 `≥ R_circ + 0.25 m` 持续确认后安全抬头，头顶回波保留作诊断监控；单洞超时 `15 s` 自动 `TUNNEL_RETREAT` 回退并仅封禁该单条隧道换路）。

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
