# yang_nav v2 — RoboMaster 哨兵自主导航重构栈

面向 RoboMaster 比赛实车（RMUL 8×12m / RMUC 28×16m）的高鲁棒、永不拒航、永不死锁单进程 ROS 2 Jazzy 导航架构。彻底移除 Nav2 黑盒链路，以统一自研 C++20 引擎、低空对称先验匹配、纯物理四步过洞与响应式 5 标签页 WebUI 指挥中心为核心。

> 完整需求与技术实施方案见 [docs/refactor_plan_v2.md](docs/refactor_plan_v2.md)，真实 STM32H723 USB CDC 串口联调协议清单见 [docs/mcu_protocol_todo.md](docs/mcu_protocol_todo.md)。

---

## 核心架构特性

1. **单进程零拷贝 ROS 2 Jazzy 容器（`nav_bringup`）—— 真车与 SimMaster 完全统一、零区分**：
   - 将 `pnav_localizer`、`sentry_nav_core`、`chassis_comm` 与 `zlio` 全部装载进同一个 `component_container_mt`（启用 `use_intra_process_comms:=true`）；
   - **不再区分「仿真环境」与「真实环境」**：无论对接物理实车还是外部手动启动的 `/home/yang/SimMaster`（已按真车对齐 MID-360 IP `192.168.10.145 -> 192.168.10.50`、雷达安装外参、内置 IMU 出厂偏置与 USB-CDC 串口），均以唯一默认实时模式（`mode:=live`，`use_sim_time:=false`）运行完全一致的硬件链路（`livox_ros_driver2` + `robot_state_publisher` + `lidar_fusion` + `pnav_container`）；
   - 仅额外保留离线回放模式（`mode:=replay`，`use_sim_time:=true`，自动过滤旧 `/tf` 只回放原始传感器与底盘反馈，不启动雷达驱动和串口）；
   - 全链路通过 `config/fastdds_shm.xml` 强制 8 MiB 共享内存（SHM）+ 严格 `127.0.0.1` 回环 UDPv4 传输，既消除赛场双网卡/开机网卡就绪时序引起的 FastDDS `Host::id` 错配，又完全隔离外部网卡并兼容 WSL2 `networkingMode=mirrored`。启动默认不启用上位机操控锁（由下位机统一控制解锁）。
2. **LIO 前端与匹配后端点云严格解耦**：
   - **ZLIO 前端绝不做高度过滤**（完整保留赛场高空屋顶与围墙结构，防止车群遮挡退化）：`lidar_fusion` 同步执行 Livox `tag` 滤波、`max_range=40 m`、孤立飞点剔除与双雷达对称降级看门狗；ZLIO 内置物理速度/跳变熔断（`>5.0 m/s` / `>0.40 m`，全量 `zlio_guard` 参数由 `config/navigation.yaml` 透传）、`update.accepted && matches>=20` 门控写图、6-DOF 谱退化阻尼、滑窗冷初始化零偏/倾角护栏，并在激光黑屏时自动切入陀螺姿态 + 衰减 `/chassis/command` 有界运动学航位推算（`0.15..1.5 s` `COASTING_DEGRADED` → `>1.5 s` `LIDAR_BLACKOUT ≤0.85 m/s`，绝不无界积分加速度）。
   - **`pnav_localization`（零 GTSAM/PCL 依赖，纯 Eigen3+nanoflann+OpenMP）**：仅在先验匹配与后台 `auto_map` 阶段做场内低空对称带通（RMUL 默认 `0.08~0.50 m`，RMUC 可设 `1.00 m`），采用 Spatial+Yaw NMS 粗搜 + Schur 解耦水平 3×3 Partial-Rank Huber 点到面 ICP（2 线程 OpenMP 上限）；25 Hz 发布 `/localization/health`（`LocalizationHealth`），开局 `>2.0 s` 未锁自动进入 `MODE_STARTUP_UNLOC`（`1.4 m/s` 放行 + 后台持续重试），**默认启用 `switches.mid_match_relocalization: true`**（带 2-of-2 时序一致性门控与黑屏恢复自动重定位）；后台同时以 10 s 原子落盘 `prior_low.pcd` 与 `map_full.pcd`（关闭先验时自动解除官方地图 ROI 与高程锚定限制）。
3. **Always-Plan 全局 A\* + 50Hz 独立 C++20 Omni-MPPI（`sentry_nav_core`）**：
   - 连续状态流伺服追踪最新 `(goal_x, goal_y)`（允许 `(0, 0)`，到达 `<0.15 m` 零平移保持小陀螺，被撞离 `>0.25 m` 自动回位），`NavNode` 以 4 个独立 `MutuallyExclusive` 回调组隔离 50 Hz 控制、点云摄入、管理命令与 10 Hz 遥测快照。
   - **2× 粗到细分层 Always-Plan A\*** + O(1) 缓存代价 `TacticalBitMask`：严格单调 `CostView`、起点陷障沿双次 EDT Signed ESDF 梯度强制脱困、硬禁区/图外目标自动投影而合法地面被占目标直冲压迫（`GOAL_IN_OBSTACLE_RAM`）、敌车堵路自动换路（统一平滑路径 15% 滞回 + 离屏 10 s 瓶颈软封禁防折返）。
   - **2-DOF / 3-DOF 双态 MPPI + 堡垒坡道路径对齐**：普通巡航 2-DOF `(vx, vy)` 零角速度不干扰小陀螺；过洞（`TUNNEL`）/ 上坡与堡垒缓坡（`SLOPE`）/ `<0.51 m` 近墙与窄廊道自动切换 3-DOF `(vx, vy, wr)`，**`wr` 仅控制底盘旋转（导航永不控制云台 yaw）**，内置解耦斜率锚点（`u_prev_cmd` + 真实 20 ms 分数热启动移位）、斜坡扰动观测器（`vel_drag_est_`）、快速敌车绕后偏好与沿全局路径选取前方坡面轴向（消除六边形堡垒转角 60° 抖动），利用正方形底盘 90° 四向对称（最大对准转角 `≤45°`）行进间平滑对齐；到达堡垒平顶等平地目标保持（`HOLDING_GOAL`）时立即切回 `FREE_CRUISE` 恢复自由小陀螺；空旷区零速起步内置静摩擦起步斜坡防止 0.25 m/s 死区卡滞。
   - **3D 可通行表面静态减除 + 1.6 MB 环形动态层 + 硬禁区/物理墙分层**：`LocalCostmap` 采用共享不可变 `StaticLayerCache` + L3 常驻 `16×16 m` 环形 odom 缓存（Q8 Log-Odds + 对称 `6.0 m` 3D 射线清理 + odom 系 2D CV-KF 动态跟踪 + 局部 ROI 转置 EDT `~1.5 ms` @ RMUC），对先验可通行表面（平地、RMUC 拱形起伏地面、堡垒 6 面缓坡与顶面）执行帧级地面残差自校准 + 各向异性 3D 椭球表面减除（爬坡倾角 >4.6° 时自适应放宽扫描瞬态高程容差）+ 矮洞顶棚净空透视（绝不减除实体墙体，保证实体墙与堡垒顶敌车 100% 检出，同时彻底消除堡垒误报动态障碍）；静态层严格区分**实体物理墙（`OBSTACLE=1`，官方 CAD 模式默认 `perception.allow_free_prior_ray_clear: false`；自建场地开启后经高度校验 3D 障碍带射线持续穿透即临时释放）**与**硬禁区（`HARD_FORBIDDEN=9`：台阶、悬崖、波浪起伏路段、规则禁区与场外边界，永不被射线擦除）**；无先验模式配备局部 0.15 m 2.5D 连通坡度滤波，平滑缓坡不误报障碍。
   - **纯物理四步过洞 + 测地门控、乐观退出与分级退避换路**：`TerrainGrid` 预计算墙体感知可通行测地场（消除平行隧道跨墙串扰与双重膨胀），`±0.45 m` 独立缩头触发框（`tunnel_duck_margin_m`）+ 沿路径前瞻 `≥0.75 m` 保证压低变形时间与边走边对齐 → 开阔区 `0.45 m` / 矮洞内独立 `duck_obs_z_max_m = 0.21 m` 障碍上限（250 mm 洞顶自动消失、真实洞壁与洞内敌车留存）→ 近场高度校验 3D 射线局部覆盖漂移先验墙 → 20 圆盘平齐边界足迹 ESDF 自动居中；门控 A 过洞暂停后台 ICP，整车轮廓离开真实洞体 `≥ R_circ + 0.25 m` 确认后乐观抬头；**单洞超时 `tunnel_timeout_s: 15.0 s` 触发 `TUNNEL_RETREAT` 倒退并仅封禁该单条隧道（`30.0 s` / 代价 `60.0`），与折叠机构全局降级严格分离（洞口外 `WAITING_FOLD` 超 `passage.fold_wait_timeout_s: 3.5 s` 或持续/重复 `FOLD_FAULT` 封禁全场矮洞 `45.0 s` 并改走开放/斜坡通道）**。
4. **C++20 原子 IPC 与极简串口通信（`chassis_comm` v2 + `rmpp_v1` 兼容）**：
   - **原子 ROS 主通道**：上位机内部采用 `/chassis/command`（`ChassisCommand`，50 Hz 下行）与 `/chassis/uplink`（`McuUplink`，200 Hz 上行）消除跨话题竞态；旧话题（`/cmd_vel`、`/chassis/yaw_mode`、`/chassis/pause_tx`、`/chassis/big_yaw`、`/chassis/fold_state`、`/chassis/goal_valid`、`/nav/goal_xy`）保留为只读兼容镜像。
   - 下行 `0xA3`（24B @ 50Hz 事件驱动随 `/chassis/command` 透传，支持非阻塞部分写重试）：`gimbal_nav` 云台系平移速度 `(vx, vy)` + **底盘旋转角速度 `wr`（不控制云台）** + 显式 `yaw_mode`（`0=FREE_SPIN, 1=NAV_WR, 2=TUNNEL_DUCK`）+ `(self_x, self_y)`；WebUI 急停锁车（`set_lock(true)`）先连续 `0.30 s` 发送显式 `(0, 0, 0)` 主动刹车（洞内保 `TUNNEL_DUCK`、洞外切 `NAV_WR`）后再停发下行触发 STM32 500 ms 离线看门狗，消除滑行失控。
   - 上行 `0xA4`（默认 `v2`，17B @ 200Hz，`O(N)` 4096B 有界解析器 + 异常字段 1 字节重同步：`goal_valid` + `fold_state` + `yaw_enc` + `(goal_x, goal_y)`，真车 `rmpp` 与 SimMaster `tunnel_sentry` 一致；历史 15B `0xA4` 旧固件可按需切至 `rmpp_v1`）。
5. **5 标签页响应式 WebUI（PC + 手机）与非官方场地测试闭环**：
   - 总览「极简快速启动栏」（仅按运行方式 `匹配已有地图 / 自己建图 / 不建图直接运行` 与用户所选地图驱动，不区分仿真/真车、不硬编码场地，对应原子接口 `/api/v2/quick_launch`）、建图后一键「保存并去地形标注」及地形标注页「一键保存并导出地图」（`/api/terrain/save_and_export`）闭环；同时保留折叠高级面板（SVG 状态机拓扑 + 运行中同图无跳变热重载 `reload_map` + 参数预设 + 障碍高度/匹配高度/最高速度实时热调 + **分级实体先验障碍穿透清除开关 `allow_free_prior_ray_clear`**，绝不擦除悬崖、外边界与平地虚拟禁区）、定位与三色匹配叠加（灰/绿/红，无先验模式自动隐藏旧先验图并居中自适应）、地图保存到 `maps/custom/<名称>/` 与一键自动生成平地地形/半场 180° 自动对称拼接、**WebUI 地形标注编辑器**（支持导入含地面 `map_full.pcd` 标注原点与虚拟洞/坡/禁行区并原地导出同步 `prior_low.pcd`，自动去地面点并热重载）、配置编辑、日志/诊断 ZIP 打包、**MCAP 录包一键离线回放**（自动识别断电缺 `metadata.yaml` 的分段包并自动补索引）与可视化评测报告直览。

---

## 目录与配置规范

- `config/*.default.yaml`：受 Git 跟踪的默认配置模板（`hardware` / `navigation` / `system`）；`navigation.default.yaml` 关键赛场默认值：`switches.mid_match_relocalization: true`、`perception.allow_free_prior_ray_clear: false`、`passage.fold_wait_timeout_s: 3.5`。
- `config/*.yaml`：本机配置（`.gitignore` 忽略），首次运行 `cli.sh` 自动从模板复制生成。
- `maps/cad_rmul/`：由 `tools/cad_map/cad_map_builder.py` 直接从 `RMUL2027_3V3_V1.0.0.step` 生成的低空先验点云与 `PNAVTRN2` 地形网格。
- `maps/custom/<名称>/`：WebUI 保存的自扫非官方测试场地目录（统一存放 `map_full.pcd`、`prior_low.pcd`、`auto_terrain.surf.npz` 与原地导出的 `terrain.bin` 套件，不生成重复 `map.pcd` 与嵌套子目录）。
- `logs/`：按会话分目录的断电安全异步黑匣子日志与 `auto_map.pcd`（`.gitignore` 忽略）。

---

## 快速上手

```bash
# 1. 初始化本机配置并编译（默认加载 config/fastdds_shm.xml 纯共享内存传输）
bash cli.sh init-config
bash cli.sh build

# 2. 运行全套回归验证（单元测试 + WebUI + 若已启动 SimMaster/真车则自动跑实机闭环校验）
bash cli.sh test --fast

# 2b. 直接运行核心包 colcon test（覆盖 123 项 C++ gtest + Python pytest：
#     chassis_comm[7] / frontend[9] / pnav_localization[27] / sentry_nav_core[80] + lidar_fusion / nav_terrain）
colcon test --packages-select chassis_comm frontend lidar_fusion pnav_localization sentry_nav_core nav_terrain \
  --executor sequential --return-code-on-test-failure --event-handlers console_direct+

# 3. 启动 5 标签页响应式 WebUI 指挥中心（默认端口 8080）
bash cli.sh run-web

# 4. 直接启动统一单进程 ROS 2 导航容器（真车或手动启动 SimMaster 后完全一致）
bash cli.sh run-nav
bash cli.sh run-replay logs/<会话>/bag        # MCAP 录包离线回放（自动过滤旧 /tf）

# 5. 从 CAD STEP / BLEND 重建先验低空地图与 2.5D 地形网格（支持自动补齐四周围挡与硬禁区分类）
~/.venvs/nav-terrain/bin/python tools/cad_map/cad_map_builder.py \
  --mesh /home/yang/Downloads/RMUC2027_V1.1.0.blend \
  --out maps/rmuc/RMUC2027_V1.1.0_terrain \
  --add-perimeter-walls
```

## 可视化评测报告

运行 `bash cli.sh test --fast` 后，自动生成并可在 WebUI「日志与报告」标签页直览：
- Phase 1 实车 RMUL 包低空匹配叠加图：`tests/reports/phase1_localization/rmul_real_bag_match_overlay.png`
- Phase 2 六大核心场景四件套报告：`tests/reports/phase2_sim/report.html`（含全局轨迹叠加、关键帧快照、误差/速度曲线与动态回放 GIF）
