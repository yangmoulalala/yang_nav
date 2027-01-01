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
   - **ZLIO 前端绝不做高度过滤**（完整保留赛场高空屋顶与围墙结构，防止车群遮挡退化），内置物理速度/跳变熔断（`>5.0 m/s` 或按帧间隔缩放的瞬时跳变 `>0.40 m`，参数由 `config/navigation.yaml` 的 `zlio_guard` 下发）触发安全冷重启恢复，单包畸形点云仅丢弃告警不瘫痪前端。
   - **`pnav_localization`（零 GTSAM/PCL 依赖，纯 Eigen3+nanoflann+OpenMP）**：仅在先验匹配与后台 `auto_map` 阶段做场内低空对称带通（RMUL 默认 `0.08~0.50 m`，RMUC 可设 `1.00 m`），采用杠杆臂归一化 Partial-Rank Huber 点到面 ICP；实车 RMUL 包验证内点率 **99%，RMSE 3.6 cm**。后台同时以 10s 原子落盘双份点云：`prior_low.pcd`（低空匹配图）与 `map_full.pcd`（含地面与 250mm 洞顶的完整 3D 图，供非官方自定义场地地形标注与一键平地地形生成）；关闭先验（纯建图/无先验直跑）时自动解除官方地图 ROI 与高程锚定限制。
3. **Always-Plan 全局 A\* + 50Hz 独立 C++20 Omni-MPPI（`sentry_nav_core`）**：
   - 连续状态流伺服追踪最新 `(goal_x, goal_y)`（允许 `(0, 0)`，到达 `<0.15 m` 零平移保持小陀螺，被撞离 `>0.25 m` 自动回位）。
   - 起点陷障沿双次 EDT Signed ESDF 梯度强制脱困、目标被占自动 BFS 代理贴近、敌车堵路自动换路（含 15% 代价迟滞防抖）。
   - **2-DOF / 3-DOF 双态 MPPI**：普通巡航 2-DOF `(vx, vy)` 零角速度不干扰小陀螺；过洞（`TUNNEL`）/ 上坡（`SLOPE`，不含台阶/飞坡/起伏区）自动切换 3-DOF `(vx, vy, wr)`，**`wr` 仅控制底盘旋转（导航永不控制云台 yaw）**，利用正方形底盘 90° 四向对称（最大对准转角 `≤45°`）提前路径前瞻、行进间平滑对齐。
   - **纯物理四步过洞 + 门控、乐观退出与超时回退换路**：`±0.45 m` 独立缩头触发框（`tunnel_duck_margin_m`）+ 沿路径前瞻 `≥0.75 m` 保证压低变形时间与边走边对齐 → 统一 `0.21 m` 障碍上限（250 mm 洞顶自动消失、真实洞壁留存）→ `3.0 m` 近场三维高度校验射线清除自动覆盖漂移先验墙 → 20 圆盘平齐边界足迹 ESDF 自动居中；门控 A 过洞暂停后台 ICP，整车轮廓离开缩头框 + `0.25 m` 迟滞持续确认（`≤0.25 s`）后乐观抬头；**单次连续折叠过洞超过 `15.0 s`（`passage.tunnel_timeout_s`）未通过时自动判定失败：若仍在洞内则保持压低倒退回洞外安全点（`TUNNEL_RETREAT`），完全脱离洞区后仅对该失败隧道连通分量施加临时软封禁（默认 `30.0 s` / 每格代价 `60.0`），立刻抬头并由 A\* 重新规划另一条替代路径**。
4. **C++20 极简串口通信（`chassis_comm` v2 + `rmpp_v1` 兼容）**：
   - 下行 `0xA3`（24B @ 50Hz 事件驱动随 `/cmd_vel` 透传）：`gimbal_nav` 云台系平移速度 `(vx, vy)` + **底盘旋转角速度 `wr`（不控制云台）** + 显式 `yaw_mode`（`0=FREE_SPIN, 1=NAV_WR, 2=TUNNEL_DUCK`）+ `(self_x, self_y)`；由 STM32H723 本地 1kHz 投影解算四轮，消除 120 RPM 小陀螺串口延迟螺旋漂移。
   - 上行 `0xA4`（默认 `v2`，17B @ 200Hz：`goal_valid` + `fold_state` + `yaw_enc` + `(goal_x, goal_y)`，真车 `rmpp` 与 SimMaster `tunnel_sentry` 一致；历史 15B `0xA4` 旧固件可按需在 `config/hardware.yaml` 切至 `rmpp_v1`）。
5. **5 标签页响应式 WebUI（PC + 手机）与非官方场地测试闭环**：
   - 总览「极简快速启动栏」（仅按运行方式 `匹配已有地图 / 自己建图 / 不建图直接运行` 与用户所选地图驱动，不区分仿真/真车、不硬编码场地，对应原子接口 `/api/v2/quick_launch`）、建图后一键「保存并去地形标注」及地形标注页「一键保存并导出地图」（`/api/terrain/save_and_export`）闭环；同时保留折叠高级面板（SVG 状态机拓扑 + 运行中同图无跳变热重载 `reload_map` + 参数预设 + 障碍高度/匹配高度/最高速度实时热调 + **分级实体先验障碍穿透清除开关 `allow_free_prior_ray_clear`**，绝不擦除悬崖、外边界与平地虚拟禁区）、定位与三色匹配叠加（灰/绿/红，无先验模式自动隐藏旧先验图并居中自适应）、地图保存到 `maps/custom/<名称>/` 与一键自动生成平地地形/半场 180° 自动对称拼接、**WebUI 地形标注编辑器**（支持导入含地面 `map_full.pcd` 标注原点与虚拟洞/坡/禁行区并原地导出同步 `prior_low.pcd`，自动去地面点并热重载）、配置编辑、日志/诊断 ZIP 打包、**MCAP 录包一键离线回放**（自动识别断电缺 `metadata.yaml` 的分段包并自动补索引）与可视化评测报告直览。

---

## 目录与配置规范

- `config/*.default.yaml`：受 Git 跟踪的默认配置模板（`hardware` / `navigation` / `system`）。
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

# 3. 启动 5 标签页响应式 WebUI 指挥中心（默认端口 8080）
bash cli.sh run-web

# 4. 直接启动统一单进程 ROS 2 导航容器（真车或手动启动 SimMaster 后完全一致）
bash cli.sh run-nav
bash cli.sh run-replay logs/<会话>/bag        # MCAP 录包离线回放（自动过滤旧 /tf）

# 5. 从 CAD STEP 重建先验低空地图与 2.5D 地形网格
~/.venvs/nav-terrain/bin/python tools/cad_map/cad_map_builder.py \
  --mesh maps/field_models/RMUL2027_3V3_V1.0.0.step \
  --out maps/cad_rmul
```

## 可视化评测报告

运行 `bash cli.sh test --fast` 后，自动生成并可在 WebUI「日志与报告」标签页直览：
- Phase 1 实车 RMUL 包低空匹配叠加图：`tests/reports/phase1_localization/rmul_real_bag_match_overlay.png`
- Phase 2 六大核心场景四件套报告：`tests/reports/phase2_sim/report.html`（含全局轨迹叠加、关键帧快照、误差/速度曲线与动态回放 GIF）
