# yang_nav v2 — RoboMaster 哨兵自主导航重构栈

面向 RoboMaster 比赛实车（RMUL 12×8m / RMUC 28×15m）的高鲁棒、永不拒航、永不死锁单进程 ROS 2 Jazzy 导航架构。彻底移除 Nav2 黑盒链路，以统一自研 C++20 引擎、低空对称先验匹配、纯物理四步过洞与响应式 7 标签页 WebUI 指挥中心为核心。

> 完整需求与技术实施方案见 [docs/refactor_plan_v2.md](docs/refactor_plan_v2.md)，真实 STM32H723 USB CDC 串口联调协议清单见 [docs/mcu_protocol_todo.md](docs/mcu_protocol_todo.md)。

---

## 核心架构特性

1. **单进程零拷贝 ROS 2 Jazzy 容器（`nav_bringup`）**：
   - 将 `pnav_localizer`、`sentry_nav_core`、`chassis_comm` 与 `zlio` 全部装载进同一个 `component_container_mt`（启用 `use_intra_process_comms:=true`），通过 `config/fastdds_shm.xml` 强制纯共享内存（SHM）传输，零网络套接字隔离，根治赛场双网卡 DDS 断联并原生兼容 WSL2 `networkingMode=mirrored`。
2. **LIO 前端与匹配后端点云严格解耦**：
   - **ZLIO 前端绝不做高度过滤**（完整保留赛场高空屋顶与围墙结构，防止车群遮挡退化），新增物理速度/跳变熔断（`>5.0 m/s` 或 `>0.40 m`）触发自主热恢复。
   - **`pnav_localization`（零 GTSAM/PCL 依赖，纯 Eigen3+nanoflann+OpenMP）**：仅在先验匹配与后台 `auto_map` 阶段做场内低空对称带通（RMUL 默认 `0.08~0.50 m`，RMUC 可设 `1.00 m`），采用杠杆臂归一化 Partial-Rank Huber 点到面 ICP；实车 RMUL 包验证内点率 **99%，RMSE 3.6 cm**。
3. **Always-Plan 全局 A\* + 50Hz 独立 C++20 Omni-MPPI（`sentry_nav_core`）**：
   - 连续状态流伺服追踪最新 `(goal_x, goal_y)`（允许 `(0, 0)`，到达 `<0.15 m` 零平移保持小陀螺，被撞离 `>0.25 m` 自动回位）。
   - 起点陷障沿双次 EDT Signed ESDF 梯度强制脱困、目标被占自动 BFS 代理贴近、敌车堵路自动换路（含 15% 代价迟滞防抖）。
   - **2-DOF / 3-DOF 双态 MPPI**：普通巡航 2-DOF `(vx, vy)` 零角速度不干扰小陀螺；过洞（`TUNNEL`）/ 上坡（`SLOPE`，不含台阶/飞坡/起伏区）自动切换 3-DOF `(vx, vy, wr)`，**`wr` 仅控制底盘旋转（导航永不控制云台 yaw）**，利用正方形底盘 90° 四向对称（最大对准转角 `≤45°`）提前路径前瞻、行进间平滑对齐。
   - **纯物理四步过洞 + 门控、乐观退出与超时回退换路**：`±0.45 m` 独立缩头触发框（`tunnel_duck_margin_m`）+ 沿路径前瞻 `≥0.75 m` 保证压低变形时间与边走边对齐 → 统一 `0.21 m` 障碍上限（250 mm 洞顶自动消失、真实洞壁留存）→ `3.0 m` 近场三维高度校验射线清除自动覆盖漂移先验墙 → 20 圆盘平齐边界足迹 ESDF 自动居中；门控 A 过洞暂停后台 ICP，整车轮廓离开缩头框 + `0.25 m` 迟滞持续确认（`≤0.25 s`）后乐观抬头；**单次连续折叠过洞超过 `15.0 s`（`passage.tunnel_timeout_s`）未通过时自动判定失败：若仍在洞内则保持压低倒退回洞外安全点（`TUNNEL_RETREAT`），完全脱离洞区后仅对该失败隧道连通分量施加临时软封禁（默认 `30.0 s` / 每格代价 `60.0`），立刻抬头并由 A\* 重新规划另一条替代路径**。
4. **C++20 极简串口通信（`chassis_comm` v2）**：
   - 下行 `0xA3`（24B @ 100Hz）：`gimbal_nav` 云台系平移速度 `(vx, vy)` + **底盘旋转角速度 `wr`（不控制云台）** + 显式 `yaw_mode`（`0=FREE_SPIN, 1=NAV_WR, 2=TUNNEL_DUCK`）+ `(self_x, self_y)`；由 STM32H723 本地 1kHz 投影解算四轮，消除 120 RPM 小陀螺串口延迟螺旋漂移。
   - 上行 `0xA4`（17B @ 200Hz）：`goal_valid` + `fold_state`（5 态折叠反馈）+ `yaw_enc` + `(goal_x, goal_y)`。
5. **7 标签页响应式 WebUI（PC + 手机）**：
   - 概览与状态机拓扑（实时 SVG 状态机图 + 阻断定位）、定位与三色匹配叠加（灰/绿/红）、地图与半场 180° 自动对称拼接、**WebUI 地形标注编辑器**（保留并修复 250 mm 洞高阈值）、串口/udev 绑定与仿真一键回归、配置模板编辑、日志/诊断 ZIP 打包与四件套可视化评测报告直览。

---

## 目录与配置规范

- `config/*.default.yaml`：受 Git 跟踪的默认配置模板（`hardware` / `navigation` / `sim` / `system`）。
- `config/*.yaml`：本机实车配置（`.gitignore` 忽略），首次运行 `cli.sh` 自动从模板复制生成。
- `maps/cad_rmul/`：由 `tools/cad_map/cad_map_builder.py` 直接从 `RMUL2027_3V3_V1.0.0.step` 生成的低空先验点云与 `PNAVTRN2` 地形网格。
- `logs/`：按会话分目录的断电安全异步黑匣子日志与 `auto_map.pcd`（`.gitignore` 忽略）。

---

## 快速上手

```bash
# 1. 初始化本机配置并编译（默认加载 config/fastdds_shm.xml 纯共享内存传输）
bash cli.sh init-config
bash cli.sh build

# 2. 运行全套回归验证（单元测试 + 6 场景闭环仿真 + 实车包低空定位 + WebUI + 单进程容器）
bash cli.sh test --fast
bash cli.sh test --full

# 3. 启动 7 标签页响应式 WebUI 指挥中心（默认端口 8080）
bash cli.sh run-web

# 4. 直接启动单进程 ROS 2 导航容器（sim 模式或 real 串口模式）
bash cli.sh run-nav transport:=sim
bash cli.sh run-nav transport:=serial

# 5. 从 CAD STEP 重建先验低空地图与 2.5D 地形网格
~/.venvs/nav-terrain/bin/python tools/cad_map/cad_map_builder.py \
  --mesh maps/field_models/RMUL2027_3V3_V1.0.0.step \
  --out maps/cad_rmul
```

## 可视化评测报告

运行 `bash cli.sh test --fast` 后，自动生成并可在 WebUI「测试报告」标签页直览：
- Phase 1 实车 RMUL 包低空匹配叠加图：`tests/reports/phase1_localization/rmul_real_bag_match_overlay.png`
- Phase 2 六大核心场景四件套报告：`tests/reports/phase2_sim/report.html`（含全局轨迹叠加、关键帧快照、误差/速度曲线与动态回放 GIF）
