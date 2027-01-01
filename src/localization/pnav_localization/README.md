# pnav_localization (v2)

零 GTSAM / 零 PCL 依赖的纯 C++20（`Eigen3 + nanoflann + OpenMP`）低空对称先验匹配与后台断电安全自动建图 ROS 2 零拷贝组件（`pnav_localization::LocalizerNode`）。

## 核心职责

1. **200 Hz 独立回调组高频 TF 与里程计发布**：
   - 订阅 ZLIO 前端的 `/frontend/odometry`（独立 `MutuallyExclusive` 回调组，绝不被 10 Hz 点云、后台 ICP 或状态定时器阻塞），成对发布同时间戳动态 TF `map → lio_odom → gimbal_nav` 与 `/localization/odometry`（含完整刚体杆臂速度换算 $v_{\text{body}} = R_{bs}(v_s + \omega_s \times r_{s\to b})$）。
   - 支持延迟 `/tf_static` 外参平滑重锚定、ZLIO 代次切换 4-DOF（yaw + 平移）无缝重锚定（启用先验地形时自动将 Z 锚回局部地面高程 + `body_height_m`，绝不将重置前失控高度或瞬态翻滚/俯仰倾角固化进 `map → lio_odom`）、以及仿真/回放时钟回退自动恢复。
2. **多高程逐点对称带通先验匹配（`LowBandMatcher` + `TerrainElevation`）**：
   - `TerrainElevation` 在加载 `terrain.bin` 时预计算 O(1) 局部高程带与地面掩码；`groundZAt` 仅从可通行格网查询（1.0 m 按分辨率自适应搜索半径），永不返回障碍物格网顶面高度。
   - 仅在匹配阶段对因果拼帧点云（`accum_window_s = 0.35 s`）执行与先验建图严格对称的**逐点局部高程带通**（`localBandAt(qx, qy)` + 地面剔除），同时支持多高程场地（RMUC 台阶/斜坡/高地）与全高天花板外点抑制。
   - 开局/手动全局粗搜 + 双分辨率 Huber 点到面 ICP 在后台异步线程运行（带 `match_gen_` / `epoch` / `instance_id` 防 ABA 校验）；多高程粗搜按候选位置局部地面高程自适应设置候选 Z；永不进入 `LOST` 冻死 TF，始终输出绿/黄/红置信度与三色 2D 叠加点供 WebUI 审核。
   - 局中 2 Hz 温和软拉回（`continuous_match_correction`）在开局匹配完成后生效，按 Partial-Rank 截断退化方向，同时对 XY、yaw 与地形高程参考 Z（单步限幅 `soft_max_z_step_m = 0.02 m`）平滑注入 `T_map_odom_`，准确贴合 RMUC 斜坡/台阶并消除累积垂直漂移；过洞（`/nav/pause_match_update == true`）期间自动暂停。
3. **独立可开关局中发散全局重定位（`MidMatchRelocalizer`）**：
   - 零 ROS 依赖的纯策略状态机，与 ZLIO、导航规划及 `continuous_match_correction` 完全解耦，由独立开关 `switches.mid_match_relocalization`（默认 `false`，支持 WebUI 实时开关并持久化）控制。
   - 关闭时零副作用、永不触发；开启后在局中发生 ZLIO 代次重置或持续红灯/零点发散（默认连续 ≥ 4 次且 ≥ 3.0 s，冷却 6.0 s，过洞暂停期间清零抑制）时，后台异步触发扩大半径（默认 4.0 m）360° 全局重定位，仅在 `GREEN` 置信度时应用（`LOCKED_RELOCALIZED`），非 `GREEN` 不污染当前位姿也不冻结 `last_match_`。
4. **运行即建图（双路 `AutoMapper`）**：
   - 后台以 5 cm 体素 + 3D 射线去动态残影持续维护两份点云，每 `auto_map_save_period_s`（默认 10 s）执行 `tmp → fsync → rename → dir fsync` 原子落盘至 `logs/<session>/auto_map/`：
     - `prior_low.pcd`：低空静态墙体点云（专供 ICP 匹配，剔除已确认地面）；
     - `map_full.pcd`：全高含地面与 250 mm 洞顶的完整 3D 点云（供自定义场地一键地形生成与 WebUI 地形标注）。

## ROS 接口与命令行工具

| 接口 | 方向 / 类型 | 说明 |
| --- | --- | --- |
| `/frontend/odometry` | 订阅 `FrontendOdometry` | 200 Hz ZLIO 高频预测（独立回调组） |
| `/frontend/frame` | 订阅 `FrontendFrame` | 10 Hz 去畸变后验帧与点云 |
| `/frontend/session` | 订阅 `FrontendSession` | 代次切换与前端故障监控 |
| `/nav/pause_match_update` | 订阅 `std_msgs/Bool` | 过洞期间暂停局中软拉回（门控 A） |
| `/localization/command_json` | 订阅 `std_msgs/String` | WebUI 热控（`reload_map` / `set_switches` / `set_quick_params` / `apply_pose` / `trigger_match` / `apply_candidate` / `reset_spawn` / `reset_zero` / `flush_auto_map` / `clear_auto_map`） |
| `/localization/odometry` | 发布 `nav_msgs/Odometry` | 200 Hz `map → gimbal_nav` 融合位姿与杆臂补偿速度 |
| `/localization/status_json` | 发布 `std_msgs/String` | 10 Hz 定位状态、开关状态（含 `mid_match_relocalization` 与触发计数）、匹配指标与三色叠图数据 |
| `/localization/trigger_match` | 服务 `std_srvs/Trigger` | 触发一次低空匹配 |

离线命令行匹配验证工具：
```bash
./install/pnav_localization/lib/pnav_localization/pnav_match_cli \
  <prior.pcd> <source.pcd> [hint_x hint_y hint_yaw_deg [match_z_max_m [hint_z_m]]]
```

## 构建与测试

```bash
colcon build --base-paths src --packages-select pnav_localization --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
colcon test --base-paths src --packages-select pnav_localization --executor sequential --return-code-on-test-failure
```
