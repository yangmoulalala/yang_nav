# pnav_localization (v2)

零 GTSAM / 零 PCL 依赖的纯 C++20（`Eigen3 + nanoflann + OpenMP`）低空对称先验匹配与后台断电安全自动建图 ROS 2 零拷贝组件（`pnav_localization::LocalizerNode`）。

## 核心职责

1. **200 Hz 独立回调组高频 TF 与里程计发布**：
   - 订阅 ZLIO 前端的 `/frontend/odometry`（独立 `MutuallyExclusive` 回调组，绝不被 10 Hz 点云、后台 ICP 或状态定时器阻塞），成对发布同时间戳动态 TF `map → lio_odom → gimbal_nav` 与 `/localization/odometry`（含完整刚体杆臂速度换算 $v_{\text{body}} = R_{bs}(v_s + \omega_s \times r_{s\to b})$）。
   - 支持延迟 `/tf_static` 外参平滑重锚定、ZLIO 代次切换 4-DOF（yaw + 平移）无缝重锚定（启用先验地形时自动将 Z 锚回局部地面高程 + `body_height_m`，绝不将重置前失控高度或瞬态翻滚/俯仰倾角固化进 `map → lio_odom`）、以及仿真/回放时钟回退自动恢复。
2. **多高程逐点对称带通先验匹配（`LowBandMatcher` + `TerrainElevation`）**：
   - `TerrainElevation` 在加载 `terrain.bin` 时预计算 O(1) 局部高程带与曲面地面掩码：`localBandAt` 对厚墙与外围挡（超出 0.35 m 滑动窗及边界外 0.40 m）自动通过多源 BFS 继承最近可通行地面高程；`isConfirmedFloorPoint` 对开阔地面/光滑斜坡与贴墙脚可通行格网分别使用可通行邻域包络剔除地面/坡面点（抑制墙脚与堡垒斜坡地面漏滤，同时在 `OBSTACLE`、`HARD_FORBIDDEN (9)` 及陡坎台阶处保持保守）；`groundZAt` 仅从可通行格网查询，永不返回障碍物或硬禁区顶面高度。
   - 仅在匹配阶段对因果拼帧点云（`accum_window_s = 0.35 s`）执行与先验建图严格对称的**逐点局部高程带通**（`localBandAt(qx, qy)` + 地面剔除），同时支持多高程场地（RMUC 台阶/斜坡/高地）与全高天花板外点抑制。
   - 开局/手动全局粗搜采用 **Spatial + Yaw NMS**（前 10 个相距 ≥ 0.70 m 或 ≥ 25° 的独立局部峰，OpenMP 限 2 线程不抢占 50 Hz MPPI）、双分辨率 Huber 点到面 ICP（Schur 消元将 Z 与水平 3×3 `(x, y, yaw)` Partial-Rank 退化检测解耦，并施加单种子置信域位移/航向限幅）、`inlier_count >= 35 && !degenerate_truncated` 绿灯门槛、以及尺度感知歧义检查与提示先验平局裁决；始终在最终置信度裁决后生成 `summary`。
   - 手动匹配尊重拖拽航向提示（带 `"yaw"` 时默认 `full_yaw_sweep=false`），`apply_pose` 缺省 `"yaw"` 时原子保留实时旋转航向，`pending_candidate_` 独立保存 `T_odom_body_ref` 绝不被 2 Hz 软拉回覆盖，且自动应用严格门控 `offset_from_hint_m <= search_radius_m + 0.60 m`。
   - 局中 2 Hz 温和软拉回（`continuous_match_correction`）在开局匹配完成后生效，按水平 Partial-Rank 截断退化方向，平滑注入 XY、yaw 与地形高程参考 Z（单步限幅 `soft_max_z_step_m = 0.02 m`，微小拉回 `< 0.05 m` 不递增 `map_epoch`）；过洞（`/nav/pause_match_update == true`）期间自动暂停。
3. **赛场故障可运行健康状态机与 `/localization/health`（决策 A1 + A2）**：
   - 25 Hz（及 `health_mode` / `map_epoch` 跳变时即时）发布 `/localization/health`（`LocalizationHealth`），独立区分 `lidar_age_s` 与 `imu_age_s`。
   - **决策 A2（开局不罢工）**：若开局匹配尚未 `GREEN`（超过 2.0 s 仍未锁定），发布 `MODE_STARTUP_UNLOC`（`locked=false, recommended_max_vel_mps=1.4`）放行下游按 `spawn_pose_self + LIO` 继续行进，后台每 2 s 重试直至确认锁定后平滑切入 `MODE_LOCKED`。
   - **决策 A1（雷达黑屏优雅降级）**：`lidar_age_s` 在 `(0.15, 1.5] s` 发布 `MODE_COASTING_IMU`（`1.2 m/s`），超过 `1.5 s` 发布 `MODE_LIDAR_BLACKOUT`（`0.8 m/s`）并持续转发 ZLIO 有界运动学航位推算；雷达恢复瞬间按黑屏时长自动武装 `MidMatchRelocalizer`（搜索半径 `clamp(1.5 + 1.2 * dur, 2.5, 5.5) m`）立即重定位。
4. **独立可开关局中发散全局重定位（`MidMatchRelocalizer`）**：
   - 零 ROS 依赖的纯策略状态机，由 `switches.mid_match_relocalization`（结构默认 `true`，可由配置与 WebUI 实时热切）控制；对 `offset > 0.50 m` 的局中大跳变实施 **2-of-2 时序一致性门控**（两帧经里程计递推一致于 `0.30 m / 12°`，或超高置信度单帧快速通道 `inlier >= 85%, rmse <= 4.5 cm, inliers >= 60, offset <= 3.0 m`），单帧弱 `YELLOW` 不会清除挂起的 `epoch_reset` / `blackout_return` 触发。
5. **运行即建图（双路 `AutoMapper`）**：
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
| `/localization/health` | 发布 `LocalizationHealth` | 25 Hz（及状态/代次跳变即时）定位健康模式、`map_epoch`、`lidar_age_s` 与推荐限速 |
| `/localization/status_json` | 发布 `std_msgs/String` | 10 Hz 定位状态、健康与 `lidar_age_s`/`imu_age_s`、开关状态、匹配指标与三色叠图数据 |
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
