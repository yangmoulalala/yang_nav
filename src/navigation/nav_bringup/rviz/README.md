# RViz2 与 Foxglove 可视化布局（yang_nav v2）

> 日常调参与监控优先使用自带 5 标签页 WebUI（`bash cli.sh run-web`，默认 `http://localhost:8080`）。
> 当需要检查 3D 点云、TF 树或原始速度曲线时，可使用本目录的 `navigation.rviz` 或通过 Foxglove Bridge 连接。

## RViz2 快速启动

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/config/fastdds_shm.xml
rviz2 -d src/navigation/nav_bringup/rviz/navigation.rviz
```

### 默认展示话题（v2 零 Nav2 架构）

| 图层 | 话题 | 说明 |
| --- | --- | --- |
| 机器人模型 | `/robot_description` | 刚性 `gimbal_nav` 传感器子树 |
| 全局规划路径 | `/nav/path` | Always-Plan A*（5 Hz） |
| 局部控制轨迹 | `/nav/local_trajectory` | 50 Hz 独立 C++ Omni-MPPI 滚动预测轨迹 |
| 融合定位里程计 | `/localization/odometry` | 200 Hz `map → gimbal_nav` 位姿与速度 |
| 实时融合点云 | `/lidar/points` | `lidar_fusion` 融合输出（带逐点 `offset_time`） |
| 动态坐标树 | `/tf`、`/tf_static` | `map → lio_odom → gimbal_nav → mid360_link` |
| 交互式目标点 | `/goal_pose` | RViz2「2D Goal Pose」工具直接下发目标给 `sentry_nav_core` |

## Foxglove Bridge 服务

在主机上运行 `bash tools/install_foxglove_service.sh [port]` 安装/更新用户级 systemd 服务（已自动注入 `config/fastdds_shm.xml` 共享内存配置），允许客户端发布 `/goal_pose`、`/nav/command_json`、`/localization/command_json`。

v2 核心状态 JSON 与控制话题（可在 Foxglove Raw Messages / Plot 面板订阅）：

- 定位遥测：`/localization/status_json`（模式、内点率、RMSE、自动建图体素数）
- 导航遥测：`/nav/status_json`（状态机、通行模式、动态/静态障碍点、MPPI 耗时、最小净空）
- 底盘遥测：`/chassis/status_json`、`/chassis/yaw_mode`、`/chassis/big_yaw`、`/chassis/fold_state`
- 速度对比：`/cmd_vel` 与 `/localization/odometry.twist.twist`

> 注：`navigation.foxglove.json` 为早期 v1 布局模板，v2 环境下推荐直接在 WebUI 查看总览与三色低空匹配叠加图，或在 Foxglove 中订阅上述 v2 话题。
