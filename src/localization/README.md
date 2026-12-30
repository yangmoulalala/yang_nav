# 定位与建图

定位算法移植自上游 z-localization（东北大学 T-DT，ZLIO 前端 + 因子图后端，GPL-2.0-only），
并融合 navi_minco_bit 的双雷达标定思路，适配本机器人：**Livox MID-360（云台上）+
Unitree L2（云台上、朝后）**，可选单雷达或双雷达。仿真与真车各一个启动文件，融合、前端、后端完全共用。

```
MID-360 点云 ─┐
              ├─ lidar_fusion (message_filters 同步 + tf2 外参 + 逐点时间) ─ /lidar/points ─┐
L2 点云 ──────┘ (dual 时，副雷达断流 >0.5s 自动回退单主雷达)                                  ├─ zlio (component) ─ pnav_localizer (component)
MID-360 内置 IMU ───────────────────────────────────────────────────────────────────────────┘
```

外参**只存在 URDF 一处**（`sentry_description/urdf/sentry_robot.urdf`），融合节点与标定工具都经 tf2 读取。

## 包

| 包 | 来源 | 作用 |
| --- | --- | --- |
| `frontend` | 上游 | ZLIO 激光惯性里程计（`zlio_node`），输出观测与高频预测；组合启动关闭其 TF 发布 |
| `backend` | 上游（历史保留） | 旧版因子图后端，不再由 v2 主导航栈加载，仅保留供 `offline_mapping_optimizer` 与参数测试兼容 |
| `localization_interfaces` | 上游 | 前后端消息与重置服务 |
| `livox_ros_driver2` | 上游 | 真车 MID-360 驱动 |
| `lidar_fusion` | 新增 | 单/双雷达合并为一路带 `offset_time` 的 PointCloud2 |
| `lidar_calibration` | 新增，核心移植自 navi_minco_bit | L2 → MID-360 外参标定（PCL GICP） |
| `pnav_localization` | 自研 v2 | 场内低空对称先验匹配（`pnav_localizer`）与后台断电安全自动建图（`AutoMapper`，周期由 `config/navigation.yaml` 的 `matcher.auto_map_save_period_s` 控制） |
| `bringup` | 配置与标定 | `bringup.configuration` 参数合并工具、`config/{common,sim,real}/` 公共参数与双雷达标定入口 `calibration.launch.py`（旧版独立 `localization/sim/real.launch.py` 已移除，统一由 `nav_bringup/launch/navigation.launch.py` 启动） |

## 依赖与编译（Ubuntu 24.04 / ROS 2 Jazzy）

```bash
sudo apt install ros-jazzy-gtsam libpcl-dev ros-jazzy-pcl-ros ros-jazzy-pcl-conversions \
  ros-jazzy-tf2-eigen ros-jazzy-tf2-sensor-msgs ros-jazzy-message-filters ros-jazzy-sensor-msgs-py \
  ros-jazzy-joint-state-publisher ros-jazzy-ament-cmake-auto ros-jazzy-rosidl-default-generators \
  libnanoflann-dev libtbb-dev libopenmpi-dev libyaml-cpp-dev libapr1-dev
# Livox-SDK2：从 github.com/Livox-SDK/Livox-SDK2 源码编译安装（GCC 13 需 -DCMAKE_CXX_FLAGS='-include cstdint'）

```

工作区构建命令见[项目首页](../../README.md)。WSL 上检查 GPU 渲染和 DDS 缓冲区设置。

```bash
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA       # 让 gpu_lidar 用独显，写入 ~/.bashrc
# /etc/sysctl.d/60-ros2-dds.conf：net.core.rmem_max/wmem_max=67108864，rmem/wmem_default=8388608
```

## 统一启动入口（v2）

旧版独立定位入口 `bringup` 下的 `localization.launch.py` / `sim.launch.py` / `real.launch.py` 已清理，仿真与真车统一使用 `nav_bringup/launch/navigation.launch.py`（或 `cli.sh`）：

```bash
# 仿真（自动拉起 Gazebo 3D 物理世界 + lidar_fusion + zlio + pnav_localizer + sentry_nav_core）
bash cli.sh run-gazebo
# 或显式指定单/双雷达与场地：
ros2 launch nav_bringup navigation.launch.py mode:=gazebo launch_gazebo:=true gui:=true lidar:=single arena:=rmul

# 真车（robot_state_publisher + lidar_fusion + zlio + pnav_localizer + sentry_nav_core + chassis_comm）
bash cli.sh run-nav mode:=real
```

- 后台低空自动建图 `AutoMapper` 在运行期持续增量构建静态墙体点云，并按 `config/navigation.yaml` 的 `matcher.auto_map_save_period_s` 周期原子落盘至 `logs/<session>/auto_map/prior_low.pcd`。
- 前端与融合公共参数仍在 `bringup/config/common/` 维护；`config/sim/overrides.yaml` 仅保存 Gazebo 差异，详见[参数规则](#参数规则)。

### 单雷达操作

MID-360 的数据坐标系与 CAD 网格坐标系分别定义；`yaw_joint=0` 时数据系相对车体先 yaw 180°、再绕局部 X 轴 roll −15°（`Rz(π) · Rx(−π/12)`），不能单看 `mid360_joint` 的欧拉俯仰角判断侧装。单雷达转车补视野的仿真操作：

先保持静止等待初始化。视野结构不足时可通过仿真专用 `/sim/turret_yaw` 转动云台补充视野；普通 `/cmd_vel.angular.z` 与真车一样不驱动底盘旋转。
传感器专项回归 `tools/sim_tests` 显式关闭 MCU 接口并直接控制物理底盘，其原地旋转只用于定位算法测试。

单雷达与双雷达后端配置差异（共用 `config/single_lidar.yaml`）：

| 键 | 双雷达 | 单雷达 | 原因 |
| --- | --- | --- | --- |
| `common.scan_context.similarity_normalization` | `overlap` | `union` | 单侧视野下 `overlap` 让所有候选描述子距离为 0；`union` 用在双雷达会使恢复变差 |
| `tracking.source.max_frames` / `max_time` | 5 / 0.5 s | 15 / 1.5 s | 单帧在 0.4 m 体素下只剩约 90 点，不够 `min_correspondences: 80` |
| `registration.voxel_resolution` | 0.4 | 0.25（仅仿真） | 累积后 0.4 m 体素只剩约 136 点；代价是绑架后错误恢复更严重，见[已知问题](#已知问题) |

仿真与真车配置不同的地方（均为 yaml 取值）：

| 文件 / 键 | 仿真 | 真车 | 原因 |
| --- | --- | --- | --- |
| `frontend.yaml` `imu_acceleration_scale` | 1.0 | 9.81 | gz IMU 单位 m/s²（Livox 为 g） |
| `frontend.yaml` `initialization.minimum_directional_support` | 5 | 15 | 出生点补给区静止视野几何单一，15 时初始化报最弱方向支撑不足 |
| `frontend.yaml` `minimum_range` / `maximum_range` | 0.3 / 40 m | 0.5 / 100 m | 仿真场地小、无近距离噪声 |
| `lidar_fusion.yaml` `primary.*` / `secondary.*` 逐点时间 | 帧头时间 | 驱动时间字段 | gpu_lidar 一帧同一时刻渲染 |
| `backend*.yaml` `registration.convergence_translation` / `convergence_rotation_deg` | 0.02 m / 0.5° | 0.005 m / 0.1°（上游值） | 仿真中 5 mm / 0.1° 使配准常判未收敛、跟踪频繁 SUSPECT；真车未验证，保持上游 |
| `backend*.yaml` `registration.max_iterations` | 30 | 16 | 同上 |

LIO 里程计系为 `lio_odom`。真车与仿真统一使用 `map → lio_odom → gimbal_nav → yaw_link → 传感器`。
`gimbal_nav` 位于同轴旋转中心，采用云台的前/左/上方向，匹配下位机普通 X/Y 参考。
真实底盘 yaw 不可观测，真车不发布假的 `base_link` 或默认零关节状态；仿真的物理关节反馈也只供模拟器接口使用。
组合启动时前端 `output.publish_tf=false`，后端统一发布 map→lio_odom 和 lio_odom→配置的根帧，
同一时间戳、同一投影，保证重置时不会拼接不同代次。

真车 `sensor_frame ← body_frame` 为 `mid360_imu_link ← gimbal_nav` 的固定外参。
`gimbal_description.py` 从原 URDF 提取刚性云台子树，保留 MID-360、内置 IMU 和 L2 的安装外参；
`yaw_link` 是 CAD 轴向，不能直接当平面导航帧。`gimbal_yaw_offset` 默认为 0，仅在实测确认 MCU +X 与 CAD
云台零方向存在安装偏角后设置（rad，逆时针为正）；它不是云台相对底盘的关节角。
零偏角时，新外参与旧 yaw_joint=0 的外参完全相同，因此此修复不会凭空消除原先速度方向残差。
UWB 天线固定于底盘时，缺少关节反馈也无法用固定云台杆臂推算天线位置；当前真车 UWB 保持关闭。

## 真车配置核对

真车通过 `bash cli.sh run-nav mode:=real`（即 `nav_bringup/launch/navigation.launch.py mode:=real`）启动 `robot_state_publisher`、`lidar_fusion`、`zlio`、`pnav_localizer`、`sentry_nav_core` 与 `chassis_comm`（参数见 `config/hardware.yaml` 与 `config/navigation.yaml`）。

- MID-360：`livox_ros_driver2`，参数在 `bringup/config/real/livox_driver.yaml`（`xfer_format=0` PointCloud2，`frame_id: mid360_link`，无需别名 TF）。
  **雷达与主机 IP 统一在 `config/hardware.yaml` 修改**（`navigation.launch.py` 在 `mode:=real` 启动时自动以 `bringup/config/real/MID360_config.json` 为模板注入本机 IP，无需手改驱动包内 JSON）。
- L2：宇树 `unilidar_sdk2`（需另行安装）；`navigation.launch.py` 在 `lidar:=dual` 时发布 `l2_link → unilidar_lidar` 恒等静态 TF。
- IMU：MID-360 内置 IMU，`imu_acceleration_scale=9.81`，外参是 URDF 中 `mid360_imu_link` 的 Livox 出厂值。
- TF：启动 `robot_state_publisher`，根为 `gimbal_nav`，只发布可观测的固定云台子树；不启动默认零关节发布器。
- v2 匹配与自动建图后端：`pnav_localization`（参数由 `config/navigation.yaml` 统一管理，详见 [pnav_localization/README.md](pnav_localization/README.md)），不再使用旧版 `backend_node` 的 `SUSPECT/LOST` 冻结机制。

**以下取值未在真车验证（本机无硬件），上车先核对**，改启动参数或 yaml 即可，不用改代码：

| 位置 | 参数 / 键 | 当前值 | 核对方法 |
| --- | --- | --- | --- |
| `config/hardware.yaml` | `lidar.devices[0].host_ip` / `lidar_ip` | `192.168.10.50` / `192.168.10.145` | 按车上实际网段修改 |
| launch 参数 | `lidar`（`auto\|single\|dual`） | `auto`（读 `config/hardware.yaml`） | `ros2 topic list` 检查 `/livox/lidar` 与 `/livox/imu` |
| 云台参考 | `gimbal_yaw_offset` | 0（名义安装方向，非实测标定） | 核对 MCU +X/+Y 与雷达安装轴向；不要用关节零值替代 |
| `config/common/lidar_fusion.yaml` | `primary.time_field` / `primary.time_scale` / `primary.time_absolute` | `timestamp` / `1.0e-9` / `true` | `ros2 topic echo --once /livox/lidar --field fields`，看 `timestamp` 是绝对时间还是帧内偏移 |
| `config/common/lidar_fusion.yaml` | `secondary.time_field` / `secondary.time_scale` / `secondary.time_absolute` | `time` / `1.0` / `false` | 双雷达时核对 `/unilidar/cloud` 字段 |

逐点时间写错会让 ZLIO 去畸变出错甚至发散，务必确认。

## 参数规则

- `bringup/config/common/` 是完整系统调参的唯一完整来源；模块 `config/example.yaml` 只供独立运行与接口检查。
- `config/sim/overrides.yaml` 仅保留数据单位、逐点时间、采样与 UWB 场地差异；`config/real/` 保留硬件驱动配置，可用 `overrides.yaml` 添加明确的硬件差异。
- 单雷达共用 `config/single_lidar.yaml`，仿真额外使用同文件 `sim` 节的体素设置，不再维护成套 backend_single 副本。
- 启动按“common → 平台 → 单雷达共用 → 单雷达平台”合成临时完整 YAML，退出后删除临时文件。覆盖中的未知键直接报错。
- 运行 `python3 tools/check_bringup_params.py`，检查每种平台/雷达组合与模块 example 的键集合、允许差异、TF 归属，以及覆盖中没有重复的共用值。
- launch 仅负责时间、输入话题、地图目录和运行选择；传感器安装外参只在 URDF 维护。

## 双雷达外参标定

```bash
# 仿真：先启动 nav_bringup navigation.launch.py mode:=gazebo lidar:=dual（提供 TF 与 /odometry）
ros2 launch bringup calibration.launch.py platform:=sim
# 真车：驱动、URDF TF 与前端须已在运行（如 nav_bringup navigation.launch.py mode:=real lidar:=dual）
ros2 launch bringup calibration.launch.py platform:=real output_file:=/abs/lidar_extrinsic.yaml
```

| launch 参数 | 默认 | 说明 |
| --- | --- | --- |
| `platform` | `sim` | `sim` / `real`；选择 common 参数与平台标定差异，仿真时 `use_sim_time=true` |
| `output_file` | `/tmp/lidar_extrinsic.yaml` | 结果文件 |
| `primary_topic` / `secondary_topic` / `imu_topic` / `odometry_topic` | 空（取平台默认） | 仿真 `/lidar_mid360/points`、`/lidar_l2/points`、`/lidar_mid360/imu`、`/odometry`；真车 `/livox/lidar`、`/unilidar/cloud`、`/livox/imu`、`/odometry` |

标定入口只启动标定节点，不启动驱动、URDF 或前端：初值、点云帧变换与结果换算都要 TF，位姿多样性检查要 ZLIO `/odometry`。
参数、质量门与输出格式详见 [lidar_calibration/README.md](lidar_calibration/README.md)。

流程：同步帧对 → 体素降采样 → PCL GICP（初值取 URDF，`initial_guess_from_tf`）→ 质量门 → 多帧中值剔除 + 加权平均。
质量门：只收静止帧（IMU 角速度与里程计线速度都低于阈值）；每帧须与已接受帧相距 ≥0.3 m 或 ≥20°
（ZLIO `/odometry`，`require_distinct_poses`）；重叠区法向信息矩阵最小特征值 ≥0.09（几何退化检测）；点到面 RMSE ≤0.05 m。

采集方法：把车停到**墙角、台阶旁等结构丰富处**，换位置和朝向，每处静止 2 s 以上，收满 `frames`（真车 6、仿真 4，至少 3）。
只看得到地面的位置会被判为 `degenerate_geometry` 拒收，这是故意的：单位置标定曾得出平移错 0.72 m 但帧间高度一致的结果。

输出 `output_file`，含 L2→MID-360 变换和可直接填回 URDF 的 `l2_joint` origin。
仿真实测（2026-10-31，4 帧，`tools/sim_tests` 的 `calib` 模式）：平移误差约 1 cm（标准差 1.4 cm），旋转误差 < 1°。

## 已知问题

单侧雷达在低结构或对称场景可能出现初始化缓慢、错误恢复和航向偏差。先验定位的开机搜索以建图起点或 `startup_hint` 为中心。局中恢复需要启用 UWB 并得到新鲜位置，半径和允许偏差见对应平台配置。前端断流跨代次时，建图模式会隔离失去连续性的里程计。停车后可按后端的重置流程继续建图。

真车联调时核对雷达逐点时间、主机 IP、云台反馈和底盘串口。仿真和离线测试的输入及判据见[定位回归](../../tools/sim_tests/README.md)。

## 模块参考

前端初始化与参数见[前端](frontend/README.md)和[前端参数](frontend/docs/parameters.md)。v2 轻量低空匹配与自动建图见 [pnav_localization](pnav_localization/README.md)。历史因子图后端参考见[后端](backend/README.md)与[后端参数](backend/docs/parameters.md)。
