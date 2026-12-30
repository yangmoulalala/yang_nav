# sentry_gazebo

Gazebo Harmonic 的 RMUL / RMUC 场地与车辆数据源。真车和仿真共用机器人 URDF、`gimbal_nav` 定位参考以及统一控制契约（云台系 XY 平移 + 底盘专属旋转角速度 `wr`，导航不控制云台 yaw），平台之间仅保留传感器数据格式、采样和场地参数差异。

## 启动

```bash
# 一键启动 Gazebo + 统一单进程导航栈（推荐）：
bash cli.sh run-gazebo arena:=rmuc

# 或仅单独启动 Gazebo 物理仿真与键盘遥控：
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch sentry_gazebo sim.launch.py arena:=rmuc   # 终端 1；gui:=true 打开 GUI
ros2 run sentry_gazebo teleop                        # 终端 2
```

导航与先验定位参数统一在 `config/navigation.yaml` 中配置；外参改变后需重新生成仿真地图，旧地图和录包不会被自动覆盖。

| 参数 | 默认 | 用途 |
| --- | --- | --- |
| `arena` | `rmul` | `rmul`（RMUL 3v3）/ `rmuc`（RMUC 28×16m）/ `custom_room`（10×8m 非对称陌生房间） |
| `gui` / `rviz` | `false` | Gazebo / RViz 窗口 |
| `team` | 空 | `red` / `blue`，空使用场地默认出生方（`custom_room` 忽略） |
| `uwb` | `true` | 仅 RMUC 发布裁判系统 UWB |
| `gimbal_yaw_offset` | `0.0` | 与真车相同的 MCU +X 安装偏角，rad；不是关节角 |
| `chassis` | `true` | MCU 速度接口（同时读取 `config/sim.yaml` 的 `chassis_sim.free_spin_radps` 与 `fold_duration_s`）；仅传感器专项回归用 `false` 并直接控制物理底盘 |
| `dynamic_obstacles` | `auto` | Gazebo 动态巡逻障碍物：`auto`（读取 `config/sim.yaml`，默认开启） / `true` / `false` |
| `sim_config` | 空 | 可选 `config/sim.yaml` 路径，覆盖动态障碍物与 `chassis_sim` 参数 |
| `generated_dir` | `$SENTRY_GAZEBO_GEN` 或 `/tmp/sentry_gazebo_generated` | 自动生成的 world 和资源环境 |

## 速度、底盘旋转与云台

`/cmd_vel` 与真车 `chassis_comm` v2 接口语义一致：
- `linear.x/y` 为 **`gimbal_nav` 云台系**前/左平移速度（m/s），由 `chassis_sim` 以 100 Hz 结合实测 `yaw_joint` 编码器角实时投影到物理底盘方向；
- `angular.z` 为 **底盘（`base_link`）旋转角速度 `wr`**（rad/s，CCW 为正），仅在 `/chassis/yaw_mode` 为 `1 (NAV_WR)` 或 `2 (TUNNEL_DUCK)` 时驱动底盘旋转（`yaw_mode == 0` 时若配置了 `free_spin_radps` 参数则模拟底盘自由小陀螺，否则为 `0`）；
- **导航永远不控制云台旋转**：`chassis_sim` 通过私有 `/sim/chassis_cmd_vel` 驱动 Gazebo 内置 `MecanumDrive`，含 0.3 s 指令看门狗、0.1 s 关节反馈超时保护以及 `/chassis/pause_tx` 急停制动。

云台使用 Gazebo 内置 `JointPositionController` 独立驱动。仅供仿真的控制入口：

```bash
# 云台相对底盘 +1 rad，绕竖直 +Z 逆时针；普通导航不会发布此话题
ros2 topic pub --once /sim/turret_yaw std_msgs/msg/Float64 '{data: 1.0}'
```

键盘 `w/s/a/d` 前后左右平移，`q/e` 转动云台，空格停车，`+/-` 调速，`x` 退出。仿真遥控的初始平移速度为 1.0 m/s，可用 `--ros-args -p linear_speed:=0.25` 指定低速启动。

`/chassis/big_yaw` 为约 200 Hz 的 Float32 实测仿真关节角（含 `gimbal_yaw_offset`，rad，范围 `[-π, π)`，仿真约定 CCW +Z）；`/chassis/fold_state` 为约 200 Hz 的 UInt8 仿真折叠五态反馈（`0=UNFOLDED / 1=FOLDING / 2=FOLDED / 3=UNFOLDING / 4=FAULT`，默认折叠过渡时间 `fold_duration_s:=0.35` s，可通过 `config/sim.yaml` 配置，并支持发布 `/sim/inject_fold_fault` `std_msgs/Bool` 注入/清除折叠故障用于闭环验证；超时与折叠进度优先使用 ROS `/clock` 仿真时钟，免疫低 RTF 与仿真暂停）；`/chassis/big_yaw_online` 为 reliable + transient local 在线状态。由于 `sentry_robot.urdf` 不含物理折臂关节，过洞高度压低在仿真中通过 `fold_state` 握手状态机进行逻辑建模。失联时停止角度与折叠态发布，不补零、不重复旧值。仿真角度约定不构成对实物 MCU 零位与正方向的标定。

## 定位与传感器

ROS 的 TF 链与真车一致：

```text
map → lio_odom → gimbal_nav → yaw_link → mid360_link → mid360_imu_link
                                    └→ l2_link
```

`robot_state_publisher` 调用共用 `gimbal_description.py` 生成刚性云台子树。定位只用雷达/IMU，不接收底盘真值或默认零关节构造的底盘 TF。物理关节状态 `/sim/joint_states` 仅供模拟器接口及测试使用，不进入定位。

安装位姿只维护于 `sentry_description/urdf/sentry_robot.urdf`。MID-360 数据轴为名义 yaw 180°、roll −15°；内置 IMU 也使用 URDF 中 `(0.011, 0.02329, -0.04412)` m 的真实杆臂。Gazebo IMU 单位是 m/s²，所以平台差异仅把加速度倍率设为 1，真车为 9.81。

| 传感器 | MID-360 | Unitree L2 |
| --- | --- | --- |
| Gazebo 类型 | `gpu_lidar` | `gpu_lidar` |
| 水平 / 垂直采样 | 720 × 40 | 160 × 40 |
| 仰角 | −7° … +52° | −48° … +48° |
| 量程 | 0.1–40 m | 0.05–30 m |
| 点云 / IMU | 10 / 200 Hz | 10 / 200 Hz |
| 点云话题 | `/lidar_mid360/points` | `/lidar_l2/points` |
| IMU 话题 | `/lidar_mid360/imu` | `/lidar_l2/imu` |

Gazebo 使用作用域传感器 frame 名；launch 为它们发布到对应数据坐标系的恒等别名，MID-360 的 IMU 别名父帧为 `mid360_imu_link`。雷达点云是均匀光栅，未命中的射线可能含 inf，不能等同于真机逐点时序。IMU 陀螺噪声标准差 0.002 rad/s，加速度噪声 0.02 m/s²。车体视觉通过 visibility mask 从雷达回波排除。

## 动态障碍物（往返巡逻敌车）

默认开启（`dynamic_obstacles:=auto`，读取 `config/sim.yaml` 中的 `dynamic_obstacles.enabled: true`）。`sdf_builder.py` 会按场地在平坦通道中生成带实体碰撞盒与 `gpu_lidar` 可见外观的敌车模型（RMUL 默认 3 台、RMUC 默认 4 台，尺寸 `0.48×0.48×0.42m`），由 `dynamic_obstacles_sim` 节点通过 Gazebo `VelocityControl` + `PosePublisher` 闭环往返巡逻；哨兵完全通过真实 3D 激光点云实时感知并避让，不泄露任何真值给定位/导航。

运行时可通过话题热控或诊断：

```bash
# 暂停 / 恢复 / 调速（无需重启 Gazebo）
ros2 topic pub --once /sim/dynamic_obstacles/command_json std_msgs/msg/String '{data: "{\"action\":\"pause\"}"}'
ros2 topic pub --once /sim/dynamic_obstacles/command_json std_msgs/msg/String '{data: "{\"action\":\"resume\"}"}'
ros2 topic pub --once /sim/dynamic_obstacles/command_json std_msgs/msg/String '{data: "{\"action\":\"set_speed_scale\",\"scale\":1.5}"}'

# 查看障碍物实时位姿诊断（仅 /sim/*，不进入导航）
ros2 topic echo /sim/dynamic_obstacles_json
```

关闭动态障碍物时传入 `dynamic_obstacles:=false`（或在 `config/sim.yaml` 将 `dynamic_obstacles.enabled` 设为 `false`）。

## 物理模型与 UWB

四个全向轮采用 URDF 位置和轴向，Gazebo 内置 MecanumDrive 通过轮地接触驱动。轮子使用球形碰撞和单向摩擦，底盘使用简化盒体，云台使用受控旋转关节，视觉保留 CAD 网格。轮子有垂直弹簧阻尼，避免四轮刚性接触使单个对角方向失去牵引。这些近似不代表真车速度响应已标定。

RMUC 的 `/uwb_pose` 模拟裁判系统 0x0203，1 Hz、约 0.2 s 延迟，带白噪声、慢变偏差、离群值和丢包；`/uwb_pose/team` 发布己方颜色。场地坐标为 `x_ref=14-x_world`、`y_ref=8-y_world`。天线杆臂按 `gimbal_nav` 旋转，独立云台转动时也保持一致。模型真值只在模拟器内部使用，不桥接为 ROS 定位输入。真车 UWB 仍按其原有未标定状态关闭。

## 检查

```bash
python3 tools/check_bringup_params.py
ros2 topic hz /lidar_mid360/points
ros2 topic hz /chassis/big_yaw
ros2 run tf2_ros tf2_echo map gimbal_nav  # 需运行定位
bash cli.sh test --fast
```

WSL 有多块显卡时，非交互 shell 显式设置 `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA`，可用 `glxinfo -B` 检查渲染器。软件渲染会降低实时率与传感器频率。不要在同一 ROS domain/Gazebo partition 启动重复实例；通过原启动终端或其进程组停止旧实例。

源码职责：`arena_spec.py` 管场地、采样与动态障碍物预设，`sdf_builder.py` 生成物理场景与动态障碍物模型，`prepare_world.py` 管生成资源，`chassis_sim.py` 模拟 MCU 普通接口，`dynamic_obstacles_sim.py` 闭环驱动动态障碍物巡逻，`uwb_sim.py` 模拟裁判系统，`bridge.yaml` 维护 Gazebo/ROS 接线。共用定位参数见 `bringup/config/common/`，平台差异见 `bringup/config/sim/`。
