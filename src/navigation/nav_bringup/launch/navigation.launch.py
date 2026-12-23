"""Unified single-process ROS 2 Jazzy launch for yang_nav v2 (zero Nav2, zero fake sim).

Supports two clean modes:
  - mode:=gazebo (default): connects directly to real Gazebo Harmonic 3D physics (`sentry_gazebo`).
    Optionally launches Gazebo itself (`launch_gazebo:=true`, `gui:=true|false`), runs `lidar_fusion`
    with Gazebo `sim/overrides.yaml` (`primary.time_field: ''` -> `/lidar/points` with `offset_time`),
    loads `zlio` with Gazebo IMU overrides (`imu_acceleration_scale: 1.0`, `/lidar_mid360/imu`),
    `pnav_localizer`, and `sentry_nav_core` in one `component_container_mt` (while `sentry_gazebo/chassis_sim`
    owns `/chassis/big_yaw` and `/sim/chassis_cmd_vel`).
  - mode:=real: launches `robot_state_publisher` via `gimbal_description.py` (providing rigid
    `gimbal_nav -> mid360_link -> mid360_imu_link`), `lidar_fusion` (`/livox/lidar -> /lidar/points`),
    and loads `zlio`, `pnav_localizer`, `sentry_nav_core`, and `chassis_comm` (STM32H723 USB-CDC).
"""
from datetime import datetime
import os
from pathlib import Path
import subprocess
import yaml

from ament_index_python.packages import get_package_share_directory
from bringup.configuration import parameter_files
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def _read_logging_defaults(workspace: Path) -> tuple[bool, int]:
    for name in ('system.yaml', 'system.default.yaml'):
        p = workspace / 'config' / name
        if p.is_file():
            try:
                cfg = yaml.safe_load(p.read_text(encoding='utf-8')) or {}
                log_cfg = cfg.get('logging') or {}
                auto_bag = bool(log_cfg.get('bag_auto_record', True))
                seg_s = max(5, int(round(float(log_cfg.get('bag_segment_duration_s', 10.0)))))
                return auto_bag, seg_s
            except Exception:
                pass
    return True, 10


def _read_arena_name(nav_cfg_path: str) -> str:
    p = Path(nav_cfg_path)
    if p.is_file():
        try:
            cfg = yaml.safe_load(p.read_text(encoding='utf-8')) or {}
            arena = cfg.get('arena') or {}
            pdir = str(arena.get('prior_map_dir', '')) + str(arena.get('name', ''))
            if 'rmuc' in pdir.lower():
                return 'rmuc'
        except Exception:
            pass
    return 'rmul'


def _build_launch(context):
    workspace = Path(__file__).resolve().parents[4]
    if not (workspace / 'config').is_dir():
        workspace = Path('/home/yang/yang_nav')

    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    # Backward compatibility if caller passes transport:=serial|sim
    transport_arg = LaunchConfiguration('transport').perform(context).strip().lower()
    if mode == 'auto':
        mode = 'real' if transport_arg == 'serial' else 'gazebo'

    is_gazebo = (mode == 'gazebo')
    lidar = LaunchConfiguration('lidar').perform(context).strip().lower() or 'single'
    launch_gazebo = LaunchConfiguration('launch_gazebo').perform(context).strip().lower() in ('1', 'true', 'yes')
    gui = LaunchConfiguration('gui').perform(context).strip().lower() in ('1', 'true', 'yes')
    nav_cfg = LaunchConfiguration('navigation_config').perform(context)
    hw_cfg = LaunchConfiguration('hardware_config').perform(context)
    session_dir = LaunchConfiguration('session_dir').perform(context)
    auto_record = LaunchConfiguration('auto_record').perform(context).strip().lower() in ('1', 'true', 'yes')
    default_locked_arg = LaunchConfiguration('default_control_locked').perform(context).strip().lower()
    default_locked = (default_locked_arg in ('1', 'true', 'yes')) if default_locked_arg != 'auto' else (not is_gazebo)
    use_sim_time = is_gazebo

    bringup_share = Path(get_package_share_directory('bringup'))
    platform_cfg_dir = str(bringup_share / 'config' / ('sim' if is_gazebo else 'real'))
    param_bundle = parameter_files(
        platform_cfg_dir,
        modules=('lidar_fusion', 'frontend'),
        lidar=lidar,
    )
    fusion_params = str(Path(param_bundle.name) / 'lidar_fusion.yaml')
    frontend_params = str(Path(param_bundle.name) / 'frontend.yaml')

    _, default_seg_s = _read_logging_defaults(workspace)
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _ctx: param_bundle.cleanup())
        ])),
    ]

    # 1. Gazebo 3D physics world (includes robot_state_publisher via gimbal_description.py + chassis_sim)
    if is_gazebo and launch_gazebo:
        gz_share = Path(get_package_share_directory('sentry_gazebo'))
        arena_arg = LaunchConfiguration('arena').perform(context).strip().lower() or _read_arena_name(nav_cfg)
        dyn_obs_arg = LaunchConfiguration('dynamic_obstacles').perform(context).strip().lower() or 'auto'
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_share / 'launch' / 'sim.launch.py')),
            launch_arguments={
                'gui': 'true' if gui else 'false',
                'arena': arena_arg,
                'dynamic_obstacles': dyn_obs_arg,
            }.items(),
        ))
    elif not is_gazebo:
        # Real robot: generate gimbal_nav -> mid360_link -> mid360_imu_link rigid URDF via gimbal_description.py (Fix P0-4!)
        desc_share = Path(get_package_share_directory('sentry_description'))
        urdf_path = desc_share / 'urdf' / 'sentry_robot.urdf'
        gen_script = desc_share.parents[1] / 'lib' / 'sentry_description' / 'gimbal_description.py'
        robot_description = subprocess.check_output(
            ['python3', str(gen_script), str(urdf_path), '--yaw-offset=0.0'], text=True
        )
        actions.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        ))

    # 2. lidar_fusion (bridges Gazebo /lidar_mid360/points or real /livox/lidar -> /lidar/points with offset_time)
    fusion_share = Path(get_package_share_directory('lidar_fusion'))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(fusion_share / 'launch' / 'merge.launch.py')),
        launch_arguments={
            'params_file': fusion_params,
            'use_sim_time': 'true' if use_sim_time else 'false',
            'dual': 'true' if lidar == 'dual' else 'false',
            'primary_topic': '/lidar_mid360/points' if is_gazebo else '/livox/lidar',
            'secondary_topic': '/lidar_l2/points' if is_gazebo else '/unilidar/cloud',
            'output_topic': '/lidar/points',
        }.items(),
    ))

    # 3. Single-process ROS 2 component container (pnav_localizer + sentry_nav_core + zlio [+ chassis_comm in real])
    imu_topic = '/lidar_mid360/imu' if is_gazebo else '/livox/imu'
    composable_nodes = [
        ComposableNode(
            package='pnav_localization',
            plugin='pnav_localization::LocalizerNode',
            name='pnav_localizer',
            parameters=[{
                'navigation_config': nav_cfg,
                'session_dir': session_dir,
                'use_sim_time': use_sim_time,
            }],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
        ComposableNode(
            package='sentry_nav_core',
            plugin='sentry_nav_core::NavNode',
            name='sentry_nav_core',
            parameters=[{
                'navigation_config': nav_cfg,
                'session_dir': session_dir,
                'default_control_locked': default_locked,
                'use_sim_time': use_sim_time,
            }],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
        ComposableNode(
            package='frontend',
            plugin='zlio::ros::OdometryNode',
            name='zlio',
            parameters=[frontend_params, {'use_sim_time': use_sim_time}],
            remappings=[('lidar', '/lidar/points'), ('imu', imu_topic)],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
    ]
    if not is_gazebo:
        # Real car STM32H723 USB-CDC driver (in Gazebo, sentry_gazebo/chassis_sim owns /chassis/*)
        composable_nodes.append(ComposableNode(
            package='chassis_comm',
            plugin='chassis_comm::ChassisCommNode',
            name='chassis_comm',
            parameters=[{
                'hardware_config': hw_cfg,
                'transport': 'serial',
                'use_sim_time': False,
            }],
            extra_arguments=[{'use_intra_process_comms': True}],
        ))

    actions.append(ComposableNodeContainer(
        name='pnav_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        output='screen',
        composable_node_descriptions=composable_nodes,
    ))

    # 4. Automatic power-safe 10s-segmented MCAP ros2 bag recording
    if auto_record:
        sim_flag = '--use-sim-time ' if use_sim_time else ''
        actions.append(ExecuteProcess(
            cmd=[
                'bash', '-lc',
                f'mkdir -p "{session_dir}" && exec ros2 bag record {sim_flag}-s mcap '
                f'--storage-preset-profile zstd_fast -d {default_seg_s} -o "{session_dir}/bag" '
                '/lidar/points /lidar_mid360/imu /livox/imu /localization/odometry '
                '/localization/status_json /nav/status_json /nav/path /cmd_vel '
                '/chassis/yaw_mode /chassis/big_yaw /chassis/fold_state /chassis/goal_valid /chassis/status_json /tf /tf_static',
            ],
            output='screen',
        ))

    return actions


def generate_launch_description():
    workspace = Path(__file__).resolve().parents[4]
    if not (workspace / 'config').is_dir():
        workspace = Path('/home/yang/yang_nav')

    default_auto_bag, _ = _read_logging_defaults(workspace)
    default_session = str(workspace / 'logs' / datetime.now().strftime('%Y%m%d_%H%M%S'))
    default_dds_profile = os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE') or str(workspace / 'config' / 'fastdds_shm.xml')

    env_actions = [
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') or 'SUBNET'),
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', default_dds_profile),
    ]
    if os.environ.get('ROS_LOCALHOST_ONLY') == '1':
        env_actions.append(SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '0'))

    return LaunchDescription([
        *env_actions,
        DeclareLaunchArgument('mode', default_value='auto', description='gazebo | real | auto'),
        DeclareLaunchArgument('transport', default_value='sim', description='sim | serial (used when mode=auto)'),
        DeclareLaunchArgument('launch_gazebo', default_value='true', description='Start sentry_gazebo in gazebo mode'),
        DeclareLaunchArgument('gui', default_value='true', description='Show Gazebo 3D GUI window'),
        DeclareLaunchArgument('arena', default_value='', description='rmul | rmuc (auto from navigation.yaml if empty)'),
        DeclareLaunchArgument('dynamic_obstacles', default_value='auto',
                              description='moving dynamic obstacles in Gazebo: auto (from sim.yaml) | true | false'),
        DeclareLaunchArgument('lidar', default_value='single', description='single | dual'),
        DeclareLaunchArgument('navigation_config', default_value=str(workspace / 'config' / 'navigation.yaml')),
        DeclareLaunchArgument('hardware_config', default_value=str(workspace / 'config' / 'hardware.yaml')),
        DeclareLaunchArgument('session_dir', default_value=default_session),
        DeclareLaunchArgument('default_control_locked', default_value='auto'),
        DeclareLaunchArgument('auto_record', default_value='true' if default_auto_bag else 'false'),
        OpaqueFunction(function=_build_launch),
    ])
