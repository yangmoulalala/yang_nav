"""Unified single-process ROS 2 Jazzy launch for yang_nav v2 (zero Nav2, zero fake sim).

Supports three clean modes:
  - mode:=gazebo (default): connects directly to real Gazebo Harmonic 3D physics (`sentry_gazebo`).
    Optionally launches Gazebo itself (`launch_gazebo:=true`, `gui:=true|false`,
    `arena:=rmul|rmuc|custom_room`), runs `lidar_fusion` with Gazebo `sim/overrides.yaml`,
    loads `zlio`, `pnav_localizer`, and `sentry_nav_core` in one `component_container_mt`
    (while `sentry_gazebo/chassis_sim` owns `/chassis/*`).
  - mode:=real: launches `livox_ros_driver2` (`launch_lidar:=true`, IPs synced from
    `config/hardware.yaml`), `robot_state_publisher` via `gimbal_description.py`,
    `lidar_fusion` (`/livox/lidar -> /lidar/points`), and loads `zlio`, `pnav_localizer`,
    `sentry_nav_core`, and `chassis_comm` (STM32H723 USB-CDC).
  - mode:=replay: offline MCAP bag playback (`bag:=<dir>`, `replay_rate:=1.0`) feeding ONLY raw
    sensor & chassis feedback topics into `zlio`, `pnav_localizer`, and `sentry_nav_core` with
    `use_sim_time:=true` (filtering out stale `/tf`, `/localization/*`, `/nav/*`, `/cmd_vel`).
"""
from datetime import datetime
import json
import os
from pathlib import Path
import shlex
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
    TimerAction,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def _find_workspace() -> Path:
    here = Path(__file__).resolve()
    for p in here.parents:
        if (p / 'config').is_dir() and (p / 'src').is_dir():
            return p
    return Path.cwd()


def _read_yaml_dict(path_str: str) -> dict:
    p = Path(path_str)
    if p.is_file():
        try:
            return yaml.safe_load(p.read_text(encoding='utf-8')) or {}
        except Exception:
            pass
    return {}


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
            if 'custom' in pdir.lower():
                return 'custom_room'
        except Exception:
            pass
    return 'rmul'


def _prepare_mid360_config_json(bringup_share: Path, hw_cfg_path: str, out_dir: Path) -> str:
    """Materialize MID360_config.json with host_ip/lidar_ip synced from config/hardware.yaml."""
    tpl_path = bringup_share / 'config' / 'real' / 'MID360_config.json'
    cfg = json.loads(tpl_path.read_text(encoding='utf-8'))
    hw_p = Path(hw_cfg_path)
    if hw_p.is_file():
        try:
            hw = yaml.safe_load(hw_p.read_text(encoding='utf-8')) or {}
            devs = (hw.get('lidar') or {}).get('devices') or []
            for dev in devs:
                if not isinstance(dev, dict):
                    continue
                if str(dev.get('name', '')).strip().lower() == 'mid360':
                    host_ip = str(dev.get('host_ip', '')).strip()
                    lidar_ip = str(dev.get('lidar_ip', '')).strip()
                    if host_ip:
                        net = cfg.setdefault('MID360', {}).setdefault('host_net_info', {})
                        for key in ('cmd_data_ip', 'push_msg_ip', 'point_data_ip', 'imu_data_ip'):
                            net[key] = host_ip
                    if lidar_ip:
                        lcfgs = cfg.setdefault('lidar_configs', [])
                        if lcfgs and isinstance(lcfgs[0], dict):
                            lcfgs[0]['ip'] = lidar_ip
                    break
        except Exception:
            pass
    out_path = out_dir / 'MID360_config.json'
    out_path.write_text(json.dumps(cfg, indent=2), encoding='utf-8')
    return str(out_path)


_MCAP_MAGIC = b'\x89MCAP0\r\n'


def _is_sealed_mcap(path: Path) -> bool:
    """Return True iff path is a complete sealed MCAP file (starts and ends with 8-byte MCAP magic)."""
    try:
        sz = path.stat().st_size
        if sz < 16:
            return False
        with path.open('rb') as fh:
            if fh.read(8) != _MCAP_MAGIC:
                return False
            fh.seek(-8, os.SEEK_END)
            return fh.read(8) == _MCAP_MAGIC
    except OSError:
        return False


def _reindex_mcap_bag_if_needed(bag_dir: Path) -> bool:
    """Recover power-cut MCAP bags: quarantine unsealed trailing *.mcap and rebuild metadata.yaml."""
    if (bag_dir / 'metadata.yaml').is_file():
        return True
    mcaps = sorted(bag_dir.glob('*.mcap'))
    if not mcaps:
        return False
    sealed = [p for p in mcaps if _is_sealed_mcap(p)]
    if not sealed:
        return False
    # Quarantine empty/unsealed trailing segments from SIGKILL/power-cut so ros2 bag reindex succeeds cleanly.
    for p in mcaps:
        if p not in sealed:
            try:
                p.rename(p.with_suffix('.mcap.incomplete'))
            except OSError:
                pass
    try:
        subprocess.run(
            ['ros2', 'bag', 'reindex', '-s', 'mcap', str(bag_dir)],
            check=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=60,
        )
    except Exception as exc:
        raise RuntimeError(
            f'Power-cut MCAP bag under {bag_dir} is missing metadata.yaml and auto-reindex failed: {exc}'
        ) from exc
    return (bag_dir / 'metadata.yaml').is_file()


def _resolve_replay_bag(raw_bag: str, workspace: Path) -> tuple[Path, set[str]]:
    """Resolve bag directory (accepts either <session> or <session>/bag), auto-reindexing power-cut MCAP bags."""
    if not raw_bag:
        raise RuntimeError('mode:=replay requires bag:=<bag_or_session_dir>')
    p = Path(raw_bag).expanduser()
    if not p.is_absolute():
        p = (workspace / p).resolve()
    if (p / 'bag' / 'metadata.yaml').is_file() or (
        (p / 'bag').is_dir() and any((p / 'bag').glob('*.mcap'))
    ):
        p = p / 'bag'
    _reindex_mcap_bag_if_needed(p)
    meta_path = p / 'metadata.yaml'
    if not meta_path.is_file():
        raise RuntimeError(f'Replay bag metadata.yaml not found under: {p}')
    meta = yaml.safe_load(meta_path.read_text(encoding='utf-8')) or {}
    bag_info = meta.get('rosbag2_bagfile_information') or {}
    topics: set[str] = set()
    for entry in (bag_info.get('topics_with_message_count') or []):
        tmeta = entry.get('topic_metadata') if isinstance(entry, dict) else None
        cnt = int(entry.get('message_count', 0)) if isinstance(entry, dict) else 0
        if isinstance(tmeta, dict) and tmeta.get('name') and cnt > 0:
            topics.add(str(tmeta['name']))
    return p, topics


def _build_launch(context):
    workspace = _find_workspace()

    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    # Backward compatibility if caller passes transport:=serial|sim
    transport_arg = LaunchConfiguration('transport').perform(context).strip().lower()
    if mode == 'auto':
        mode = 'real' if transport_arg == 'serial' else 'gazebo'

    if mode not in ('gazebo', 'real', 'replay'):
        raise RuntimeError(f'Unsupported mode={mode!r} (expected gazebo | real | replay)')

    is_gazebo = (mode == 'gazebo')
    is_replay = (mode == 'replay')
    is_real = (mode == 'real')
    nav_cfg = LaunchConfiguration('navigation_config').perform(context)
    hw_cfg = LaunchConfiguration('hardware_config').perform(context)
    nav_dict = _read_yaml_dict(nav_cfg)
    hw_dict = _read_yaml_dict(hw_cfg)

    lidar_arg = LaunchConfiguration('lidar').perform(context).strip().lower()
    if lidar_arg in ('', 'auto'):
        lidar = str((hw_dict.get('lidar') or {}).get('mode', 'single')).strip().lower()
        if lidar not in ('single', 'dual'):
            lidar = 'single'
    else:
        lidar = lidar_arg
    lidar_min_range = None
    try:
        raw_min_r = (hw_dict.get('lidar') or {}).get('min_range_m')
        if raw_min_r is not None:
            val = float(raw_min_r)
            if 0.2 <= val <= 0.5:
                lidar_min_range = val
    except (TypeError, ValueError):
        pass

    zlio_guard_params: dict[str, float] = {}
    guard_cfg = nav_dict.get('zlio_guard') or {}
    if isinstance(guard_cfg, dict):
        for yaml_key, param_key in (
            ('max_valid_speed_mps', 'guard.max_valid_speed_mps'),
            ('max_single_step_jump_m', 'guard.max_single_step_jump_m'),
        ):
            if yaml_key in guard_cfg:
                try:
                    val = float(guard_cfg[yaml_key])
                    if val > 0.0:
                        zlio_guard_params[param_key] = val
                except (TypeError, ValueError):
                    pass

    launch_gazebo = LaunchConfiguration('launch_gazebo').perform(context).strip().lower() in ('1', 'true', 'yes')
    launch_lidar = LaunchConfiguration('launch_lidar').perform(context).strip().lower() in ('1', 'true', 'yes')
    gui = LaunchConfiguration('gui').perform(context).strip().lower() in ('1', 'true', 'yes')
    session_dir = LaunchConfiguration('session_dir').perform(context)
    auto_record_raw = LaunchConfiguration('auto_record').perform(context).strip().lower()
    if auto_record_raw == 'auto':
        default_auto_bag, _ = _read_logging_defaults(workspace)
        auto_record = False if is_replay else default_auto_bag
    else:
        auto_record = auto_record_raw in ('1', 'true', 'yes')
    default_locked_arg = LaunchConfiguration('default_control_locked').perform(context).strip().lower()
    default_locked = (default_locked_arg in ('1', 'true', 'yes')) if default_locked_arg != 'auto' else is_real
    use_sim_time = is_gazebo or is_replay

    replay_bag_path: Path | None = None
    replay_topics: set[str] = set()
    replay_is_sim_bag = False
    replay_need_fusion = False
    replay_primary_topic = '/livox/lidar'
    if is_replay:
        replay_bag_path, replay_topics = _resolve_replay_bag(
            LaunchConfiguration('bag').perform(context).strip(), workspace
        )
        # Auto-detect whether bag originated from Gazebo (m/s^2 IMU) or real MID-360 (g IMU)
        replay_is_sim_bag = ('/lidar_mid360/imu' in replay_topics) and ('/livox/imu' not in replay_topics)
        if '/lidar/points' in replay_topics:
            replay_need_fusion = False
        elif '/livox/lidar' in replay_topics:
            replay_need_fusion = True
            replay_primary_topic = '/livox/lidar'
        elif '/lidar_mid360/points' in replay_topics:
            replay_need_fusion = True
            replay_primary_topic = '/lidar_mid360/points'
        else:
            raise RuntimeError(
                f'Replay bag {replay_bag_path} has no LiDAR cloud (/lidar/points, /livox/lidar, or /lidar_mid360/points)'
            )

    bringup_share = Path(get_package_share_directory('bringup'))
    use_sim_profile = is_gazebo or (is_replay and replay_is_sim_bag)
    platform_cfg_dir = str(bringup_share / 'config' / ('sim' if use_sim_profile else 'real'))
    param_bundle = parameter_files(
        platform_cfg_dir,
        modules=('lidar_fusion', 'frontend'),
        lidar=lidar,
        lidar_min_range=lidar_min_range,
    )
    fusion_params = str(Path(param_bundle.name) / 'lidar_fusion.yaml')
    frontend_params = str(Path(param_bundle.name) / 'frontend.yaml')

    _, default_seg_s = _read_logging_defaults(workspace)
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _ctx: param_bundle.cleanup())
        ])),
    ]

    # 1. Environment & robot rigid sensor TF tree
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
    elif is_real or is_replay:
        # Real robot & bag replay: publish rigid gimbal_nav -> mid360_link -> mid360_imu_link via gimbal_description.py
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
            parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
        ))
        if is_real and launch_lidar:
            mid360_json = _prepare_mid360_config_json(bringup_share, hw_cfg, Path(param_bundle.name))
            livox_yaml = str(bringup_share / 'config' / 'real' / 'livox_driver.yaml')
            actions.append(Node(
                package='livox_ros_driver2',
                executable='livox_ros_driver2_node',
                name='livox_lidar_publisher',
                output='screen',
                parameters=[livox_yaml, {'user_config_path': mid360_json}],
            ))
            if lidar == 'dual':
                actions.append(Node(
                    package='tf2_ros',
                    executable='static_transform_publisher',
                    name='alias_l2',
                    arguments=['--frame-id', 'l2_link', '--child-frame-id', 'unilidar_lidar'],
                ))
        if is_replay and replay_is_sim_bag:
            # Scoped Gazebo frame aliases in case replayed sim bag carries gz sensor frame_ids
            for alias_name, parent_f, child_f in (
                ('alias_mid360_lidar', 'mid360_link', 'sentry/mid360_link/mid360_lidar'),
                ('alias_mid360_imu', 'mid360_imu_link', 'sentry/mid360_link/mid360_imu'),
            ):
                actions.append(Node(
                    package='tf2_ros',
                    executable='static_transform_publisher',
                    name=alias_name,
                    arguments=['--frame-id', parent_f, '--child-frame-id', child_f],
                    parameters=[{'use_sim_time': True}],
                ))

    # 2. lidar_fusion (skipped in replay when bag already contains fused /lidar/points with offset_time)
    if is_gazebo or is_real or (is_replay and replay_need_fusion):
        fusion_share = Path(get_package_share_directory('lidar_fusion'))
        primary_topic = '/lidar_mid360/points' if is_gazebo else (replay_primary_topic if is_replay else '/livox/lidar')
        secondary_topic = '/lidar_l2/points' if is_gazebo else '/unilidar/cloud'
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(fusion_share / 'launch' / 'merge.launch.py')),
            launch_arguments={
                'params_file': fusion_params,
                'use_sim_time': 'true' if use_sim_time else 'false',
                'dual': 'true' if lidar == 'dual' else 'false',
                'primary_topic': primary_topic,
                'secondary_topic': secondary_topic,
                'output_topic': '/lidar/points',
            }.items(),
        ))

    # 3. Single-process ROS 2 component container (pnav_localizer + sentry_nav_core + zlio [+ chassis_comm in real])
    imu_topic = '/lidar_mid360/imu' if use_sim_profile else '/livox/imu'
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
            parameters=[frontend_params, {'use_sim_time': use_sim_time, **zlio_guard_params}],
            remappings=[('lidar', '/lidar/points'), ('imu', imu_topic)],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
    ]
    if is_real:
        # Real car STM32H723 USB-CDC driver (Gazebo uses sentry_gazebo/chassis_sim; replay never opens serial!)
        hw_transport = str((hw_dict.get('chassis') or {}).get('transport', 'serial_cdc')).strip().lower()
        chassis_transport = 'pty' if hw_transport == 'pty' else 'serial'
        composable_nodes.append(ComposableNode(
            package='chassis_comm',
            plugin='chassis_comm::ChassisCommNode',
            name='chassis_comm',
            parameters=[{
                'hardware_config': hw_cfg,
                'transport': chassis_transport,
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

    # 4. Offline MCAP bag playback (filtered to raw sensors + chassis feedback ONLY; never replays stale /tf or /nav/*)
    if is_replay and replay_bag_path is not None:
        rate_str = LaunchConfiguration('replay_rate').perform(context).strip() or '1.0'
        try:
            rate_val = max(0.1, min(5.0, float(rate_str)))
        except ValueError:
            rate_val = 1.0
        loop_flag = LaunchConfiguration('replay_loop').perform(context).strip().lower() in ('1', 'true', 'yes')
        allow_topics = [
            '/lidar/points' if not replay_need_fusion else replay_primary_topic,
            imu_topic,
        ]
        if lidar == 'dual' and replay_need_fusion and '/unilidar/cloud' in replay_topics:
            allow_topics.append('/unilidar/cloud')
        for fb_topic in ('/chassis/big_yaw', '/chassis/fold_state', '/chassis/goal_valid'):
            if fb_topic in replay_topics:
                allow_topics.append(fb_topic)
        play_cmd = [
            'ros2', 'bag', 'play', str(replay_bag_path),
            '--clock', '--rate', f'{rate_val:.2f}',
        ]
        if loop_flag:
            play_cmd.append('--loop')
        play_cmd.extend(['--topics', *allow_topics])
        actions.append(TimerAction(
            period=1.5,
            actions=[ExecuteProcess(cmd=play_cmd, output='screen')],
        ))

    # 5. Automatic power-safe 10s-segmented MCAP ros2 bag recording
    if auto_record:
        sim_flag = '--use-sim-time ' if use_sim_time else ''
        actions.append(ExecuteProcess(
            cmd=[
                'bash', '-lc',
                f'mkdir -p {shlex.quote(session_dir)} && exec ros2 bag record {sim_flag}-s mcap '
                f'--storage-preset-profile zstd_fast -d {default_seg_s} -o {shlex.quote(session_dir + "/bag")} '
                '--topics /lidar/points /lidar_mid360/imu /livox/imu /localization/odometry '
                '/localization/status_json /nav/status_json /nav/path /cmd_vel '
                '/chassis/yaw_mode /chassis/big_yaw /chassis/fold_state /chassis/goal_valid /chassis/status_json /tf /tf_static',
            ],
            output='screen',
        ))

    return actions


def generate_launch_description():
    workspace = _find_workspace()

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
        DeclareLaunchArgument('mode', default_value='auto', description='gazebo | real | replay | auto'),
        DeclareLaunchArgument('transport', default_value='sim', description='sim | serial (used when mode=auto)'),
        DeclareLaunchArgument('launch_gazebo', default_value='true', description='Start sentry_gazebo in gazebo mode'),
        DeclareLaunchArgument('launch_lidar', default_value='true', description='Start livox_ros_driver2 in real mode'),
        DeclareLaunchArgument('gui', default_value='true', description='Show Gazebo 3D GUI window'),
        DeclareLaunchArgument('arena', default_value='', description='rmul | rmuc | custom_room (auto if empty)'),
        DeclareLaunchArgument('dynamic_obstacles', default_value='auto',
                              description='moving dynamic obstacles in Gazebo: auto (from sim.yaml) | true | false'),
        DeclareLaunchArgument('bag', default_value='', description='MCAP bag or session directory for mode:=replay'),
        DeclareLaunchArgument('replay_rate', default_value='1.0', description='Playback rate multiplier in mode:=replay'),
        DeclareLaunchArgument('replay_loop', default_value='false', description='Loop playback in mode:=replay'),
        DeclareLaunchArgument('lidar', default_value='auto', description='auto (from hardware.yaml) | single | dual'),
        DeclareLaunchArgument('navigation_config', default_value=str(workspace / 'config' / 'navigation.yaml')),
        DeclareLaunchArgument('hardware_config', default_value=str(workspace / 'config' / 'hardware.yaml')),
        DeclareLaunchArgument('session_dir', default_value=default_session),
        DeclareLaunchArgument('default_control_locked', default_value='auto'),
        DeclareLaunchArgument('auto_record', default_value='auto', description='auto | true | false'),
        OpaqueFunction(function=_build_launch),
    ])
