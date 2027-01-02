"""Unified single-process ROS 2 Jazzy launch for yang_nav v2 (zero Nav2, zero sim/real split).

Runs the exact same hardware pipeline regardless of whether the physical robot or
an external hardware-in-the-loop simulator (e.g. SimMaster) provides the MID-360
UDP stream and STM32H723 USB-CDC serial port:

  - mode:=live (default): launches `livox_ros_driver2` (`launch_lidar:=true`, IPs synced
    from `config/hardware.yaml`), `robot_state_publisher` via `gimbal_description.py`
    (extrinsics & IMU offset synced from `config/hardware.yaml`), `lidar_fusion`
    (`/livox/lidar -> /lidar/points`), and the single-process zero-copy `pnav_container`
    (`pnav_localizer` + `sentry_nav_core` + `zlio` + `chassis_comm`) with `use_sim_time:=false`.
  - mode:=replay: offline MCAP bag playback (`bag:=<dir>`, `replay_rate:=1.0`) feeding
    ONLY raw sensor & chassis feedback topics into `zlio`, `pnav_localizer`, and
    `sentry_nav_core` with `use_sim_time:=true` (never opens LiDAR driver or serial port,
    and filters out stale `/tf`, `/localization/*`, `/nav/*`, `/cmd_vel`).
"""
from datetime import datetime
import json
import math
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


def _prepare_mid360_config_json(bringup_share: Path, hw_dict: dict, out_dir: Path) -> str:
    """Materialize MID360_config.json with host_ip/lidar_ip synced from config/hardware.yaml."""
    tpl_path = bringup_share / 'config' / 'real' / 'MID360_config.json'
    cfg = json.loads(tpl_path.read_text(encoding='utf-8'))
    devs = (hw_dict.get('lidar') or {}).get('devices') or []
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


def _extract_mid360_extrinsic_args(hw_dict: dict) -> list[str]:
    """Extract optional --mid360-extrinsic and --mid360-imu-xyz CLI args from hardware.yaml."""
    extra_args: list[str] = []
    devs = (hw_dict.get('lidar') or {}).get('devices') or []
    for dev in devs:
        if not isinstance(dev, dict):
            continue
        if str(dev.get('name', '')).strip().lower() == 'mid360':
            ext = dev.get('extrinsic_gimbal_from_lidar')
            if isinstance(ext, (list, tuple)) and len(ext) == 6:
                extra_args.append('--mid360-extrinsic')
                extra_args.extend(str(float(v)) for v in ext)
            imu_xyz = dev.get('imu_in_lidar_xyz')
            if isinstance(imu_xyz, (list, tuple)) and len(imu_xyz) == 3:
                extra_args.append('--mid360-imu-xyz')
                extra_args.extend(str(float(v)) for v in imu_xyz)
            break
    return extra_args


def _build_launch(context):
    workspace = _find_workspace()

    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    if mode not in ('live', 'replay'):
        raise RuntimeError(f'Unsupported mode={mode!r} (expected live | replay)')

    is_replay = (mode == 'replay')
    is_live = not is_replay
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
            if math.isfinite(val) and 0.2 <= val <= 0.5:
                lidar_min_range = val
    except (TypeError, ValueError):
        pass
    lidar_max_range = None
    try:
        raw_max_r = (hw_dict.get('lidar') or {}).get('max_range_m')
        if raw_max_r is not None:
            val = float(raw_max_r)
            min_floor = lidar_min_range if lidar_min_range is not None else 0.5
            if math.isfinite(val) and val > min_floor and val <= 200.0:
                lidar_max_range = val
    except (TypeError, ValueError):
        pass

    zlio_guard_params: dict[str, float | bool] = {}
    guard_cfg = nav_dict.get('zlio_guard') or {}
    if isinstance(guard_cfg, dict):
        for yaml_key, param_key in (
            ('max_valid_speed_mps', 'guard.max_valid_speed_mps'),
            ('max_single_step_jump_m', 'guard.max_single_step_jump_m'),
            ('max_input_gap_s', 'guard.max_input_gap_s'),
        ):
            if yaml_key in guard_cfg:
                try:
                    val = float(guard_cfg[yaml_key])
                    if math.isfinite(val) and val > 0.0:
                        zlio_guard_params[param_key] = val
                except (TypeError, ValueError):
                    pass
        if 'enable_ray_clearing' in guard_cfg and isinstance(guard_cfg['enable_ray_clearing'], bool):
            zlio_guard_params['guard.enable_ray_clearing'] = guard_cfg['enable_ray_clearing']

    launch_lidar = LaunchConfiguration('launch_lidar').perform(context).strip().lower() in ('1', 'true', 'yes')
    session_dir = LaunchConfiguration('session_dir').perform(context)
    auto_record_raw = LaunchConfiguration('auto_record').perform(context).strip().lower()
    if auto_record_raw == 'auto':
        default_auto_bag, _ = _read_logging_defaults(workspace)
        auto_record = False if is_replay else default_auto_bag
    else:
        auto_record = auto_record_raw in ('1', 'true', 'yes')
    default_locked_arg = LaunchConfiguration('default_control_locked').perform(context).strip().lower()
    default_locked = (default_locked_arg in ('1', 'true', 'yes')) if default_locked_arg != 'auto' else False
    use_sim_time = is_replay

    replay_bag_path: Path | None = None
    replay_topics: set[str] = set()
    replay_legacy_sim_bag = False
    replay_need_fusion = False
    replay_primary_topic = '/livox/lidar'
    if is_replay:
        replay_bag_path, replay_topics = _resolve_replay_bag(
            LaunchConfiguration('bag').perform(context).strip(), workspace
        )
        # Keep backward compatibility when replaying archived legacy Gazebo bags (m/s^2 IMU)
        replay_legacy_sim_bag = ('/lidar_mid360/imu' in replay_topics) and ('/livox/imu' not in replay_topics)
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
    platform_cfg_dir = str(bringup_share / 'config' / ('sim' if replay_legacy_sim_bag else 'real'))
    param_bundle = parameter_files(
        platform_cfg_dir,
        modules=('lidar_fusion', 'frontend'),
        lidar=lidar,
        lidar_min_range=lidar_min_range,
    )
    fusion_params = str(Path(param_bundle.name) / 'lidar_fusion.yaml')
    if lidar_max_range is not None:
        fusion_path = Path(fusion_params)
        fusion_cfg = yaml.safe_load(fusion_path.read_text(encoding='utf-8')) or {}
        ros_params = fusion_cfg.setdefault('lidar_merge', {}).setdefault('ros__parameters', {})
        min_r_cfg = float(ros_params.get('min_range', 0.3))
        if lidar_max_range > min_r_cfg:
            ros_params['max_range'] = float(lidar_max_range)
            fusion_path.write_text(yaml.safe_dump(fusion_cfg, sort_keys=False), encoding='utf-8')
    frontend_params = str(Path(param_bundle.name) / 'frontend.yaml')

    _, default_seg_s = _read_logging_defaults(workspace)
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _ctx: param_bundle.cleanup())
        ])),
    ]

    # 1. Rigid sensor TF tree (gimbal_nav -> mid360_link -> mid360_imu_link) & MID-360 driver
    desc_share = Path(get_package_share_directory('sentry_description'))
    urdf_path = desc_share / 'urdf' / 'sentry_robot.urdf'
    gen_script = desc_share.parents[1] / 'lib' / 'sentry_description' / 'gimbal_description.py'
    desc_cmd = ['python3', str(gen_script), str(urdf_path), '--yaw-offset=0.0']
    if is_live:
        desc_cmd.extend(_extract_mid360_extrinsic_args(hw_dict))
    robot_description = subprocess.check_output(desc_cmd, text=True)
    actions.append(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
    ))

    if is_live and launch_lidar:
        mid360_json = _prepare_mid360_config_json(bringup_share, hw_dict, Path(param_bundle.name))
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

    if is_replay and replay_legacy_sim_bag:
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
    if is_live or (is_replay and replay_need_fusion):
        fusion_share = Path(get_package_share_directory('lidar_fusion'))
        primary_topic = replay_primary_topic if is_replay else '/livox/lidar'
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(fusion_share / 'launch' / 'merge.launch.py')),
            launch_arguments={
                'params_file': fusion_params,
                'use_sim_time': 'true' if use_sim_time else 'false',
                'dual': 'true' if lidar == 'dual' else 'false',
                'primary_topic': primary_topic,
                'secondary_topic': '/unilidar/cloud',
                'output_topic': '/lidar/points',
            }.items(),
        ))

    # 3. Single-process ROS 2 component container (pnav_localizer + sentry_nav_core + zlio [+ chassis_comm in live])
    imu_topic = '/lidar_mid360/imu' if replay_legacy_sim_bag else '/livox/imu'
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
    if is_live:
        hw_transport = str((hw_dict.get('chassis') or {}).get('transport', 'serial_cdc')).strip().lower()
        chassis_params: dict = {
            'hardware_config': hw_cfg,
            'transport': 'pty' if hw_transport == 'pty' else 'serial',
            'use_sim_time': False,
        }
        serial_override = LaunchConfiguration('serial_port').perform(context).strip()
        if serial_override:
            chassis_params['serial_port'] = serial_override
        proto_override = LaunchConfiguration('chassis_protocol').perform(context).strip().lower()
        if proto_override:
            chassis_params['protocol'] = proto_override
        composable_nodes.append(ComposableNode(
            package='chassis_comm',
            plugin='chassis_comm::ChassisCommNode',
            name='chassis_comm',
            parameters=[chassis_params],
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
        for fb_topic in ('/chassis/uplink', '/chassis/big_yaw', '/chassis/fold_state', '/chassis/goal_valid'):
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
                '--topics /lidar/points /livox/imu /localization/odometry /localization/health '
                '/localization/status_json /nav/status_json /nav/path /cmd_vel '
                '/chassis/command /chassis/uplink '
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
        DeclareLaunchArgument('mode', default_value='live', description='live (unified real/SimMaster) | replay (offline MCAP bag)'),
        DeclareLaunchArgument('launch_lidar', default_value='true', description='Start livox_ros_driver2 in live mode'),
        DeclareLaunchArgument('serial_port', default_value='', description='Optional override for chassis serial port'),
        DeclareLaunchArgument('chassis_protocol', default_value='', description='Optional override for chassis serial protocol: v2 | rmpp_v1'),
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
