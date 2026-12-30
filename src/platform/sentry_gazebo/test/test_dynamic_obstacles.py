"""Unit tests for dynamic obstacle preset loading and closed-loop patrol control."""
import math
import pytest

from sentry_gazebo import arena_spec as A
from sentry_gazebo.dynamic_obstacles_sim import PatrolTracker


def test_load_dynamic_obstacles_defaults_and_yaml_override(tmp_path):
    enabled, rmul_obs = A.load_dynamic_obstacles('rmul')
    assert enabled is True
    assert len(rmul_obs) == 3
    enabled_c, rmuc_obs = A.load_dynamic_obstacles('rmuc')
    assert enabled_c is True
    assert len(rmuc_obs) == 4
    enabled_r, room_obs = A.load_dynamic_obstacles('custom_room')
    assert enabled_r is True
    assert len(room_obs) == 2

    # Custom YAML override with speed_scale & custom waypoints
    cfg = tmp_path / 'sim.yaml'
    cfg.write_text(
        'dynamic_obstacles:\n'
        '  enabled: false\n'
        '  speed_scale: 1.5\n'
        '  arenas:\n'
        '    rmul:\n'
        '      - name: custom_blocker\n'
        '        waypoints: [[5.5, 4.0], [6.5, 4.0]]\n'
        '        speed: 0.6\n'
        '        pause_s: 0.2\n',
        encoding='utf-8',
    )
    en, custom = A.load_dynamic_obstacles('rmul', config_path=str(cfg))
    assert en is False
    assert len(custom) == 1
    assert custom[0]['name'] == 'custom_blocker'
    assert custom[0]['speed'] == pytest.approx(0.9)
    assert custom[0]['waypoints'] == ((5.5, 4.0), (6.5, 4.0))


def test_patrol_tracker_moves_pauses_reverses_and_stabilizes():
    spec = {
        'name': 'patrol_a',
        'waypoints': ((0.0, 0.0), (2.0, 0.0)),
        'floor_z': 0.01,
        'speed': 1.0,
        'pause_s': 0.5,
        'size': (0.48, 0.48, 0.42),
        'rgba': (0.95, 0.42, 0.10, 1.0),
    }
    tr = PatrolTracker(spec)
    z_nom = tr.target_z

    # Heading along +X from (0,0) toward (2,0)
    lin, ang = tr.compute_body_twist((0.0, 0.0, z_nom - 0.05), (1.0, 0.0, 0.0, 0.0), t_now=1.0)
    assert lin[0] == pytest.approx(1.0, abs=1e-3)
    assert abs(lin[1]) < 1e-6
    assert lin[2] > 0.1  # Z-hold pulls back up toward target_z

    # Body rotated by +90 deg CCW (yaw = pi/2): world +X motion maps to body -Y!
    q_90 = (math.cos(math.pi / 4.0), 0.0, 0.0, math.sin(math.pi / 4.0))
    lin90, ang90 = tr.compute_body_twist((0.5, 0.0, z_nom), q_90, t_now=1.5)
    assert abs(lin90[0]) < 1e-4
    assert lin90[1] < -0.9
    assert ang90[2] < -1.0  # steers yaw clockwise toward 0 rad

    # Arrive at waypoint 1 (2.0, 0.0) -> triggers pause and flips target back to 0
    lin_arr, _ = tr.compute_body_twist((1.98, 0.0, z_nom), (1.0, 0.0, 0.0, 0.0), t_now=3.0)
    assert tr.target_idx == 0
    assert lin_arr[0] == pytest.approx(0.0)

    # During 0.5s pause -> stays stopped
    lin_wait, _ = tr.compute_body_twist((2.0, 0.0, z_nom), (1.0, 0.0, 0.0, 0.0), t_now=3.3)
    assert lin_wait[0] == pytest.approx(0.0)

    # After pause expires -> patrols back toward waypoint 0 (-X)
    lin_back, _ = tr.compute_body_twist((2.0, 0.0, z_nom), (1.0, 0.0, 0.0, 0.0), t_now=3.6)
    assert lin_back[0] == pytest.approx(-1.0, abs=1e-3)

    # Runtime pause freezes horizontal motion immediately
    lin_p, _ = tr.compute_body_twist((1.0, 0.0, z_nom), (1.0, 0.0, 0.0, 0.0), t_now=4.0, paused=True)
    assert lin_p[0] == pytest.approx(0.0) and lin_p[1] == pytest.approx(0.0)


def test_nonfinite_obstacle_inputs_and_invalid_arena_rejected(tmp_path):
    from sentry_gazebo import prepare_world, sdf_builder

    norm = A.normalize_dynamic_obstacles([{
        'name': 'bad_floats',
        'waypoints': [[1.0, 1.0], [2.0, 1.0]],
        'floor_z': float('nan'),
        'speed': float('inf'),
        'pause_s': float('nan'),
        'size': [float('nan'), 0.4, 0.4],
        'rgba': [float('nan'), 0.5, 0.5, 1.0],
    }])
    assert len(norm) == 1
    tr = PatrolTracker(norm[0])
    lin, ang = tr.compute_body_twist((1.0, 1.0, 0.2), (1.0, 0.0, 0.0, 0.0), t_now=1.0, speed_scale=float('nan'))
    assert all(math.isfinite(v) for v in lin + ang)

    with pytest.raises(ValueError):
        prepare_world.generate(tmp_path, tmp_path / 'dummy.urdf', arena='invalid_arena')
    with pytest.raises(ValueError):
        sdf_builder.spawn_of('rmul', team='')
