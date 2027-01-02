import math
from pathlib import Path

import numpy as np
import pytest

from nav_terrain import terrain_export as tx
from nav_terrain.terrain_map import (FLAT, OBSTACLE, UNKNOWN, SLOPE, TUNNEL, TerrainMap, decode_angle, encode_angle)
from nav_terrain._msgpack import packb, unpackb


def test_msgpack_roundtrip():
    obj = {'width': 3, 'neg': -5, 'big': 70000, 'f': 0.25, 's': 'x' * 40, 'b': bytes(range(256)) * 300,
           'l': [1, None, True, False], 'nested': {'a': [1.5]}}
    assert unpackb(packb(obj)) == obj


def test_map_save_load(tmp_path):
    m = TerrainMap.blank(6, 4, 0.1, (-1.0, 2.0))
    m.terrain[2, 3] = TUNNEL
    m.direction[2, 3] = encode_angle(math.pi / 2)
    m.elevation = np.full((4, 6), np.nan, np.float32)
    m.elevation[0, 0] = 0.3
    m.save(tmp_path / 'm.msgpack')
    n = TerrainMap.load(tmp_path / 'm.msgpack')
    assert n.origin == (-1.0, 2.0) and n.terrain[2, 3] == TUNNEL
    assert abs(decode_angle(n.direction[2, 3]) - math.pi / 2) < 0.03
    assert n.elevation[0, 0] == pytest.approx(0.3) and np.isnan(n.elevation[1, 1])
    assert n.cell_of(*n.cell_center(3, 2)) == (3, 2)


def test_invalid_label_rejected():
    m = TerrainMap.blank(2, 2, 0.05)
    m.terrain[0, 0] = 42
    with pytest.raises(ValueError):
        m.to_dict()


def test_cost_inflation_profile():
    obs = np.zeros((1, 40), bool)
    obs[0, 0] = True
    cost = tx.inflate_cost(obs, 0.05, 0.10, 0.30, 24.0)
    assert cost[0, 0] == 255 and cost[0, 2] == 255                  # inside the full-cost radius
    assert cost[0, 4] == int(255 * math.exp(-24 * 0.10))             # 0.20 m
    assert cost[0, 7] == 0                                           # beyond cutoff


def test_direction_field_body_and_ring():
    t = np.zeros((21, 21), np.uint8)
    d = np.zeros_like(t)
    t[10, 10] = SLOPE
    d[10, 10] = encode_angle(math.pi / 2)
    t[0, 0] = OBSTACLE
    ang, mag, lab, overlap = tx.inflate_direction(t, d, 0.05, 0.10, 0.30, 24.0, 0.9)
    assert mag[10, 10] == 255 and lab[10, 10] == SLOPE
    assert mag[10, 11] == int(0.9 * 255) and lab[10, 11] == SLOPE   # ring capped below body
    assert ang[10, 11] == d[10, 10]
    assert mag[10, 18] == 0 and lab[10, 18] == 0                     # 0.40 m: beyond cutoff
    assert lab[0, 0] == OBSTACLE and mag[0, 0] == 0 and overlap == 0
    # label/magnitude invariant from map_utils
    assert np.array_equal(np.isin(lab, list(tx.DIRECTIONAL)), mag > 0)


def test_export_package_and_zones(tmp_path):
    m = TerrainMap.blank(80, 60, 0.05, (-2.0, -1.5))
    m.terrain[:, 0] = OBSTACLE
    m.terrain[20:28, 30:50] = TUNNEL                     # 1.0 m along x, 0.4 m across
    m.direction[20:28, 30:50] = encode_angle(0.0)
    cfg = tx.ExportConfig(speed_limits={'tunnel': 35})
    meta, zones = tx.export(m, tmp_path / 'pkg', cfg, source=tmp_path / 'm.msgpack')
    for f in ('nav_map.pgm', 'nav_map.yaml', 'speed_mask.pgm', 'direction_map.png', 'zones.yaml', 'terrain.json'):
        assert (tmp_path / 'pkg' / f).is_file()
    raw = (tmp_path / 'pkg' / 'nav_map.pgm').read_bytes()
    img = np.frombuffer(raw[-80 * 60:], np.uint8).reshape(60, 80)[::-1]
    assert img[30, 0] == 100                             # raw-mode lethal
    assert 0 < img[30, 1] <= cfg.max_band_cost             # band capped below lethal
    assert img[30, 70] == 0                               # raw-mode free
    assert len(zones) == 1
    z = zones[0]
    assert z['type'] == 'tunnel' and z['yaw_deg'] == 0.0
    assert z['size'] == pytest.approx([1.0, 0.4])
    assert z['centre'] == pytest.approx([-2.0 + 2.0, -1.5 + 1.2])
    assert z['entry'][0] < z['centre'][0] < z['exit'][0]
    assert yaml_load(tmp_path / 'pkg' / 'nav_map.yaml')['origin'][:2] == [-2.0, -1.5]
    assert yaml_load(tmp_path / 'pkg' / 'nav_map.yaml')['mode'] == 'raw'


def test_unknown_roundtrip_and_export_preserves_three_states(tmp_path):
    m = TerrainMap.blank(12, 6, .1)
    m.terrain[:, :3] = UNKNOWN
    m.terrain[:, -1] = OBSTACLE
    m.elevation = np.zeros(m.terrain.shape, np.float32)
    m.elevation[:, :3] = np.nan
    meta, _ = tx.export(m, tmp_path, tx.ExportConfig(), source='test')
    loaded = TerrainMap.load(tmp_path / 'terrain.msgpack')
    np.testing.assert_array_equal(loaded.terrain, m.terrain)
    raw = (tmp_path / 'nav_map.pgm').read_bytes()
    grid = np.frombuffer(raw[-72:], np.uint8).reshape(6, 12)[::-1]
    assert np.all(grid[:, :3] == 255)
    assert np.all(grid[:, -1] == 100)
    assert np.all(grid[:, 3:7] == 0)  # No cost halo around the unknown boundary.
    assert meta['label_cells']['unknown'] == 18
    assert meta['unknown_cells'] == 18
    assert meta['label_cells']['obstacle'] == 6
    with np.load(tmp_path / 'ground_z.npz') as z:
        assert np.isnan(z['ground_z'][:, :3]).all()
        assert np.isnan(z['ground_z'][:, -1]).all()


def test_unknown_does_not_acquire_direction_from_nearby_terrain():
    terrain = np.full((11, 11), UNKNOWN, np.uint8)
    direction = np.zeros_like(terrain)
    terrain[5, 5] = SLOPE
    terrain[5, 4] = FLAT
    angle, magnitude, labels, _ = tx.inflate_direction(terrain, direction, .05, .1, .3, 24, .9)
    unknown = terrain == UNKNOWN
    assert np.all(labels[unknown] == UNKNOWN)
    assert not magnitude[unknown].any()
    assert not angle[unknown].any()
    assert magnitude[5, 4] > 0


def test_legacy_missing_elevation_upgrades_without_erasing_observed_obstacles(tmp_path):
    m = TerrainMap.blank(4, 3, .1)
    m.elevation = np.zeros(m.terrain.shape, np.float32)
    m.terrain[0, 0] = OBSTACLE
    m.elevation[0, 0] = np.nan
    m.terrain[1, 1] = OBSTACLE  # An observed obstacle must survive the upgrade.
    meta, _ = tx.export(m, tmp_path, tx.ExportConfig(), source='legacy')
    upgraded = TerrainMap.load(tmp_path / 'terrain.msgpack')
    assert upgraded.terrain[0, 0] == UNKNOWN
    assert upgraded.terrain[1, 1] == OBSTACLE
    assert m.terrain[0, 0] == OBSTACLE  # Export does not mutate the caller's object.
    assert meta['unknown_cells'] == 1


def test_goal_picker_excludes_unknown_raw_pixels_and_supports_legacy_maps():
    import runpy
    picker = Path(__file__).resolve().parents[4] / 'tools/nav_regress/pick_flat_goals.py'
    free_cells = runpy.run_path(str(picker))['free_map_cells']
    assert free_cells(np.array([0, 1, 2, 100, 255]), 'raw', 250).tolist() == [True, True, False, False, False]
    assert free_cells(np.array([255, 250, 249, 0]), 'scale', 250).tolist() == [True, True, False, False]


def test_multi_direction_patch_splits_into_faces():
    # a 4x4 ring of SLOPE cells, each side facing its own uphill way: one label component, four faces
    m = TerrainMap.blank(6, 6, 0.05, (0.0, 0.0))
    m.terrain[1:5, 1:5] = SLOPE
    m.terrain[2:4, 2:4] = 0                              # hollow centre, so only the ring is slope
    m.direction[1, 1:5] = encode_angle(0.5 * math.pi)    # bottom row faces +y
    m.direction[4, 1:5] = encode_angle(1.5 * math.pi)    # top row faces -y
    m.direction[1:5, 1] = encode_angle(0.0)              # left column faces +x
    m.direction[1:5, 4] = encode_angle(math.pi)          # right column faces -x
    comp, n = tx.direction_components(m, SLOPE, 20.0)
    assert n == 4
    assert int((comp > 0).sum()) == 12                     # every slope cell keeps exactly one face
    assert sorted(np.bincount(comp.ravel())[1:].tolist()) == [2, 2, 4, 4]   # corners follow the columns
    # 180 deg disables the cut: back to a single component, no warning any more only because one face
    comp, n = tx.direction_components(m, SLOPE, 180.0)
    assert n == 1
    zones = tx.region_zones(m, 0.0, 20.0)
    assert len(zones) == 4
    assert all('warning' not in z for z in zones)          # every face has one clean direction
    for z in zones:                                        # the axis is one of the four faces, not a mean
        d = min(abs((z['yaw_deg'] - a + 180.0) % 360.0 - 180.0) for a in (0.0, 90.0, 180.0, -90.0))
        assert d < 2.0                                     # uint8 angle quantisation is 1.41 deg


def test_direction_split_disabled_keeps_old_behaviour():
    m = TerrainMap.blank(3, 3, 0.05, (0.0, 0.0))
    m.terrain[0:3, 0:3] = SLOPE
    m.direction[0, 0:3] = encode_angle(0.0)
    m.direction[1, 0:3] = encode_angle(0.5 * math.pi)
    m.direction[2, 0:3] = encode_angle(math.pi)
    assert len(tx.region_zones(m, 0.0, 20.0)) == 3
    assert len(tx.region_zones(m, 0.0, 180.0)) == 1


def test_bad_split_angle_rejected():
    m = TerrainMap.blank(2, 2, 0.05)
    for bad in (0.0, -1.0, 181.0):
        with pytest.raises(ValueError):
            tx.direction_components(m, SLOPE, bad)


def _make_box_mesh_npz(path: Path, x0: float, x1: float, y0: float, y1: float, z0: float = 0.0, z1: float = 0.5):
    """Create a minimal closed arena floor + 4 perimeter wall triangles as .npz mesh."""
    verts = []
    faces = []

    def add_quad(p0, p1, p2, p3):
        base = len(verts)
        verts.extend([p0, p1, p2, p3])
        faces.append([base, base + 1, base + 2])
        faces.append([base, base + 2, base + 3])

    # Floor (upward normal +Z)
    add_quad([x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0])
    # 4 vertical walls from z0 to z1
    add_quad([x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1])
    add_quad([x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1])
    add_quad([x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1])
    add_quad([x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1])
    # Asymmetric interior wall near (x0 + 1.0, y0 + 0.5..1.5)
    add_quad([x0 + 1.0, y0 + 0.5, z0], [x0 + 1.0, y0 + 1.5, z0], [x0 + 1.0, y0 + 1.5, z1], [x0 + 1.0, y0 + 0.5, z1])
    np.savez(path, V=np.asarray(verts, np.float64), F=np.asarray(faces, np.int32))


def test_set_origin_keeps_prior_low_pcd_aligned_with_terrain_bin(tmp_path):
    from nav_terrain.mesh_io import load_mesh
    from nav_terrain.point_cloud import read_pcd
    from nav_terrain.surface_project import Project
    from nav_terrain.surface_seg import SegParams
    from nav_terrain.terrain_v2 import read_terrain_bin

    mesh_path = tmp_path / 'arena.npz'
    # Centered 6x4m arena: x in [-3, 3], y in [-2, 2]
    _make_box_mesh_npz(mesh_path, -3.0, 3.0, -2.0, 2.0)
    tri = load_mesh(mesh_path)
    proj = Project.from_mesh(tri, SegParams(resolution=0.05), source=str(mesh_path))

    # Re-frame to bottom-left corner (-3, -2) AND rotate +X by -90 deg (CCW 90 deg map rotation)
    proj.set_origin(-3.0, -2.0, 0.0)
    proj.set_origin(0.0, 0.0, -90.0)
    archive = tmp_path / 'arena.surf.npz'
    proj.save(archive)
    reloaded = Project.load(archive)
    assert reloaded.source_transform is not None

    out_dir = tmp_path / 'out'
    reloaded.export(out_dir)

    tb = read_terrain_bin(out_dir / 'terrain.bin')
    valid = np.isfinite(tb['z_ground'])
    vr, vc = np.nonzero(valid)
    ox, oy = tb['origin']
    res = tb['resolution']
    t_xmin, t_xmax = float(ox + vc.min() * res), float(ox + (vc.max() + 1) * res)
    t_ymin, t_ymax = float(oy + vr.min() * res), float(oy + (vr.max() + 1) * res)

    pts = read_pcd(out_dir / 'prior_low.pcd')
    assert len(pts) > 100
    assert abs(float(pts[:, 0].min()) - t_xmin) < 0.12
    assert abs(float(pts[:, 0].max()) - t_xmax) < 0.12
    assert abs(float(pts[:, 1].min()) - t_ymin) < 0.12
    assert abs(float(pts[:, 1].max()) - t_ymax) < 0.12


def test_legacy_surf_without_source_transform_still_aligns_prior_low_pcd(tmp_path):
    from nav_terrain.mesh_io import load_mesh
    from nav_terrain.point_cloud import read_pcd
    from nav_terrain.surface_project import Project
    from nav_terrain.surface_seg import SegParams
    from nav_terrain.terrain_v2 import read_terrain_bin

    mesh_path = tmp_path / 'legacy_arena.npz'
    _make_box_mesh_npz(mesh_path, -3.0, 3.0, -2.0, 2.0)
    proj = Project.from_mesh(load_mesh(mesh_path), SegParams(resolution=0.05), source=str(mesh_path))
    proj.set_origin(-3.0, -2.0, 0.0)
    # Simulate legacy archive saved before source_transform existed
    proj.source_transform = None

    out_dir = tmp_path / 'legacy_out'
    proj.export(out_dir)
    tb = read_terrain_bin(out_dir / 'terrain.bin')
    valid = np.isfinite(tb['z_ground'])
    vr, vc = np.nonzero(valid)
    ox, oy = tb['origin']
    res = tb['resolution']
    t_xmin, t_xmax = float(ox + vc.min() * res), float(ox + (vc.max() + 1) * res)
    t_ymin, t_ymax = float(oy + vr.min() * res), float(oy + (vr.max() + 1) * res)

    pts = read_pcd(out_dir / 'prior_low.pcd')
    assert len(pts) > 100
    assert abs(float(pts[:, 0].min()) - t_xmin) < 0.12
    assert abs(float(pts[:, 0].max()) - t_xmax) < 0.12
    assert abs(float(pts[:, 1].min()) - t_ymin) < 0.12
    assert abs(float(pts[:, 1].max()) - t_ymax) < 0.12


def yaml_load(p):
    import yaml
    return yaml.safe_load(Path(p).read_text())


def test_lzf_and_terrain_bin_reject_corrupt_inputs(tmp_path):
    import struct
    from nav_terrain.point_cloud import _lzf_decompress
    from nav_terrain.terrain_v2 import read_terrain_bin

    # Negative back-reference and output overflow must raise ValueError, never silently corrupt data
    with pytest.raises(ValueError):
        _lzf_decompress(b'\x20\x05', 8)
    with pytest.raises(ValueError):
        _lzf_decompress(b'\x04ABCDE', 3)
    with pytest.raises(ValueError):
        _lzf_decompress(b'', 1024 * 1024 * 1024)

    # Truncated header, zero dimensions, and truncated payload must raise ValueError
    p_short = tmp_path / 'short.bin'
    p_short.write_bytes(b'PNAVTRN2')
    with pytest.raises(ValueError):
        read_terrain_bin(p_short)

    p_zero = tmp_path / 'zero.bin'
    p_zero.write_bytes(struct.pack('<8sIIIffff', b'PNAVTRN2', 2, 0, 0, 0.05, 0.0, 0.0, 1.0))
    with pytest.raises(ValueError):
        read_terrain_bin(p_zero)

    p_trunc = tmp_path / 'trunc.bin'
    p_trunc.write_bytes(struct.pack('<8sIIIffff', b'PNAVTRN2', 2, 10, 10, 0.05, 0.0, 0.0, 1.0) + b'\x00' * 10)
    with pytest.raises(ValueError):
        read_terrain_bin(p_trunc)


def test_write_prior_low_pcd_uses_nearest_passable_ground_for_obstacle_cells(tmp_path):
    from nav_terrain.point_cloud import read_pcd
    from nav_terrain.terrain_v2 import _write_pcd_xyz_binary, write_prior_low_pcd_from_pcd

    # Multi-elevation arena:
    #   - Majority of FLAT cells sit at z=0.30m (so global modal z_floor == 0.30m)
    #   - Left strip (cols 0..5) is lower FLAT ground at z=0.115m
    #   - OBSTACLE wall at col 2 (elevation=1.80m roof height) stands on the low 0.115m ground
    m = TerrainMap.blank(30, 10, 0.10, (0.0, 0.0))
    m.terrain[:, :] = FLAT
    m.elevation = np.full((10, 30), 0.30, dtype=np.float32)
    m.elevation[:, :6] = 0.115
    m.terrain[:, 2] = OBSTACLE
    m.elevation[:, 2] = 1.80

    # Source scanned PCD:
    #   - Low wall at x=0.25 (inside col 2 OBSTACLE): z=0.22m (0.105m above local 0.115m ground, BELOW global 0.30m!)
    #   - Low wall at x=0.25: z=0.55m
    #   - Low flat floor sheet at x=0.45: z=0.115m (must be stripped)
    #   - Upper flat floor sheet at x=1.50: z=0.30m (must be stripped)
    #   - Upper wall at x=2.00: z=0.50m (must be kept)
    src_pts = np.array([
        [0.25, 0.50, 0.22],
        [0.25, 0.50, 0.55],
        [0.45, 0.50, 0.115],
        [1.50, 0.50, 0.30],
        [2.00, 0.50, 0.50],
    ], dtype=np.float32)
    src_pcd = tmp_path / 'scan.pcd'
    _write_pcd_xyz_binary(src_pcd, src_pts)

    out_pcd = tmp_path / 'prior_low.pcd'
    n = write_prior_low_pcd_from_pcd(
        out_pcd, src_pcd, z_min=0.08, z_max=1.00, voxel=0.02,
        source_transform={'tx': 0.0, 'ty': 0.0, 'yaw_deg': 0.0},
        target_tmap=m,
    )
    assert n == 3
    kept = read_pcd(out_pcd)
    zs = sorted(round(float(z), 3) for z in kept[:, 2])
    assert zs == [0.22, 0.50, 0.55], f'Expected low wall z=0.22 kept and both floors stripped, got {zs}'


def test_hard_forbidden_roundtrip_and_export(tmp_path):
    from nav_terrain.terrain_map import HARD_FORBIDDEN
    from nav_terrain.terrain_v2 import read_terrain_bin

    m = TerrainMap.blank(10, 8, 0.10, (0.0, 0.0))
    m.elevation = np.zeros((8, 10), np.float32)
    m.terrain[2:5, 3:6] = HARD_FORBIDDEN
    m.terrain[:, 0] = OBSTACLE

    meta, _ = tx.export(m, tmp_path / 'pkg', tx.ExportConfig(), source='hard_test')
    assert meta['hard_forbidden_cells'] == 9
    assert meta['label_cells']['hard_forbidden'] == 9
    assert meta['label_cells']['obstacle'] == 8

    loaded = TerrainMap.load(tmp_path / 'pkg' / 'terrain.msgpack')
    assert int(np.count_nonzero(loaded.terrain == HARD_FORBIDDEN)) == 9

    tb = read_terrain_bin(tmp_path / 'pkg' / 'terrain.bin')
    assert int(np.count_nonzero(tb['label'] == HARD_FORBIDDEN)) == 9
    with np.load(tmp_path / 'pkg' / 'ground_z.npz') as gz:
        assert np.isnan(gz['ground_z'][2:5, 3:6]).all()
        assert np.isfinite(gz['ground_z'][0, 5])


def test_add_perimeter_walls_and_curved_mesh_prior(tmp_path):
    from nav_terrain.mesh_io import add_perimeter_walls
    from nav_terrain.point_cloud import read_pcd
    from nav_terrain.terrain_v2 import write_prior_low_pcd_from_mesh

    # Bare gently-arched floor mesh with NO outer walls (like official RMUC STEP)
    verts, faces = [], []
    nx, ny = 20, 10
    xs = np.linspace(0.0, 4.0, nx)
    ys = np.linspace(0.0, 2.0, ny)
    for j, y in enumerate(ys):
        for i, x in enumerate(xs):
            # Gentle arch: z = 0.12m at edges, 0.30m in center
            z = 0.12 + 0.18 * math.sin(math.pi * x / 4.0)
            verts.append([x, y, z])
    for j in range(ny - 1):
        for i in range(nx - 1):
            a = j * nx + i
            b = a + 1
            c = a + nx + 1
            d = a + nx
            faces.append([a, b, c])
            faces.append([a, c, d])
    tri = np.asarray(verts, np.float64)[np.asarray(faces, np.int32)]

    tri_walled = add_perimeter_walls(tri, bounds=(0.0, 4.0, 0.0, 2.0), wall_height=0.50, wall_thickness=0.06, z_base=0.12)
    assert len(tri_walled) == len(tri) + 4 * 12

    # Save as npz and export curved-surface-aware prior_low.pcd
    mesh_npz = tmp_path / 'arched_walled.npz'
    V = tri_walled.reshape(-1, 3)
    F = np.arange(len(V), dtype=np.int32).reshape(-1, 3)
    np.savez(mesh_npz, V=V, F=F)

    m = TerrainMap.blank(44, 24, 0.10, (-0.2, -0.2))
    m.terrain[:, :] = FLAT
    m.elevation = np.zeros((24, 44), np.float32)
    for c in range(44):
        xc = -0.2 + (c + 0.5) * 0.10
        m.elevation[:, c] = 0.12 + 0.18 * math.sin(math.pi * np.clip(xc, 0.0, 4.0) / 4.0)

    out_pcd = tmp_path / 'prior_low.pcd'
    n = write_prior_low_pcd_from_mesh(out_pcd, mesh_npz, z_min=0.06, z_max=1.20, spacing=0.04, voxel=0.05, target_tmap=m)
    assert n > 100
    pts = read_pcd(out_pcd)
    # Interior arched floor (x in [0.4, 3.6], y in [0.4, 1.6]) must be completely stripped!
    interior = (pts[:, 0] > 0.4) & (pts[:, 0] < 3.6) & (pts[:, 1] > 0.4) & (pts[:, 1] < 1.6)
    assert int(np.count_nonzero(interior)) == 0, f'Arched floor leaked {int(np.count_nonzero(interior))} pts into prior_low.pcd'
    # Perimeter walls must be present along all 4 sides
    assert np.any(pts[:, 0] < 0.05) and np.any(pts[:, 0] > 3.95)
    assert np.any(pts[:, 1] < 0.05) and np.any(pts[:, 1] > 1.95)


def test_cad_auto_terrain_classifies_slope_step_wave_tunnel_and_wall():
    import sys
    repo = Path(__file__).resolve().parents[4]
    sys.path.insert(0, str(repo / 'tools' / 'cad_map'))
    from cad_map_builder import build_auto_terrain_map
    from nav_terrain.terrain_map import HARD_FORBIDDEN

    tris = []

    def add_quad(p0, p1, p2, p3):
        tris.append([p0, p1, p2])
        tris.append([p0, p2, p3])

    def add_box(x0, x1, y0, y1, z0, z1):
        c000 = [x0, y0, z0]; c100 = [x1, y0, z0]; c110 = [x1, y1, z0]; c010 = [x0, y1, z0]
        c001 = [x0, y0, z1]; c101 = [x1, y0, z1]; c111 = [x1, y1, z1]; c011 = [x0, y1, z1]
        for a, b, c, d in [
            (c001, c101, c111, c011), (c000, c010, c110, c100),
            (c000, c100, c101, c001), (c110, c010, c011, c111),
            (c010, c000, c001, c011), (c100, c110, c111, c101),
        ]:
            add_quad(a, b, c, d)

    # 1. Main flat floor [0, 8] x [0, 6] at z = 0
    add_quad([0, 0, 0], [8, 0, 0], [8, 6, 0], [0, 6, 0])

    # 2. Smooth 16.7 deg ramp at x in [1.0, 2.0], y in [1.0, 2.5], rising z=0 -> 0.30m,
    #    leading to flat plateau x in [2.0, 3.0], y in [1.0, 2.5], z=0.30m
    add_quad([1.0, 1.0, 0.0], [2.0, 1.0, 0.30], [2.0, 2.5, 0.30], [1.0, 2.5, 0.0])
    add_quad([2.0, 1.0, 0.30], [3.0, 1.0, 0.30], [3.0, 2.5, 0.30], [2.0, 2.5, 0.30])

    # 3. Un-ramped 0.20m step podium at x in [4.2, 5.2], y in [1.0, 2.2] -> must be HARD_FORBIDDEN
    add_box(4.2, 5.2, 1.0, 2.2, 0.0, 0.20)

    # 4. Tall 0.55m physical wall at x in [6.2, 6.5], y in [1.0, 2.5] -> must be OBSTACLE (ray-clearable)
    add_box(6.2, 6.5, 1.0, 2.5, 0.0, 0.55)

    # 5. 250mm tunnel roof at x in [1.0, 2.2], y in [4.0, 5.0], z=0.25..0.45 -> must be TUNNEL
    add_box(1.0, 2.2, 4.0, 5.0, 0.25, 0.45)

    # 6. Wave / undulation strip at x in [4.0, 6.4], y in [3.8, 5.2]: alternating 0.08m ridges every 0.4m -> HARD_FORBIDDEN
    xs = np.linspace(4.0, 6.4, 25)
    ys = np.linspace(3.8, 5.2, 8)
    for j in range(len(ys) - 1):
        for i in range(len(xs) - 1):
            def wz(x):
                return 0.04 + 0.04 * math.sin(2.0 * math.pi * (x - 4.0) / 0.40)
            p0 = [xs[i], ys[j], wz(xs[i])]
            p1 = [xs[i + 1], ys[j], wz(xs[i + 1])]
            p2 = [xs[i + 1], ys[j + 1], wz(xs[i + 1])]
            p3 = [xs[i], ys[j + 1], wz(xs[i])]
            add_quad(p0, p1, p2, p3)

    tri = np.asarray(tris, dtype=np.float64)
    tmap, _ = build_auto_terrain_map(
        tri, resolution=0.05, min_clear=0.20,
        allow_steps=False, allow_undulation=False,
        arena_bounds=(0.05, 7.95, 0.05, 5.95),
    )

    def label_at(x, y):
        c, r = tmap.cell_of(x, y)
        return int(tmap.terrain[r, c])

    assert label_at(0.5, 0.5) == FLAT
    assert label_at(1.5, 1.75) == SLOPE          # smooth ramp
    assert label_at(2.5, 1.75) == FLAT           # ramped plateau (fortress top)
    assert label_at(4.7, 1.6) == HARD_FORBIDDEN  # 20cm un-ramped step -> HARD_FORBIDDEN
    assert label_at(6.35, 1.75) == OBSTACLE      # 55cm physical wall -> ray-clearable OBSTACLE
    assert label_at(1.6, 4.5) == TUNNEL          # 250mm tunnel -> TUNNEL
    # Wave strip interior must be HARD_FORBIDDEN
    assert label_at(5.0, 4.5) == HARD_FORBIDDEN


