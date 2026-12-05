"""Rigid transforms and point-cloud registration in map and field frames."""
import math
from dataclasses import replace

import numpy as np
from scipy.spatial import cKDTree


def quaternion_matrix(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_z(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rpy_matrix(r, p, y):
    cr, sr, cp, sp = math.cos(r), math.sin(r), math.cos(p), math.sin(p)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return rot_z(y) @ ry @ rx


def matrix_rpy(R):
    return (math.atan2(R[2, 1], R[2, 2]), -math.asin(max(-1.0, min(1.0, R[2, 0]))), math.atan2(R[1, 0], R[0, 0]))


def reg_matrix(reg):
    return rpy_matrix(*[math.radians(v) for v in reg['rpy_deg']]), np.asarray(reg['t_world_map'], float)


class FieldProjection:
    """Intersect map-frame verticals with the registered reference ground, not scanned objects."""

    def __init__(self, source, field, registration):
        self.rotation, self.translation = reg_matrix(registration)
        self.shape = source.z.shape
        rows, cols = np.ogrid[:self.shape[0], :self.shape[1]]
        x, y = source.centre(cols, rows)
        height, width = field.z.shape
        rotation = self.rotation
        if rotation[2, 2] <= 0.1 or not np.isfinite(self.translation).all():
            raise ValueError('配准姿态无法用于俯视地形，请重新配准')
        offsets = [rotation[axis, 0] * x + rotation[axis, 1] * y + self.translation[axis] for axis in range(3)]
        def locate(map_z):
            return [np.floor((offsets[axis] + rotation[axis, 2] * map_z - field.origin[axis]) /
                             field.resolution).astype(np.int64) for axis in (0, 1)]

        finite_heights = field.z[np.isfinite(field.z)]
        if not finite_heights.size:
            raise ValueError('参考工程没有有效高程')
        level = np.median(finite_heights)
        col, row = locate((level - offsets[2]) / rotation[2, 2])
        for _ in range(4):
            ref_z = field.z[row.clip(0, height - 1), col.clip(0, width - 1)]
            map_z = (np.where(np.isfinite(ref_z), ref_z, level) - offsets[2]) / rotation[2, 2]
            next_col, next_row = locate(map_z)
            stable = (col == next_col) & (row == next_row)
            if stable.all():
                break
            col, row = next_col, next_row
        self.inside = stable & (col >= 0) & (col < width) & (row >= 0) & (row < height)
        self.field_indices = row[self.inside], col[self.inside]
        self.map_height = (self.sample(field.z, np.nan) - offsets[2]) / rotation[2, 2]

    def sample(self, grid, fill):
        result = np.full(self.shape, fill)
        result[self.inside] = grid[self.field_indices]
        return result


def extend_to_reference(surface, reference, eligible, registration):
    """Pad on whole map cells without moving existing observations or world landmarks."""
    rows, cols = np.nonzero(eligible)
    if not rows.size:
        return surface, (slice(None), slice(None))
    rotation, translation = reg_matrix(registration)
    x, y = reference.centre(cols, rows)
    centres = (np.column_stack((x, y, reference.z[rows, cols])) - translation) @ rotation[:, :2]
    half_width = reference.resolution * np.abs(rotation[:2, :2]).sum(axis=0) / 2
    origin = np.asarray(surface.origin)
    resolution = surface.resolution
    lower = np.minimum(0, np.floor((centres.min(axis=0) - half_width - origin) / resolution + 1e-8)).astype(int)
    upper = np.maximum(surface.z.shape[::-1], np.ceil((centres.max(axis=0) + half_width - origin) / resolution - 1e-8)).astype(int)
    width, height = map(int, upper - lower)
    if width * height > max(4_000_000, surface.z.size):
        raise ValueError('合并后的地形网格过大，请检查配准平移和栅格分辨率')
    row, col = map(int, -lower[::-1])
    region = np.s_[row:row + surface.z.shape[0], col:col + surface.z.shape[1]]
    def padded(values, fill):
        if values is None:
            return None
        result = np.full((height, width), fill, dtype=values.dtype)
        result[region] = values
        return result
    return replace(surface, z=padded(surface.z, np.nan), clearance=padded(surface.clearance, np.inf),
                   gx=padded(surface.gx, np.nan), gy=padded(surface.gy, np.nan),
                   origin=tuple(origin + lower * resolution)), region


def align_points(source, tree, rotation, translation, iters=60, min_matches=3):
    """Iteratively fit source points to a target KD-tree from a rigid initial guess."""
    R, t = rotation, translation
    for it in range(iters):
        q = source @ R.T + t
        threshold = 0.5 if it < 15 else (0.2 if it < 35 else 0.08)
        d, j = tree.query(q, distance_upper_bound=threshold)
        m = np.isfinite(d)
        if m.sum() < min_matches:
            raise ValueError('ICP lost the overlap (%d matches); give a better start pose' % int(m.sum()))
        a, b = q[m], tree.data[j[m]]
        ca, cb = a.mean(0), b.mean(0)
        u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
        dr = vt.T @ np.diag([1, 1, np.sign(np.linalg.det(vt.T @ u.T))]) @ u.T
        R, t = dr @ R, dr @ t + cb - dr @ ca
    return R, t


def _estimate_floor_z(z_vals):
    """Robustly locate the arena ground plane even when stadium ceilings/bleachers dominate upper Z."""
    if len(z_vals) < 20:
        return float(np.median(z_vals)) if len(z_vals) else 0.0
    z_lo = float(np.percentile(z_vals, 3))
    band = z_vals[(z_vals >= z_lo - 0.02) & (z_vals <= z_lo + 0.08)]
    return float(np.median(band)) if len(band) >= 10 else float(np.percentile(z_vals, 10))


def align_points_4dof(source, tree, yaw_rad, translation, iters=60, min_matches=10,
                      t_min=None, t_max=None, lock_z=False, z_anchor=None, z_bound=0.18):
    """4-DOF (x, y, z, yaw) adaptive-Huber ICP keeping roll=pitch=0 (prevents 2.5D tilt & Z collapse!)."""
    yaw = float(yaw_rad)
    t = np.asarray(translation, dtype=float).copy()
    z_floor = _estimate_floor_z(tree.data[:, 2]) if len(tree.data) else 0.0
    for it in range(iters):
        R = rot_z(yaw)
        q = source @ R.T + t
        threshold = 1.30 if it < 14 else (0.50 if it < 32 else (0.20 if it < 48 else 0.10))
        d, j = tree.query(q, distance_upper_bound=threshold)
        m = np.isfinite(d)
        if t_min is not None and t_max is not None:
            pad = 1.20 if it < 12 else (0.40 if it < 30 else 0.15)
            in_arena = (
                (q[:, 0] >= t_min[0] - pad) & (q[:, 0] <= t_max[0] + pad) &
                (q[:, 1] >= t_min[1] - pad) & (q[:, 1] <= t_max[1] + pad)
            )
            if int((m & in_arena).sum()) >= min_matches:
                m = m & in_arena
        if int(m.sum()) < min_matches:
            raise ValueError('ICP lost the overlap (%d matches); give a better start pose' % int(m.sum()))
        a, b, dm = q[m], tree.data[j[m]], d[m]
        # Down-weight flat floor points so walls/structures drive XY and yaw; adaptive Huber rejects outer clutter!
        non_floor = (b[:, 2] > z_floor + 0.05) | (a[:, 2] > z_floor + 0.05)
        h_scale = max(0.08, 0.5 * threshold)
        huber = 1.0 / (1.0 + (dm / h_scale) ** 2)
        w = np.where(non_floor, 10.0, 1.0) * huber
        w /= w.sum()
        ca = (a * w[:, None]).sum(axis=0)
        cb = (b * w[:, None]).sum(axis=0)
        da = a[:, :2] - ca[:2]
        db = b[:, :2] - cb[:2]
        # Closed-form 2D weighted Kabsch yaw update around Z
        H = (da * w[:, None]).T @ db
        dyaw = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        dR = rot_z(dyaw)
        yaw = ((yaw + dyaw + math.pi) % (2 * math.pi)) - math.pi
        t_xy = (dR[:2, :2] @ t[:2]) + cb[:2] - (dR[:2, :2] @ ca[:2])
        if lock_z:
            tz = t[2]
        else:
            # Z from robust median residual over matched points, bounded around floor anchor
            dz = float(np.median(b[:, 2] - a[:, 2]))
            tz = t[2] + dz
            if z_anchor is not None:
                tz = max(z_anchor - z_bound, min(z_anchor + z_bound, tz))
        t = np.array([t_xy[0], t_xy[1], tz], dtype=float)
    return rot_z(yaw), t


def icp(target, source, guess_xyz, guess_yaw, iters=60):
    """Floor-anchored 4-DOF low-band structure-weighted ICP, source (map) onto target (field)."""
    target = np.asarray(target, dtype=float)
    source = np.asarray(source, dtype=float)
    t_min = target.min(axis=0)
    t_max = target.max(axis=0)
    z_floor_t = _estimate_floor_z(target[:, 2])

    # 1. Anchor source floor to target floor inside tight arena ROI (eliminates Z collapse from stadium clutter!)
    R0 = rot_z(float(guess_yaw))
    t0 = np.asarray(guess_xyz, dtype=float).copy()
    q0 = source @ R0.T + t0
    xy_tight = (
        (q0[:, 0] >= t_min[0] - 0.8) & (q0[:, 0] <= t_max[0] + 0.8) &
        (q0[:, 1] >= t_min[1] - 0.8) & (q0[:, 1] <= t_max[1] + 0.8)
    )
    z_pool = q0[xy_tight, 2] if int(xy_tight.sum()) >= 50 else q0[:, 2]
    z_floor_s = _estimate_floor_z(z_pool)
    t_anchored = t0.copy()
    t_anchored[2] = t0[2] + (z_floor_t - z_floor_s)

    # 2. Crop source tightly to the arena low-band height [z_floor_t - 0.14, t_max[2] + 0.08]
    q_anc = source @ R0.T + t_anchored
    roi = (
        (q_anc[:, 0] >= t_min[0] - 1.2) & (q_anc[:, 0] <= t_max[0] + 1.2) &
        (q_anc[:, 1] >= t_min[1] - 1.2) & (q_anc[:, 1] <= t_max[1] + 1.2) &
        (q_anc[:, 2] >= z_floor_t - 0.14) & (q_anc[:, 2] <= t_max[2] + 0.08)
    )
    src_fit = source[roi] if int(roi.sum()) >= 120 else source

    # Prioritize non-floor structural points when both clouds have walls/platforms
    t_struct = target[target[:, 2] > z_floor_t + 0.05]
    s_struct = src_fit[(src_fit @ R0.T + t_anchored)[:, 2] > z_floor_t + 0.05]

    R, t = R0, t_anchored
    # Stage 1: structure-only coarse 3-DOF (XY+Yaw, tz locked to floor anchor!)
    if len(t_struct) >= 200 and len(s_struct) >= 60:
        try:
            tree_s = cKDTree(t_struct)
            R, t = align_points_4dof(
                s_struct, tree_s, float(guess_yaw), t_anchored,
                iters=35, min_matches=25, t_min=t_min, t_max=t_max, lock_z=True)
        except ValueError:
            R, t = R0, t_anchored

    # Stage 2: full low-band 4-DOF refinement (floor + structure weighted, tz bounded around floor anchor)
    tree = cKDTree(target)
    yaw_mid = math.atan2(R[1, 0], R[0, 0])
    R, t = align_points_4dof(
        src_fit, tree, yaw_mid, t,
        iters=iters, min_matches=min(80, max(10, len(src_fit) // 4)),
        t_min=t_min, t_max=t_max, lock_z=False, z_anchor=t_anchored[2], z_bound=0.16)

    q_final = src_fit @ R.T + t
    in_box = (
        (q_final[:, 0] >= t_min[0] + 0.05) & (q_final[:, 0] <= t_max[0] - 0.05) &
        (q_final[:, 1] >= t_min[1] + 0.05) & (q_final[:, 1] <= t_max[1] - 0.05)
    )
    eval_q = q_final[in_box] if int(in_box.sum()) >= 50 else q_final
    d, _ = tree.query(eval_q)
    return {'t_world_map': [float(v) for v in t], 'rpy_deg': [math.degrees(v) for v in matrix_rpy(R)],
            'residual_p50': float(np.percentile(d, 50)), 'residual_p90': float(np.percentile(d, 90)),
            'inlier_ratio_8cm': float((d < 0.08).mean())}
