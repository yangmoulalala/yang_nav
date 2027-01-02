"""surface_project: surface patches + operator annotations (type, passability, direction, extent).

A project holds the height grid of one source (field model or prior cloud), its automatic
segmentation and the operator's work on top of it:
  owner   int32 [H, W]  patch id of every cell; starts as the segmentation and changes with
                        merge / grow / shrink / brush (the size correction)
  ann     {patch id: {'type': label id or -1 (not annotated), 'passable': bool,
                      'dir': map/field-frame angle in degrees or None (= geometric default)}}
Nothing is guessed: a new patch is not annotated.  Re-running the segmentation hands each new
patch the annotation of the old patch it overlaps most (> half of its cells); the extent edits are
replaced by the new segmentation.

A prior-cloud project (frame 'map') can be registered onto a field model or another cloud project,
p_reference = R p_map + t, and adopt the reference's patches and annotations. Annotated reference
surfaces define static terrain even under scanned objects. The scan remains separate for ICP.

Export: observed, unannotated or not-passable cells -> OBSTACLE; cells without a surface observation
-> UNKNOWN. Then terrain_export writes Nav2 maps, the direction field and zones.
"""
import math
from dataclasses import replace

import numpy as np
from scipy import ndimage

from nav_terrain.project_archive import FORMAT, load_project, save_project
from nav_terrain.project_history import ProjectHistory
from nav_terrain.registration import FieldProjection, extend_to_reference, icp, matrix_rpy
from nav_terrain import surface_seg as ss
from nav_terrain.terrain_map import (HARD_FORBIDDEN, OBSTACLE, UNKNOWN, SLOPE, STEP_HIGH, STEP_L1, STEP_L2, TUNNEL,
                         UNDULATION, DIRECTIONAL, TerrainMap, encode_angle)

UNSET = -1


def _overlapping_annotations(labels, previous, annotations):
    """Keep an annotation only when its previous patch owns a strict majority of a new patch."""
    if previous is None or not annotations:
        return {}
    overlap = (labels > 0) & (previous > 0)
    stride = int(previous.max()) + 1
    pairs, count = np.unique(labels[overlap].astype(np.int64) * stride + previous[overlap], return_counts=True)
    new_ids, old_ids = np.divmod(pairs, stride)
    majority = 2 * count > np.bincount(labels.ravel())[new_ids]
    return {int(new): dict(annotations[old]) for new, old in zip(new_ids[majority], old_ids[majority])
            if old in annotations}


class Project:
    def __init__(self, surf, params, frame, source='', source_transform=None):
        self.surf, self.params, self.frame, self.source = surf, params, frame, str(source)
        self.source_transform = dict(source_transform) if isinstance(source_transform, dict) else None
        self.seg = self.owner = None
        self.grad = None
        self.stats = {}
        self.ann = {}
        self.landmarks = {}
        self.match_yaw_deg = None
        self.reg = None
        self.reference_fill = np.zeros(surf.z.shape, dtype=bool)
        self.scan_surface = None
        self.history = ProjectHistory()

    # ------------------------------------------------------------------ construction
    @classmethod
    def from_mesh(cls, tri, params, source='', log=print, source_transform=None):
        st = dict(source_transform) if isinstance(source_transform, dict) else {'tx': 0.0, 'ty': 0.0, 'yaw_deg': 0.0}
        p = cls(ss.mesh_surface(tri, params, log), params, 'field', source, source_transform=st)
        p.segment(log=log)
        return p

    @classmethod
    def from_cloud(cls, points, params, source='', log=print, source_transform=None):
        st = dict(source_transform) if isinstance(source_transform, dict) else {'tx': 0.0, 'ty': 0.0, 'yaw_deg': 0.0}
        p = cls(ss.cloud_surface(points, params, log), params, 'map', source, source_transform=st)
        p.segment(log=log)
        return p

    @property
    def shape(self):
        return self.surf.z.shape

    def set_landmark(self, name, cell):
        if self.frame != 'map' or name not in ('home', 'target', 'match'):
            raise ValueError('定位标点只支持建图工程中的家、目标和匹配参考点')
        if cell is not None:
            if not isinstance(cell, (list, tuple)) or len(cell) != 2 or any(type(index) is not int for index in cell):
                raise ValueError('请选择地图上的格子')
            col, row = cell
            if not (0 <= col < self.shape[1] and 0 <= row < self.shape[0] and np.isfinite(self.surf.z[row, col])
                    and not self.reference_fill[row, col]):
                raise ValueError('标点必须位于地图已观测范围内')
        self.begin()
        if cell is None:
            self.landmarks.pop(name, None)
            if name == 'match':
                self.match_yaw_deg = None
        else:
            self.landmarks[name] = tuple(map(float, self.surf.centre(col, row)))
        self.commit()

    def set_match_yaw(self, degrees):
        if self.frame != 'map' or 'match' not in self.landmarks:
            raise ValueError('请先放置匹配参考点')
        if degrees is not None and (type(degrees) not in (int, float) or not -180 <= degrees <= 180):
            raise ValueError('参考点朝向必须是 -180 到 180 度之间的数值')
        self.begin()
        self.match_yaw_deg = degrees
        self.commit()

    def set_origin(self, origin_x, origin_y, x_axis_yaw_deg=0.0, log=print):
        """Re-frame the entire project so (origin_x, origin_y) becomes (0, 0) and
        x_axis_yaw_deg (CCW in current frame) becomes the new +X axis (right-handed, +Z up).

        Exact lossless grid transform for 0/90/180/270 deg; nearest-neighbor resample for arbitrary angles.
        """
        ox = float(origin_x)
        oy = float(origin_y)
        yaw_deg = float(x_axis_yaw_deg)
        if not (math.isfinite(ox) and math.isfinite(oy) and math.isfinite(yaw_deg)):
            raise ValueError('地图原点坐标与方向必须是有效数值')

        res = float(self.surf.resolution)
        ox0, oy0 = float(self.surf.origin[0]), float(self.surf.origin[1])
        h, w = self.shape
        theta = math.radians(yaw_deg)
        ct, st = math.cos(theta), math.sin(theta)

        def transform_pt(px, py):
            dx, dy = float(px) - ox, float(py) - oy
            return (ct * dx + st * dy, -st * dx + ct * dy)

        def rotate_grad(gx, gy):
            if gx is None or gy is None:
                return None, None
            ngx = (ct * gx + st * gy).astype(gx.dtype)
            ngy = (-st * gx + ct * gy).astype(gy.dtype)
            return ngx, ngy

        norm_deg = yaw_deg % 360.0
        nearest_90 = round(norm_deg / 90.0) % 4
        exact_90 = abs(((norm_deg - nearest_90 * 90.0 + 180.0) % 360.0) - 180.0) < 1e-4

        if exact_90:
            def xform_grid(arr):
                if arr is None:
                    return None
                if nearest_90 == 0:
                    return arr.copy()
                if nearest_90 == 1:  # +90 deg: x' = y - oy, y' = -(x - ox)
                    return np.ascontiguousarray(arr[:, ::-1].T)
                if nearest_90 == 2:  # 180 deg: x' = -(x - ox), y' = -(y - oy)
                    return np.ascontiguousarray(arr[::-1, ::-1])
                # 270 / -90 deg: x' = -(y - oy), y' = x - ox
                return np.ascontiguousarray(arr[::-1, :].T)

            if nearest_90 == 0:
                new_origin = (ox0 - ox, oy0 - oy)
            elif nearest_90 == 1:
                new_origin = (oy0 - oy, ox - (ox0 + w * res))
            elif nearest_90 == 2:
                new_origin = (ox - (ox0 + w * res), oy - (oy0 + h * res))
            else:
                new_origin = (oy - (oy0 + h * res), ox0 - ox)

            new_z = xform_grid(self.surf.z)
            new_cl = xform_grid(self.surf.clearance)
            new_gx, new_gy = rotate_grad(xform_grid(self.surf.gx), xform_grid(self.surf.gy))
            new_seg = xform_grid(self.seg)
            new_owner = xform_grid(self.owner)
            new_ref_fill = xform_grid(self.reference_fill)
            new_scan = None
            if self.scan_surface is not None:
                sgx, sgy = rotate_grad(xform_grid(self.scan_surface.gx), xform_grid(self.scan_surface.gy))
                new_scan = ss.Surface(xform_grid(self.scan_surface.z), res, new_origin,
                                      xform_grid(self.scan_surface.clearance), sgx, sgy)
        else:
            # Arbitrary angle: compute bounding box of valid cells (fallback to grid corners)
            valid = np.isfinite(self.surf.z)
            if valid.any():
                vr, vc = np.nonzero(valid)
                xs = ox0 + (vc.astype(np.float64) + 0.5) * res
                ys = oy0 + (vr.astype(np.float64) + 0.5) * res
                x_new = ct * (xs - ox) + st * (ys - oy)
                y_new = -st * (xs - ox) + ct * (ys - oy)
                xmin, xmax = float(x_new.min()) - res, float(x_new.max()) + res
                ymin, ymax = float(y_new.min()) - res, float(y_new.max()) + res
            else:
                corners = [transform_pt(x, y) for x in (ox0, ox0 + w * res) for y in (oy0, oy0 + h * res)]
                xmin = min(p[0] for p in corners)
                xmax = max(p[0] for p in corners)
                ymin = min(p[1] for p in corners)
                ymax = max(p[1] for p in corners)

            new_w = max(1, int(math.ceil((xmax - xmin) / res)))
            new_h = max(1, int(math.ceil((ymax - ymin) / res)))
            if new_w * new_h > 40_000_000:
                raise ValueError(f'变换后网格尺寸过大: {new_w}×{new_h}')
            new_origin = (xmin, ymin)

            gx_c = xmin + (np.arange(new_w, dtype=np.float64) + 0.5) * res
            gy_r = ymin + (np.arange(new_h, dtype=np.float64) + 0.5) * res
            XX, YY = np.meshgrid(gx_c, gy_r)
            # Inverse map: p_old = O + R(+theta) * p_new
            old_x = ox + ct * XX - st * YY
            old_y = oy + st * XX + ct * YY
            src_c = np.floor((old_x - ox0) / res).astype(np.int64)
            src_r = np.floor((old_y - oy0) / res).astype(np.int64)
            in_bounds = (src_c >= 0) & (src_c < w) & (src_r >= 0) & (src_r < h)
            sc = np.where(in_bounds, src_c, 0)
            sr = np.where(in_bounds, src_r, 0)

            def sample_grid(arr, fill_val):
                if arr is None:
                    return None
                out = np.full((new_h, new_w), fill_val, dtype=arr.dtype)
                out[in_bounds] = arr[sr[in_bounds], sc[in_bounds]]
                return out

            new_z = sample_grid(self.surf.z, np.nan)
            new_cl = sample_grid(self.surf.clearance, np.inf)
            new_gx, new_gy = rotate_grad(sample_grid(self.surf.gx, np.nan), sample_grid(self.surf.gy, np.nan))
            new_seg = sample_grid(self.seg, 0)
            new_owner = sample_grid(self.owner, 0)
            new_ref_fill = sample_grid(self.reference_fill, False)
            new_scan = None
            if self.scan_surface is not None:
                sgx, sgy = rotate_grad(sample_grid(self.scan_surface.gx, np.nan),
                                       sample_grid(self.scan_surface.gy, np.nan))
                new_scan = ss.Surface(sample_grid(self.scan_surface.z, np.nan), res, new_origin,
                                      sample_grid(self.scan_surface.clearance, np.inf), sgx, sgy)

        # Rotate explicit annotation directions, landmarks, and match_yaw_deg
        new_ann = {}
        for pid, entry in self.ann.items():
            b = dict(entry)
            if b.get('dir') is not None:
                b['dir'] = (float(b['dir']) - yaw_deg) % 360.0
            new_ann[pid] = b

        new_landmarks = {name: transform_pt(pt[0], pt[1]) for name, pt in self.landmarks.items()}
        if self.match_yaw_deg is not None:
            m_yaw = ((float(self.match_yaw_deg) - yaw_deg + 180.0) % 360.0) - 180.0
            self.match_yaw_deg = m_yaw

        self.surf = ss.Surface(new_z, res, new_origin, new_cl, new_gx, new_gy)
        self.scan_surface = new_scan
        self.seg = new_seg
        self.owner = new_owner
        self.reference_fill = new_ref_fill
        self.ann = new_ann
        self.landmarks = new_landmarks
        if isinstance(self.source_transform, dict):
            cur_tx = float(self.source_transform.get('tx', 0.0))
            cur_ty = float(self.source_transform.get('ty', 0.0))
            cur_yaw = float(self.source_transform.get('yaw_deg', 0.0))
            ntx, nty = transform_pt(cur_tx, cur_ty)
            nyaw = ((cur_yaw - yaw_deg + 180.0) % 360.0) - 180.0
            st_next = dict(self.source_transform)
            st_next.update(tx=float(ntx), ty=float(nty), yaw_deg=float(nyaw))
            self.source_transform = st_next
        self.reg = None
        self.grad = ss.cell_gradient(self.surf, self.params)
        self.history.clear()
        self.refresh()
        log('重设地图原点：原坐标 (%.3f, %.3f) 方向 %.1f° -> 新原点 (0, 0)，网格 %dx%d'
            % (ox, oy, yaw_deg, self.shape[1], self.shape[0]))
        return {
            'origin': list(self.surf.origin),
            'width': int(self.shape[1]),
            'height': int(self.shape[0]),
            'applied': {'x': ox, 'y': oy, 'yaw_deg': yaw_deg},
        }

    # ------------------------------------------------------------------ segmentation
    def segment(self, params=None, log=print):
        """(Re)run the segmentation; annotations move to the most-overlapping new patch."""
        if params is not None:
            self.params = params
        new, self.grad = ss.segment_with_gradient(self.surf, self.params)
        old_ann = self.ann
        ann = _overlapping_annotations(new, self.owner, old_ann)
        moved = len(ann)
        self._replace_patches(new, ann)
        log('分割出 %d 个面片%s' % (len(self.ids()), '，保留 %d 个标注（原有 %d 个）' % (moved, len(old_ann))
                                    if old_ann else ''))
        return moved

    def _replace_patches(self, labels, annotations):
        self.seg, self.owner, self.ann = labels, labels.copy(), annotations
        self.history.clear()
        self.refresh()

    def refresh(self):
        self.stats = ss.patch_stats(self.surf, self.owner, self.params)

    def ids(self):
        n = self.stats.get('n')
        return [] if n is None else [int(i) for i in np.nonzero(n > 0)[0] if i > 0]

    def info(self, pid):
        """Geometry of one patch (dict) or None."""
        s = self.stats
        if pid <= 0 or pid >= len(s['n']) or s['n'][pid] == 0:
            return None
        d = {k: float(v[pid]) for k, v in s.items()}
        d['groups'] = self.dir_groups(pid)[0]
        d['dirs'] = [g['az'] for g in d['groups']]
        d['multi'] = len(d['groups']) > 1
        if d['multi']:          # the whole-patch plane of a ring / ridge is ~flat: report the faces instead
            w = sum(g['area'] for g in d['groups'])
            d['incline'] = sum(g['incline'] * g['area'] for g in d['groups']) / w
        d['kind'] = 'slope' if d['incline'] >= self.params.flat_deg else 'plane'
        along = d['azimuth'] if d['kind'] == 'slope' and not d['multi'] else d['axis']
        d['length'], d['width'] = self.extent(pid, along)
        return d

    def dir_groups(self, pid):
        # uphill directions inside the patch seen from above -> (groups, (rows, cols, group per cell))
        gx, gy = self.grad
        return ss.slope_groups(gx, gy, self.owner == pid, self.surf.resolution, self.surf.origin,
                               self.params.flat_deg)

    def is_local(self, pid):
        # multi-direction slope (fortress hexagon ring, ridge) on the geometric direction: one per face
        a = self.a(pid)
        return a['dir'] is None and a['type'] in (SLOPE, UNSET) and len(self.dir_groups(pid)[0]) > 1

    def arrows(self, pid):
        # [(x, y, deg)]: one arrow per face of a multi-direction slope, else one
        i = self.info(pid)
        if i is None:
            return []
        if self.is_local(pid):
            off = 180.0 if self.a(pid).get('rev') else 0.0
            return [(g['cx'], g['cy'], (g['az'] + off) % 360.0) for g in i['groups']]
        return [(i['cx'], i['cy'], self.direction(pid))]

    def extent(self, pid, along_deg):
        r, c = np.nonzero(self.owner == pid)
        res = self.surf.resolution
        a = math.radians(along_deg)
        u = c * math.cos(a) + r * math.sin(a)
        v = -c * math.sin(a) + r * math.cos(a)
        return float((u.max() - u.min() + 1) * res), float((v.max() - v.min() + 1) * res)

    def neighbours(self, pid):
        return ss.neighbours(self.surf, self.owner, pid)

    def patch_at(self, col, row):
        h, w = self.shape
        return int(self.owner[row, col]) if 0 <= row < h and 0 <= col < w else 0

    # ------------------------------------------------------------------ annotation
    def a(self, pid):
        return self.ann.get(int(pid), {'type': UNSET, 'passable': True, 'dir': None, 'rev': False})

    def default_dir(self, pid, typ):
        """Geometric direction for a type: slope uphill, step lower -> higher, passage long axis."""
        i = self.info(pid)
        if i is None:
            return 0.0
        if typ in (STEP_L1, STEP_L2, STEP_HIGH):
            if i['step_w'] > 1e-6:
                return i['step_dir']
            nb = [(n, dz) for n, _, dz in self.neighbours(pid) if abs(dz) > self.params.jump / 2]
            if nb:                               # brushed step band: from the lower to the higher neighbour
                vx = sum(dz * (self.stats['cx'][n] - i['cx']) for n, dz in nb)
                vy = sum(dz * (self.stats['cy'][n] - i['cy']) for n, dz in nb)
                if abs(vx) + abs(vy) > 1e-9:
                    return math.degrees(math.atan2(vy, vx)) % 360.0
        if typ in (TUNNEL, UNDULATION) or i['kind'] == 'plane':
            return i['axis']
        return i['azimuth']

    def direction(self, pid):
        a = self.a(pid)
        if a['dir'] is not None:
            return a['dir']
        return (self.default_dir(pid, a['type']) + (180.0 if a.get('rev') else 0.0)) % 360.0

    def set_ann(self, pids, **kw):
        """kw: type=, passable=, dir= (None = geometric default)."""
        pids = [int(p) for p in pids if p > 0]
        if not pids:
            return 0
        self.begin()
        for p in pids:
            a = dict(self.a(p))
            if 'type' in kw and kw['type'] != a['type']:
                a['type'] = int(kw['type'])
                a['dir'], a['rev'] = None, False
            for k in ('passable', 'dir', 'rev'):
                if k in kw:
                    a[k] = kw[k]
            if a['type'] == UNSET and a['passable'] and a['dir'] is None and not a.get('rev'):
                self.ann.pop(p, None)
            else:
                self.ann[p] = a
        return self.commit()

    def flip_dir(self, pids):
        self.begin()
        for p in pids:
            a = dict(self.a(p))
            if a['dir'] is None:                     # geometric (possibly per-face) direction: reverse all
                a['rev'] = not a.get('rev', False)
            else:
                a['dir'] = (a['dir'] + 180.0) % 360.0
            self.ann[int(p)] = a
        return self.commit()

    # ------------------------------------------------------------------ extent (size correction)
    def merge(self, pids):
        """Join patches into the first annotated one (else the largest); -> resulting id."""
        pids = [int(p) for p in dict.fromkeys(pids) if p > 0]
        if len(pids) < 2:
            return pids[0] if pids else 0
        keep = next((p for p in pids if self.a(p)['type'] != UNSET), max(pids, key=lambda p: self.stats['n'][p]))
        self.begin()
        self.owner[np.isin(self.owner, pids)] = keep
        for p in pids:
            if p != keep:
                self.ann.pop(p, None)
        self.commit()
        return keep

    def _valid(self):
        return np.isfinite(self.surf.z)

    def grow(self, pid, cells=1):
        """Extend the patch by `cells` rings into the surrounding patches."""
        self.begin()
        m = self.owner == pid
        g = ndimage.binary_dilation(m, iterations=int(cells)) & self._valid()
        self.owner[g] = pid
        return self.commit()

    def shrink(self, pid, cells=1):
        """Give the outer `cells` rings of the patch to the patch next to each cell."""
        self.begin()
        for _ in range(int(cells)):
            m = self.owner == pid
            ring = m & ~ndimage.binary_erosion(m, border_value=1)
            other = np.where(m, 0, self.owner)
            near = ndimage.grey_dilation(other, size=(3, 3))
            take = ring & (near > 0)
            if not take.any() or take.sum() >= m.sum():
                break
            self.owner[take] = near[take]
        return self.commit()

    def paint(self, mask, pid):
        """Brush: hand cells to patch `pid` (0 -> a new patch).  -> patch id."""
        mask = np.asarray(mask, bool) & self._valid()
        if not mask.any():
            return pid
        src = 0
        if pid <= 0:                             # new patch: takes the annotation of the patch it was cut from
            pid = self.new_id()
            o = self.owner[mask]
            o = o[o > 0]
            src = int(np.bincount(o).argmax()) if o.size else 0
        self.begin()
        if src in self.ann:
            self.ann[pid] = dict(self.ann[src])
        self.owner[mask] = pid
        self.commit()
        return pid

    def new_id(self):
        return int(max(self.owner.max(), self.seg.max(), max(self.ann, default=0))) + 1

    def restore_cells(self, mask):
        # cells back to the automatic segmentation
        mask = np.asarray(mask, bool)
        self.begin()
        self.owner[mask] = self.seg[mask]
        return self.commit()

    def split_line(self, a, b, pids=None):
        """Cut along the cell line a -> b (col, row).  Every patch the line crosses completely (restricted to
        `pids` if given) falls apart into its pieces; the largest keeps the id, the others get new ids and
        a copy of the annotation.  -> ids of all pieces (empty: nothing was cut through)."""
        h, w = self.shape
        n = max(abs(b[0] - a[0]), abs(b[1] - a[1]), 1)
        k = np.arange(n + 1)
        cc = np.rint(a[0] + (b[0] - a[0]) * k / n).astype(np.int64)
        rr = np.rint(a[1] + (b[1] - a[1]) * k / n).astype(np.int64)
        ok = (rr >= 0) & (rr < h) & (cc >= 0) & (cc < w)
        line = np.zeros((h, w), bool)
        line[rr[ok], cc[ok]] = True
        line |= ndimage.binary_dilation(line, structure=np.array([[0, 0, 0], [0, 1, 1], [0, 0, 0]], bool))
        hit = [int(v) for v in np.unique(self.owner[line]) if v > 0]
        if pids:
            hit = [v for v in hit if v in set(int(x) for x in pids)]
        self.begin()
        out, nxt = [], self.new_id()
        for pid in hit:
            m = self.owner == pid
            comp, nc = ndimage.label(m & ~line)
            if nc < 2:
                continue
            size = np.bincount(comp.ravel())
            size[0] = 0
            big = int(np.argmax(size))
            on = m & line                       # line cells join the piece next to them
            _, (ir, ic) = ndimage.distance_transform_edt(comp == 0, return_indices=True)
            comp[on] = comp[ir[on], ic[on]]
            ids = [pid]
            for j in range(1, nc + 1):
                if j == big:
                    continue
                self.owner[m & (comp == j)] = nxt
                if pid in self.ann:
                    self.ann[nxt] = dict(self.ann[pid])
                ids.append(nxt)
                nxt += 1
            out += ids
        self.commit()
        return out

    def flood_level(self, seeds, tol=0.02, min_border=3):
        """Seeds plus every plane patch reachable through borders without a step (|dz| <= tol on at least
        min_border cells); stops at slopes, multi-direction patches and patches annotated differently."""
        s = self.stats
        flat = (s['incline'] < self.params.flat_deg) & (s['n'] > 0)
        a, b, cnt, cont = ss.adjacency(self.surf, self.owner, tol)
        keep = cont >= min_border
        nb = {}
        for x, y in zip(a[keep].tolist(), b[keep].tolist()):
            nb.setdefault(x, []).append(y)
            nb.setdefault(y, []).append(x)
        seeds = [int(x) for x in seeds if x > 0]
        types = {self.a(x)['type'] for x in seeds}
        seen, todo = set(seeds), list(seeds)
        while todo:
            x = todo.pop()
            for y in nb.get(x, ()):
                if y in seen or not flat[y] or self.a(y)['type'] not in types | {UNSET}:
                    continue
                seen.add(y)
                todo.append(y)
        return seeds + sorted(seen - set(seeds))

    def reset_extent(self, pids):
        """Cells of these patches and cells they took over go back to the segmentation."""
        pids = [int(p) for p in pids]
        self.begin()
        m = np.isin(self.owner, pids) | np.isin(self.seg, pids)
        self.owner[m] = self.seg[m]
        return self.commit()

    # ------------------------------------------------------------------ undo
    def begin(self):
        self.history.begin(self)

    def commit(self):
        return self.history.commit(self)

    def undo(self):
        return self.history.undo(self)

    def redo(self):
        return self.history.redo(self)

    # ------------------------------------------------------------------ registration / transfer
    def measured_surface(self):
        if self.scan_surface is not None:
            return self.scan_surface
        if not self.reference_fill.any():
            return self.surf
        return replace(self.surf, z=np.where(self.reference_fill, np.nan, self.surf.z),
                       clearance=np.where(self.reference_fill, np.inf, self.surf.clearance))

    def register_to(self, field_proj, guess_xyz, guess_yaw_deg, log=print):
        if self.frame != 'map' or field_proj.frame not in ('field', 'map'):
            raise ValueError('register a prior-cloud project onto a field model or cloud project')
        tgt = ss.surface_points(field_proj.surf, field_proj.params)
        src = ss.surface_points(self.measured_surface(), self.params, max_points=200000)
        self.reg = icp(tgt, src, guess_xyz, math.radians(guess_yaw_deg))
        self.reg['reference_frame'] = field_proj.frame
        log('配准：t %s，rpy %s°，残差 p50 %.3f / p90 %.3f m，内点 %.0f %%'
            % (np.round(self.reg['t_world_map'], 3).tolist(), np.round(self.reg['rpy_deg'], 2).tolist(),
               self.reg['residual_p50'], self.reg['residual_p90'], 100 * self.reg['inlier_ratio_8cm']))
        return self.reg

    def field_lookup(self, field_proj, grid=None):
        """Field patch id (or a value of another field grid) under the centre of every cell of this
        (map-frame) project; 0 / NaN outside the field grid."""
        projection = FieldProjection(self.surf, field_proj.surf, self.reg)
        return projection.sample(field_proj.owner, 0) if grid is None else projection.sample(grid, np.nan)

    def adopt_from(self, field_proj, log=print):
        """Replace this project's patches by the reference's (same ids) and copy its annotations.

        Annotated reference patches supply static geometry on both observed and missing ground.
        Unannotated model geometry may fill gaps but does not replace observed heights.
        Cells outside the reference get no patch (obstacle on export). Directions are rotated into the map frame; a
        multi-direction slope on its geometric direction stays per face.  Like a re-segmentation this
        resets the undo history and the 'restore' extent (now the model patches)."""
        if self.reg is None:
            raise ValueError('register first')
        before = len(self.ids())
        field = field_proj.surf
        annotated = [pid for pid, entry in field_proj.ann.items() if entry['type'] != UNSET or not entry['passable']]
        eligible = np.isfinite(field.z) & (field_proj.owner > 0 if field_proj.frame == 'field' else np.isin(field_proj.owner, annotated))
        measured, _ = extend_to_reference(self.measured_surface(), field, eligible, self.reg)
        projection = FieldProjection(measured, field, self.reg)
        look = projection.sample(field_proj.owner, 0)
        look[~np.isfinite(projection.map_height)] = 0
        hole = ~np.isfinite(measured.z) & projection.sample(eligible, False) & (look > 0)
        use_reference = hole | np.isin(look, annotated)
        clearance = projection.sample(field.clearance, np.nan) / projection.rotation[2, 2]
        surface = replace(measured, z=np.where(use_reference, projection.map_height, measured.z).astype(measured.z.dtype),
                          clearance=np.where(use_reference, clearance, measured.clearance).astype(measured.clearance.dtype))
        look[~np.isfinite(surface.z)] = 0
        yaw = math.degrees(matrix_rpy(projection.rotation)[2])
        present = set(np.unique(look))
        ann = {}
        for fp, a in field_proj.ann.items():
            if fp not in present:
                continue
            b = dict(a)
            if a['type'] in DIRECTIONAL and not field_proj.is_local(fp):
                b['dir'], b['rev'] = (field_proj.direction(fp) - yaw) % 360.0, False
            ann[fp] = b
        self.surf = surface
        self.scan_surface = measured
        self.reference_fill = hole
        self.grad = ss.cell_gradient(surface, self.params)
        self._replace_patches(look.astype(np.int32), ann)
        log('采用参考面片：%d 个点云面片 -> %d 个参考面片，%d 个标注（参考共 %d 个）'
            % (before, len(self.ids()), len(ann), len(field_proj.ann)))
        return len(ann)

    # ------------------------------------------------------------------ output
    def label_grids(self):
        """-> terrain (annotated, -1 = not annotated), direction code, passable (bool) [H, W]."""
        L = int(self.owner.max()) + 1
        typ = np.full(L, UNSET, np.int16)
        pas = np.ones(L, bool)
        dcode = np.zeros(L, np.uint8)
        for p, a in self.ann.items():
            if p < L:
                typ[p], pas[p] = a['type'], bool(a['passable'])
                if a['type'] in DIRECTIONAL:
                    dcode[p] = encode_angle(math.radians(self.direction(p)))
        typ[0] = UNSET
        dgrid = dcode[self.owner]
        for p, a in self.ann.items():
            if p < L and a['type'] == SLOPE and self.is_local(p):
                groups, (r, c, asg) = self.dir_groups(p)
                off = 180.0 if a.get('rev') else 0.0
                codes = np.array([encode_angle(math.radians(g['az'] + off)) for g in groups], np.uint8)
                k = asg >= 0
                dgrid[r[k], c[k]] = codes[asg[k]]
        return typ[self.owner], dgrid, pas[self.owner]

    def terrain_map(self):
        typ, dcode, pas = self.label_grids()
        valid = self._valid()
        terrain = np.where(typ >= 0, typ, OBSTACLE).astype(np.uint8)      # not annotated = physical obstacle
        terrain[~pas & valid & (typ != HARD_FORBIDDEN)] = OBSTACLE
        terrain[valid & (typ == HARD_FORBIDDEN)] = HARD_FORBIDDEN          # explicit non-erasable hard forbidden
        terrain[~valid] = UNKNOWN
        direction = np.where(np.isin(terrain, list(DIRECTIONAL)), dcode, 0).astype(np.uint8)
        m = TerrainMap(terrain, direction, self.surf.resolution, tuple(self.surf.origin),
                       elevation=self.surf.z.astype(np.float32), clearance=self.surf.clearance.astype(np.float32))
        m.extra['frame'] = self.frame
        if self.reference_fill.any():
            m.extra['reference_filled_cells'] = int(self.reference_fill.sum())
        if self.landmarks:
            m.extra['landmarks'] = self.landmarks.copy()
        if self.match_yaw_deg is not None:
            m.extra['match_yaw_deg'] = self.match_yaw_deg
        m.extra['source'] = 'surface_studio %s' % self.source
        if self.reg is not None:
            m.extra['registration'] = dict(self.reg)
        if isinstance(self.source_transform, dict):
            m.extra['source_transform'] = dict(self.source_transform)
        return m, {'unannotated_cells': int((valid & (typ < 0)).sum()),
                    'blocked_cells': int((valid & ((~pas) | (typ == HARD_FORBIDDEN))).sum()),
                    'hard_forbidden_cells': int((valid & (typ == HARD_FORBIDDEN)).sum()),
                    'no_data_cells': int((~valid).sum()),
                    'unknown_cells': int((~valid).sum()), 'reference_filled_cells': int(self.reference_fill.sum())}

    def export(self, out, cfg=None):
        from nav_terrain import terrain_export as tx
        m, rep = self.terrain_map()
        if cfg is None:
            cfg = tx.ExportConfig(speed_limits={'tunnel': 35, 'slope': 60, 'undulation': 50})
        return tx.export(m, out, cfg, source=self.source or 'surface_studio',
                         metadata={**rep, 'frame': self.frame})

    # ------------------------------------------------------------------ files
    def save(self, path):
        save_project(self, path)

    @classmethod
    def load(cls, path):
        p = load_project(cls, path)
        p.grad = ss.cell_gradient(p.surf, p.params)
        p.refresh()
        return p
