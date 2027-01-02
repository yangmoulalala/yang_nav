"""mesh_io: field model loading for nav_terrain -> triangles (M, 3, 3) float64, metres, field frame.

Formats  .stl          binary or ascii
         .npz          V (N, 3), F (M, 3)   (tools/cad_map, drone parse_step output)
         .step / .stp  tessellated with OpenCASCADE (pip install cadquery-ocp); the raw tessellation is
                       cached under $XDG_CACHE_HOME/nav_terrain keyed by path, size, mtime, deflection
STEP coordinates are millimetres: p = (p_step_mm - offset_mm) / 1000.  RMUC2027_V1.0.0.step has the
field centre at offset_mm = (0, 1624.3, -1941): floor at z = 0 like field_collision.stl.
Triangle winding follows the outward face normal (reversed faces are flipped); surface_seg relies
on it to tell floors (up-facing) from ceilings.
"""
import hashlib
import os
import shutil
import subprocess
import tempfile
import time
from pathlib import Path

import numpy as np

STEP_SUFFIXES = ('.step', '.stp')
BLENDER_SUFFIXES = ('.blend', '.glb', '.gltf', '.obj', '.dae', '.fbx')
SUFFIXES = ('.stl', '.npz') + STEP_SUFFIXES + BLENDER_SUFFIXES


def _check_lfs(data, path):
    if data[:40].startswith(b'version https://git-lfs'):
        raise ValueError('%s is a Git LFS pointer; run: git lfs pull --include=%s' % (path, path))


def load_stl(path):
    data = Path(path).read_bytes()
    _check_lfs(data, path)
    if len(data) >= 84:
        n = int(np.frombuffer(data, np.uint32, 1, 80)[0])
        if 84 + 50 * n == len(data):
            rec = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
            return np.frombuffer(data, rec, n, 84)['v'].astype(np.float64)
    text = data.decode('ascii', errors='replace')
    if not text.lstrip().startswith('solid'):
        raise ValueError('not an STL file: %s' % path)
    v = [ln.split()[1:4] for ln in text.splitlines() if ln.strip().startswith('vertex')]
    if not v or len(v) % 3:
        raise ValueError('malformed ascii STL: %s' % path)
    return np.asarray(v, float).reshape(-1, 3, 3)


def load_npz(path):
    d = np.load(path)
    return d['V'].astype(np.float64)[d['F']]


def step_cache_path(path, deflection_mm):
    p = Path(path).resolve()
    st = p.stat()
    key = '%s|%d|%d|%.6f' % (p, st.st_size, int(st.st_mtime), deflection_mm)
    root = Path(os.environ.get('XDG_CACHE_HOME') or Path.home() / '.cache') / 'nav_terrain'
    return root / ('%s_%s.npz' % (p.stem, hashlib.sha1(key.encode()).hexdigest()[:16]))


def tessellate_step(path, deflection_mm=10.0, angular_rad=0.5, log=print):
    """STEP -> (V mm float32 [N, 3], F int32 [M, 3]) with outward winding."""
    try:
        from OCP.BRep import BRep_Tool
        from OCP.BRepMesh import BRepMesh_IncrementalMesh
        from OCP.IFSelect import IFSelect_RetDone
        from OCP.STEPControl import STEPControl_Reader
        from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
        from OCP.TopExp import TopExp_Explorer
        from OCP.TopLoc import TopLoc_Location
        from OCP.TopoDS import TopoDS
    except ImportError as e:
        raise ImportError('reading STEP needs OpenCASCADE: pip install cadquery-ocp') from e
    t0 = time.time()
    r = STEPControl_Reader()
    if r.ReadFile(str(path)) != IFSelect_RetDone:
        raise ValueError('cannot read STEP %s' % path)
    r.TransferRoots()
    shape = r.OneShape()
    log('STEP %s read in %.0f s, tessellating (deflection %.1f mm)' % (path, time.time() - t0, deflection_mm))
    BRepMesh_IncrementalMesh(shape, deflection_mm, False, angular_rad, True)
    Vs, Fs, nv = [], [], 0
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    _to_face = getattr(TopoDS, 'Face_s', None) or TopoDS.Face
    _triangulation = getattr(BRep_Tool, 'Triangulation_s', None) or BRep_Tool.Triangulation
    while ex.More():
        f = _to_face(ex.Current())
        loc = TopLoc_Location()
        tri = _triangulation(f, loc)
        if tri is not None and tri.NbTriangles():
            tr = loc.Transformation()
            n, m = tri.NbNodes(), tri.NbTriangles()
            P = np.empty((n, 3))
            for k in range(1, n + 1):
                p = tri.Node(k).Transformed(tr)
                P[k - 1] = (p.X(), p.Y(), p.Z())
            T = np.empty((m, 3), np.int64)
            for k in range(1, m + 1):
                T[k - 1] = tri.Triangle(k).Get()
            if f.Orientation() == TopAbs_REVERSED:
                T = T[:, [0, 2, 1]]
            Vs.append(P.astype(np.float32))
            Fs.append((T - 1 + nv).astype(np.int32))
            nv += n
        ex.Next()
    if not Fs:
        raise ValueError('STEP %s produced no triangles' % path)
    V, F = np.concatenate(Vs), np.concatenate(Fs)
    log('STEP tessellated: %d triangles in %.0f s' % (len(F), time.time() - t0))
    return V, F


def load_step(path, offset_mm=(0.0, 0.0, 0.0), deflection_mm=10.0, log=print):
    cache = step_cache_path(path, deflection_mm)
    if cache.is_file():
        d = np.load(cache)
        V, F = d['V'], d['F']
        log('STEP tessellation from cache %s' % cache)
    else:
        V, F = tessellate_step(path, deflection_mm, log=log)
        cache.parent.mkdir(parents=True, exist_ok=True)
        tmp = cache.with_name(cache.stem + '.tmp.npz')
        np.savez_compressed(tmp, V=V, F=F)
        tmp.replace(cache)
    V = (V.astype(np.float64) - np.asarray(offset_mm, float)) / 1000.0
    return V[F]


def _find_blender() -> str | None:
    for cand in (shutil.which('blender'), '/snap/bin/blender', '/usr/bin/blender'):
        if cand and Path(cand).is_file():
            return str(cand)
    return None


def _blender_cache_path(path: Path) -> Path:
    p = Path(path).resolve()
    st = p.stat()
    key = '%s|%d|%d|blender_v1' % (p, st.st_size, int(st.st_mtime))
    root = Path(os.environ.get('XDG_CACHE_HOME') or Path.home() / '.cache') / 'nav_terrain'
    return root / ('%s_%s.npz' % (p.stem, hashlib.sha1(key.encode()).hexdigest()[:16]))


def load_blender_mesh(path, log=print):
    """Load .blend / .glb / .gltf / .obj / .dae / .fbx via headless Blender -> triangles (M, 3, 3) float64 metres."""
    path = Path(path)
    cache = _blender_cache_path(path)
    if cache.is_file():
        d = np.load(cache)
        log('Blender mesh from cache %s (%d triangles)' % (cache, len(d['F'])))
        return d['V'].astype(np.float64)[d['F']]

    blender = _find_blender()
    if not blender:
        raise ImportError(f'reading {path.suffix} requires Blender (not found on PATH or /snap/bin/blender)')

    t0 = time.time()
    suffix = path.suffix.lower()
    with tempfile.TemporaryDirectory(prefix='nav_blend_') as tmpdir:
        out_npz = Path(tmpdir) / 'mesh.npz'
        script = Path(tmpdir) / 'export_tris.py'
        script.write_text(
            "import bpy, sys, numpy as np\n"
            "src = sys.argv[-2]\n"
            "dst = sys.argv[-1]\n"
            "suf = src.lower()\n"
            "if not suf.endswith('.blend'):\n"
            "    bpy.ops.wm.read_factory_settings(use_empty=True)\n"
            "    if suf.endswith(('.glb', '.gltf')):\n"
            "        bpy.ops.import_scene.gltf(filepath=src)\n"
            "    elif suf.endswith('.obj'):\n"
            "        bpy.ops.wm.obj_import(filepath=src)\n"
            "    elif suf.endswith('.fbx'):\n"
            "        bpy.ops.import_scene.fbx(filepath=src)\n"
            "    elif suf.endswith('.dae'):\n"
            "        bpy.ops.wm.collada_import(filepath=src)\n"
            "depsgraph = bpy.context.evaluated_depsgraph_get()\n"
            "Vs, Fs, nv = [], [], 0\n"
            "for obj in bpy.context.scene.objects:\n"
            "    if obj.type != 'MESH' or obj.hide_viewport:\n"
            "        continue\n"
            "    eval_obj = obj.evaluated_get(depsgraph)\n"
            "    mesh = eval_obj.to_mesh()\n"
            "    if mesh is None:\n"
            "        continue\n"
            "    try:\n"
            "        mesh.transform(eval_obj.matrix_world)\n"
            "        mesh.calc_loop_triangles()\n"
            "        if not mesh.loop_triangles:\n"
            "            continue\n"
            "        n_v = len(mesh.vertices)\n"
            "        v_arr = np.empty(n_v * 3, dtype=np.float32)\n"
            "        mesh.vertices.foreach_get('co', v_arr)\n"
            "        v_arr = v_arr.reshape(n_v, 3)\n"
            "        n_t = len(mesh.loop_triangles)\n"
            "        f_arr = np.empty(n_t * 3, dtype=np.int32)\n"
            "        mesh.loop_triangles.foreach_get('vertices', f_arr)\n"
            "        f_arr = f_arr.reshape(n_t, 3) + nv\n"
            "        Vs.append(v_arr)\n"
            "        Fs.append(f_arr)\n"
            "        nv += n_v\n"
            "    finally:\n"
            "        eval_obj.to_mesh_clear()\n"
            "if not Fs:\n"
            "    raise RuntimeError('no mesh triangles extracted from ' + src)\n"
            "V = np.concatenate(Vs, axis=0)\n"
            "F = np.concatenate(Fs, axis=0)\n"
            "np.savez_compressed(dst, V=V, F=F)\n"
            "print(f'EXPORTED_TRIS={len(F)} VERTS={len(V)}')\n",
            encoding='utf-8',
        )
        cmd = [blender, '--background']
        if suffix == '.blend':
            cmd.append(str(path))
        cmd.extend(['--python', str(script), '--', str(path), str(out_npz)])
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=180)
        if proc.returncode != 0 or not out_npz.is_file():
            raise RuntimeError(f'Blender failed on {path.name}: {proc.stderr[-600:] or proc.stdout[-600:]}')
        d = np.load(out_npz)
        V, F = d['V'], d['F']
        cache.parent.mkdir(parents=True, exist_ok=True)
        tmp_cache = cache.with_name(cache.stem + '.tmp.npz')
        np.savez_compressed(tmp_cache, V=V, F=F)
        tmp_cache.replace(cache)
    log('Blender extracted %d triangles from %s in %.1f s' % (len(F), path.name, time.time() - t0))
    return V.astype(np.float64)[F]


def add_perimeter_walls(tri, bounds=None, wall_height=0.50, wall_thickness=0.06, z_base=None):
    """Append solid outward-winding perimeter guardrail boxes around the arena XY bounds.

    Useful when official CAD models omit the 4 outer arena fences so prior_low.pcd, map_full.pcd,
    and terrain.bin include accurate physical outer walls for LiDAR matching & obstacle maps.
    """
    tri = np.asarray(tri, dtype=np.float64)
    if len(tri) == 0:
        return tri
    if bounds is None:
        xmin, xmax = float(tri[:, :, 0].min()), float(tri[:, :, 0].max())
        ymin, ymax = float(tri[:, :, 1].min()), float(tri[:, :, 1].max())
    else:
        xmin, xmax, ymin, ymax = [float(v) for v in bounds]
    if z_base is None:
        z_base = float(np.percentile(tri[:, :, 2], 1.0))
    else:
        z_base = float(z_base)
    z0 = z_base - 0.02
    z1 = z_base + float(wall_height)
    t = max(0.02, float(wall_thickness))

    boxes = [
        (xmin - t, xmax + t, ymin - t, ymin, z0, z1),  # South (-Y)
        (xmin - t, xmax + t, ymax, ymax + t, z0, z1),  # North (+Y)
        (xmin - t, xmin, ymin, ymax, z0, z1),          # West  (-X)
        (xmax, xmax + t, ymin, ymax, z0, z1),          # East  (+X)
    ]
    wall_tris = []
    for x0, x1, y0, y1, zb, zt in boxes:
        # 8 corners of axis-aligned box with outward-facing CCW winding
        c000 = [x0, y0, zb]; c100 = [x1, y0, zb]; c110 = [x1, y1, zb]; c010 = [x0, y1, zb]
        c001 = [x0, y0, zt]; c101 = [x1, y0, zt]; c111 = [x1, y1, zt]; c011 = [x0, y1, zt]
        quads = [
            (c001, c101, c111, c011),  # +Z top
            (c000, c010, c110, c100),  # -Z bottom
            (c000, c100, c101, c001),  # -Y face
            (c110, c010, c011, c111),  # +Y face
            (c010, c000, c001, c011),  # -X face
            (c100, c110, c111, c101),  # +X face
        ]
        for a, b, c, d in quads:
            wall_tris.append([a, b, c])
            wall_tris.append([a, c, d])
    return np.concatenate([tri, np.asarray(wall_tris, dtype=np.float64)], axis=0)


def load_mesh(path, step_offset_mm=(0.0, 0.0, 0.0), step_deflection_mm=10.0, log=print):
    """Any supported field model -> triangles (M, 3, 3) float64 in metres."""
    path = Path(path)
    suf = path.suffix.lower()
    if suf == '.stl':
        return load_stl(path)
    if suf == '.npz':
        return load_npz(path)
    if suf in STEP_SUFFIXES:
        return load_step(path, step_offset_mm, step_deflection_mm, log)
    if suf in BLENDER_SUFFIXES:
        return load_blender_mesh(path, log=log)
    raise ValueError('unsupported field model %s (expected %s)' % (path, ', '.join(SUFFIXES)))
