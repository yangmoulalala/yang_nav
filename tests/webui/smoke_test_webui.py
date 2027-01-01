#!/usr/bin/env python3
"""Live HTTP & interactive terrain editor smoke test for yang_nav v2 WebUI."""
from __future__ import annotations

import json
import os
import subprocess
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def main() -> int:
    port = int(os.environ.get("WEBUI_SMOKE_PORT", "18088"))
    env = os.environ.copy()
    env.pop("ROS_LOCALHOST_ONLY", None)
    env.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET")
    shm_xml = ROOT / "config" / "fastdds_shm.xml"
    if shm_xml.is_file():
        env.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE", str(shm_xml))
    env["PYTHONPATH"] = str(ROOT) + (":" + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
    nav_cfg_path = ROOT / "config" / "navigation.yaml"
    orig_nav_cfg = nav_cfg_path.read_text(encoding="utf-8") if nav_cfg_path.is_file() else None
    proc = subprocess.Popen(
        [sys.executable, "-m", "tools.web_ui.server", "--host", "127.0.0.1", "--port", str(port)],
        cwd=str(ROOT),
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        ready = False
        for _ in range(40):
            if proc.poll() is not None:
                out, err = proc.communicate(timeout=2)
                print(f"WebUI server exited prematurely ({proc.returncode}):\n{out}\n{err}", file=sys.stderr)
                return 1
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/v2/state", timeout=1) as r:
                    if r.status == 200:
                        ready = True
                        break
            except Exception:
                time.sleep(0.2)
        if not ready:
            print("WebUI server did not become ready within 8s", file=sys.stderr)
            return 1

        # Verify pure Chinese 5-tab UI, click-drag initial pose (no numeric pose-x/y/yaw inputs!),
        # pure mapping mode + save map, offline optimizer, auto-record, no landmarks/udev
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/", timeout=5) as r:
            html = r.read().decode("utf-8")
            assert r.status == 200
            assert "总览与定位匹配" in html and "三色低空匹配叠加图" in html
            assert "离线地图优化" in html and "自动日志与录包" in html
            assert "启动导航系统" in html
            assert "启动 SimMaster 仿真" not in html and "启动 Gazebo 仿真" not in html and "启动轻量仿真" not in html
            assert 'id="sim-arena-select"' not in html and 'data-ql-env=' not in html and 'data-ql-venue=' not in html
            assert "一键启动录包回放" in html
            assert 'class="telem-grid"' in html and 'id="ov-pose-x"' in html and 'id="ov-cmd-vx"' in html and 'id="ov-goal-x"' in html
            assert 'id="cfg-qp-obs-z"' in html and 'id="cfg-qp-match-z"' in html and 'id="cfg-qp-max-vel"' in html
            for removed in (
                'id="fsm-svg"', 'id="btn-goal-1"', 'id="btn-goal-2"', 'id="btn-start-nav"',
                'id="qp-status-pill"', 'id="qp-obs-z"', 'id="qp-match-z"', 'id="qp-max-vel"',
                "测试目标：敌方对角", "测试目标：场中 / 洞口", "重置回出生点",
                "RMUL 竞赛", "RMUC 竞赛", "自建场地实测 (2m/s)", "无先验直跑 / 纯建图",
            ):
                assert removed not in html, f"Removed redundant element still in index.html: {removed}"
            assert "地图点选/拖拽设初值" in html
            assert 'id="pose-x"' not in html and 'id="pose-y"' not in html and 'id="pose-yaw"' not in html
            assert "实时建图模式与保存建图" in html and "立即保存建图到 maps/" in html
            assert "地形标注工作台" in html
            assert "terrain-canvas" in html and "patch-type" in html and "patch-list" in html
            assert "landmark-tools" not in html and "放置出发点" not in html and "参考点朝向" not in html
            assert "雷达与外参" not in html and "udev" not in html.lower()
            assert "一键保存并导出地图" in html and "保存并去地形标注" in html
            assert 'data-ql-intent="match"' in html and 'data-ql-intent="mapping"' in html and 'data-ql-intent="direct"' in html
            print(f"[PASS] GET / -> 200 ({len(html)} chars, map-driven unified quick-launch, click-drag pose, mapping/save UI, 5-tab pure Chinese)")

        # Static audit: verify EVERY onclick/onchange function in index.html exists in v2.js!
        import re, shutil
        v2js = (ROOT / "tools/web_ui/static/v2.js").read_text(encoding="utf-8")
        defined_fns = set(re.findall(r"(?:async\s+)?function\s+([A-Za-z_][A-Za-z0-9_]*)\s*\(", v2js))
        defined_fns |= set(re.findall(r"const\s+([A-Za-z_][A-Za-z0-9_]*)\s*=", v2js))
        called_fns = set(re.findall(r'on(?:click|change)="([A-Za-z_][A-Za-z0-9_]*)\(', html))
        missing_fns = sorted(called_fns - defined_fns)
        assert not missing_fns, f"Broken HTML button/option handlers not in v2.js: {missing_fns}"
        print(f"[PASS] Audited all {len(called_fns)} HTML onclick/onchange handlers -> 100% bound in v2.js")

        def post_json(path: str, payload: dict):
            req = urllib.request.Request(
                f"http://127.0.0.1:{port}{path}",
                data=json.dumps(payload).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=8) as resp:
                return resp.status, json.loads(resp.read().decode("utf-8"))

        # Verify persistent quick_params API (obs_z_max_m + match_z_max_m + max_vel_xy_mps)
        st_code, qp_set = post_json("/api/v2/quick_params", {"obs_z_max_m": 0.30, "match_z_max_m": 0.80, "max_vel_xy_mps": 2.0})
        assert st_code == 200 and abs(qp_set["quick_params"]["obs_z_max_m"] - 0.30) < 1e-3
        assert abs(qp_set["quick_params"]["match_z_max_m"] - 0.80) < 1e-3
        assert abs(qp_set["quick_params"]["max_vel_xy_mps"] - 2.0) < 1e-3
        st_code, qp_rst = post_json("/api/v2/quick_params", {"obs_z_max_m": 0.21, "match_z_max_m": 0.50, "max_vel_xy_mps": 2.2})
        assert st_code == 200 and abs(qp_rst["quick_params"]["obs_z_max_m"] - 0.21) < 1e-3
        assert abs(qp_rst["quick_params"]["match_z_max_m"] - 0.50) < 1e-3
        assert abs(qp_rst["quick_params"]["max_vel_xy_mps"] - 2.2) < 1e-3
        print("[PASS] POST /api/v2/quick_params obs_z_max_m, match_z_max_m & max_vel_xy_mps persisted and restored")

        # Verify persistent auto_record toggle API (False -> True)
        for enabled in (False, True):
            st_code, res = post_json("/api/v2/auto_record", {"enabled": enabled})
            assert st_code == 200 and res.get("auto_record") is enabled
        print("[PASS] POST /api/v2/auto_record toggle False->True persisted")

        # Verify parameter presets (no_prior -> open_debug -> tunnel_strict)
        st_code, pr_np = post_json("/api/v2/preset", {"preset": "no_prior"})
        assert st_code == 200 and pr_np["switches"]["use_prior_terrain_map"] is False
        assert abs(pr_np["quick_params"]["max_vel_xy_mps"] - 2.0) < 1e-3
        assert abs(pr_np["quick_params"]["obs_z_max_m"] - 0.45) < 1e-3
        st_code, pr_cust = post_json("/api/v2/preset", {"preset": "open_debug"})
        assert st_code == 200 and pr_cust["switches"]["allow_free_prior_ray_clear"] is True
        st_code, pr_tun = post_json("/api/v2/preset", {"preset": "tunnel_strict"})
        assert st_code == 200 and pr_tun["switches"]["use_prior_terrain_map"] is True
        assert pr_tun["switches"]["allow_free_prior_ray_clear"] is False
        assert abs(pr_tun["quick_params"]["max_vel_xy_mps"] - 2.2) < 1e-3
        assert abs(pr_tun["quick_params"]["obs_z_max_m"] - 0.21) < 1e-3
        print("[PASS] POST /api/v2/preset no_prior, open_debug (free_prior_clear=True) & tunnel_strict (False) verified")

        # Verify save_current_map + one-click auto_terrain on a Z-shifted (+0.31m) synthetic scanned room
        # (reproduces RMUC elevated-deck Z pollution!) + in-place set_origin & export without nested folder
        tmp_room = ROOT / "maps/custom/_smoke_unfamiliar_room"
        try:
            sys.path.insert(0, str(ROOT / "src/navigation/nav_terrain"))
            import numpy as np
            from nav_terrain.point_cloud import read_pcd
            from nav_terrain.terrain_v2 import _write_pcd_xyz_binary
            z_bias = 0.31
            xs, ys = np.meshgrid(np.arange(0.0, 5.0, 0.05), np.arange(0.0, 4.0, 0.05))
            floor_pts = np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, z_bias)])
            # Duplicate floor slightly within 1cm for 2-point cloud_surface support
            floor_pts2 = floor_pts + np.array([0.0, 0.0, 0.01])
            # Perimeter walls (z=z_bias + 0.15..0.45)
            wx = np.arange(0.0, 5.0, 0.05)
            wall_s = np.vstack([np.column_stack([wx, np.zeros_like(wx), np.full_like(wx, z_bias + z)]) for z in (0.15, 0.30, 0.45)])
            wall_n = np.vstack([np.column_stack([wx, np.full_like(wx, 4.0), np.full_like(wx, z_bias + z)]) for z in (0.15, 0.30, 0.45)])
            # Homemade 250mm cardboard tunnel roof over x in [2.2, 2.7], y in [2.5, 3.4]
            tx, ty = np.meshgrid(np.arange(2.2, 2.7, 0.05), np.arange(2.5, 3.4, 0.05))
            roof_pts = np.column_stack([tx.ravel(), ty.ravel(), np.full(tx.size, z_bias + 0.25)])
            room_pts = np.vstack([floor_pts, floor_pts2, wall_s, wall_n, roof_pts])
            tmp_room.mkdir(parents=True, exist_ok=True)
            _write_pcd_xyz_binary(tmp_room / "map_full.pcd", room_pts)
            st_code, at_res = post_json("/api/v2/map/auto_terrain", {"map_dir": "maps/custom/_smoke_unfamiliar_room"})
            assert st_code == 200 and at_res.get("ok") is True
            assert abs(float(at_res["z_floor_m"])) < 0.02, f"Expected z_floor normalized to 0, got {at_res['z_floor_m']}"
            assert at_res["flat_cells"] > 2000 and at_res["obstacle_cells"] > 50 and at_res["tunnel_cells"] > 20
            assert (tmp_room / "terrain.bin").is_file() and (tmp_room / "auto_terrain.surf.npz").is_file()
            assert (tmp_room / "prior_low.pcd").is_file()
            prior_arr = read_pcd(tmp_room / "prior_low.pcd")
            assert len(prior_arr) > 50 and float(prior_arr[:, 2].min()) >= 0.075, (
                f"Floor leaked into prior_low.pcd! min_z={float(prior_arr[:, 2].min()):.3f}"
            )
            # Open auto_terrain.surf.npz -> set_origin -> export in-place -> verify no nested dir & synced origin/prior
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/terrain", timeout=5) as r:
                t_init = json.loads(r.read().decode("utf-8"))
            st_code, to_res = post_json("/api/terrain/open", {
                "revision": t_init["revision"],
                "source": "maps/custom/_smoke_unfamiliar_room/auto_terrain.surf.npz",
                "target": "map",
                "params": {},
            })
            assert st_code == 200
            orig_origin = list(to_res["state"]["project"]["origin"])
            trev = to_res["state"]["revision"]
            st_code, tso_res = post_json("/api/terrain/set_origin", {
                "revision": trev, "x": 1.0, "y": 1.0, "yaw_deg": 0.0,
            })
            assert st_code == 200
            trev = tso_res["state"]["revision"]
            st_code, texp_res = post_json("/api/terrain/save_and_export", {
                "revision": trev,
                "output": "maps/custom/_smoke_unfamiliar_room",
                "save_output": "maps/custom/_smoke_unfamiliar_room/auto_terrain.surf.npz",
                "auto_select": True,
            })
            assert st_code == 200 and texp_res.get("output") == "maps/custom/_smoke_unfamiliar_room"
            assert not (tmp_room / "auto_terrain_terrain").exists(), "Unexpected nested auto_terrain_terrain folder!"
            tmeta = json.loads((tmp_room / "terrain.json").read_text(encoding="utf-8"))
            assert abs((tmeta["origin"][0] - orig_origin[0]) - (-1.0)) < 0.06, f"origin shift X wrong: {orig_origin} -> {tmeta['origin']}"
            assert abs((tmeta["origin"][1] - orig_origin[1]) - (-1.0)) < 0.06, f"origin shift Y wrong: {orig_origin} -> {tmeta['origin']}"
            prior_after = read_pcd(tmp_room / "prior_low.pcd")
            assert len(prior_after) > 50 and float(prior_after[:, 2].min()) >= 0.075
            assert float(prior_after[:, 0].min()) < -0.5, "prior_low.pcd was not transformed by set_origin!"
            # Verify map-driven quick_launch (start=False) across direct / mapping / match
            st_code, ql_d = post_json("/api/v2/quick_launch", {
                "intent": "direct", "start": False,
            })
            assert st_code == 200 and ql_d["intent"] == "direct"
            st_code, ql_m = post_json("/api/v2/quick_launch", {
                "intent": "mapping", "start": False,
            })
            assert st_code == 200 and ql_m["switches"]["use_prior_terrain_map"] is False
            st_code, ql_match = post_json("/api/v2/quick_launch", {
                "intent": "match",
                "map_dir": "maps/custom/_smoke_unfamiliar_room", "start": False,
            })
            assert st_code == 200 and ql_match["switches"]["use_prior_terrain_map"] is True
            assert ql_match["arena"]["name"] == "smoke_unfamiliar_room"
            # Verify terrain_overlay reports NO false-positive frame_mismatch!
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/v2/terrain_overlay", timeout=5) as r:
                ov_after = json.loads(r.read().decode("utf-8"))
                assert ov_after.get("frame_mismatch") is False, f"False frame_mismatch: {ov_after.get('frame_mismatch_msg')}"
            # Verify select_map auto re-enables use_prior_terrain_map even if previously in pure-mapping mode
            post_json("/api/v2/mapping_mode", {"enabled": True})
            st_code, sel_res = post_json("/api/v2/select_map", {"map_dir": "maps/custom/_smoke_unfamiliar_room"})
            assert st_code == 200 and sel_res["current"]["name"] == "smoke_unfamiliar_room"
            assert sel_res["switches"]["use_prior_terrain_map"] is True
            print(f"[PASS] POST /api/v2/map/auto_terrain + Z-norm + floor-strip + in-place set_origin/export -> "
                  f"(flat={at_res['flat_cells']}, obs={at_res['obstacle_cells']}, tunnel={at_res['tunnel_cells']}, "
                  f"prior_min_z={float(prior_after[:, 2].min()):.3f})")
        finally:
            shutil.rmtree(tmp_room, ignore_errors=True)

        # Verify pure mapping mode toggle & switch persistence (True -> False)
        st_code, r_on = post_json("/api/v2/mapping_mode", {"enabled": True})
        assert st_code == 200 and r_on.get("mapping_mode") is True
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/v2/state", timeout=5) as r:
            s1 = json.loads(r.read().decode("utf-8"))
            assert s1.get("mapping_mode") is True and s1["switches"]["use_prior_terrain_map"] is False
        st_code, r_off = post_json("/api/v2/mapping_mode", {"enabled": False})
        assert st_code == 200 and r_off.get("mapping_mode") is False
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/v2/state", timeout=5) as r:
            s2 = json.loads(r.read().decode("utf-8"))
            assert s2.get("mapping_mode") is False and s2["switches"]["use_prior_terrain_map"] is True
        # Verify decoupled mid_match_relocalization switch persists & stays independent of mapping_mode
        st_code, r_mdr_on = post_json("/api/v2/switches", {"mid_match_relocalization": True})
        assert st_code == 200 and r_mdr_on["switches"]["mid_match_relocalization"] is True
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/v2/state", timeout=5) as r:
            s_mdr = json.loads(r.read().decode("utf-8"))
            assert s_mdr["switches"]["mid_match_relocalization"] is True
        st_code, r_mdr_off = post_json("/api/v2/switches", {"mid_match_relocalization": False})
        assert st_code == 200 and r_mdr_off["switches"]["mid_match_relocalization"] is False
        print("[PASS] POST /api/v2/mapping_mode & /api/v2/switches (incl. mid_match_relocalization) persisted")

        # Verify save_current_map API (saves cleanly into maps/custom/<name>/ without duplicate map.pcd)
        tmp_sess = ROOT / "logs/_smoke_map_session"
        tmp_auto = tmp_sess / "auto_map"
        prior_src = ROOT / "maps/rmul/RMUL2027_3V3_V1.0.0_terrain/prior_low.pcd"
        saved_dir = ROOT / "maps/custom/smoke_saved_map"
        if prior_src.is_file():
            tmp_auto.mkdir(parents=True, exist_ok=True)
            shutil.copy2(prior_src, tmp_auto / "prior_low.pcd")
            shutil.copy2(prior_src, tmp_auto / "map_full.pcd")
            try:
                st_code, r_save = post_json("/api/v2/map/save_current", {
                    "name": "smoke_saved_map",
                    "session": "_smoke_map_session",
                })
                assert st_code == 200 and r_save.get("ok") is True and r_save.get("points", 0) > 1000
                assert r_save.get("map_dir") == "maps/custom/smoke_saved_map"
                assert (saved_dir / "prior_low.pcd").is_file() and (saved_dir / "map_full.pcd").is_file()
                assert not (saved_dir / "map.pcd").exists(), "Duplicate legacy map.pcd must not be created!"
                print(f"[PASS] POST /api/v2/map/save_current -> {r_save['pcd_path']} ({r_save['points']} pts, no duplicate map.pcd)")
            finally:
                shutil.rmtree(tmp_sess, ignore_errors=True)
                shutil.rmtree(saved_dir, ignore_errors=True)

        # Verify loc/action & nav/action commands (clear_auto_map, flush_auto_map, apply_pose, trigger_match, set_goal, clear_goal)
        for act in (
            {"action": "apply_pose", "x": 1.25, "y": 6.75, "yaw": 0.0},
            {"action": "trigger_match", "x": 1.25, "y": 6.75, "yaw": 0.0, "auto_apply": True},
            {"action": "apply_candidate"},
            {"action": "reset_spawn"},
            {"action": "clear_auto_map"},
            {"action": "flush_auto_map"},
        ):
            st_code, _ = post_json("/api/v2/loc/action", act)
            assert st_code == 200
        for act in (
            {"action": "set_goal", "x": 10.5, "y": 6.8},
            {"action": "clear_goal"},
        ):
            st_code, _ = post_json("/api/v2/nav/action", act)
            assert st_code == 200
        print("[PASS] All /api/v2/loc/action & /api/v2/nav/action buttons verified -> 200")

        get_endpoints = [
            ("/v2.css", "text/css"),
            ("/v2.js", "javascript"),
            ("/terrain.js", "javascript"),
            ("/api/v2/state", "application/json"),
            ("/api/v2/configs", "application/json"),
            ("/api/v2/maps_catalog", "application/json"),
            ("/api/v2/terrain_overlay", "application/json"),
            ("/api/v2/terrain_catalog", "application/json"),
            ("/api/v2/reports", "application/json"),
            ("/api/v2/logs", "application/json"),
            ("/api/v2/replay_bags", "application/json"),
            ("/api/v2/diag_export", "application/zip"),
            ("/api/v2/prior_preview", "application/json"),
            ("/api/terrain", "application/json"),
        ]
        for ep, expect_ct in get_endpoints:
            url = f"http://127.0.0.1:{port}{ep}"
            with urllib.request.urlopen(url, timeout=5) as r:
                body = r.read()
                ct = r.headers.get("Content-Type", "")
                assert r.status == 200, f"{ep} status={r.status}"
                assert expect_ct in ct, f"{ep} ct={ct}"
                if "json" in expect_ct:
                    data = json.loads(body.decode("utf-8"))
                    assert isinstance(data, dict), f"{ep} non-dict json"
                    if ep == "/api/v2/configs":
                        assert set(data.keys()) == {"hardware", "navigation", "system"}, f"unexpected configs keys: {data.keys()}"
                    print(f"[PASS] GET {ep} -> 200 ({len(body)}B, keys={list(data.keys())[:6]})")
                else:
                    assert len(body) > 50, f"{ep} body too small"
                    print(f"[PASS] GET {ep} -> 200 ({len(body)}B, {ct})")

        # Verify P0-8 fix: /api/terrain/project-preview returns image/png + X-Terrain-Preview header!
        surf_npz = ROOT / "maps/rmul/RMUL2027_3V3_V1.0.0.surf.npz"
        if surf_npz.is_file():
            qprev = urllib.parse.urlencode({"source": "maps/rmul/RMUL2027_3V3_V1.0.0.surf.npz"})
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/terrain/project-preview?{qprev}", timeout=10) as r:
                png = r.read()
                hdr = json.loads(r.headers.get("X-Terrain-Preview", "{}"))
                assert r.status == 200 and png[:4] == b"\x89PNG" and hdr.get("patches", 0) > 0
                print(f"[PASS] GET /api/terrain/project-preview -> PNG ({len(png)}B, patches={hdr.get('patches')})")

        # Test real interactive terrain open + preview + owners raster
        prior_pcd = ROOT / "maps/rmul/RMUL2027_3V3_V1.0.0_terrain/prior_low.pcd"
        if prior_pcd.is_file():
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/terrain", timeout=5) as r:
                tstate = json.loads(r.read().decode("utf-8"))
            req = urllib.request.Request(
                f"http://127.0.0.1:{port}/api/terrain/open",
                data=json.dumps({
                    "revision": tstate["revision"],
                    "source": "maps/rmul/RMUL2027_3V3_V1.0.0_terrain/prior_low.pcd",
                    "target": "map",
                    "params": {},
                }).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=15) as r:
                res = json.loads(r.read().decode("utf-8"))
                assert r.status == 200 and res.get("state", {}).get("project") is not None
                rev = res["state"]["revision"]
                patches = len(res["state"]["project"]["patches"])
                print(f"[PASS] POST /api/terrain/open -> {patches} interactive patches loaded")

            q = urllib.parse.urlencode({"revision": rev})
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/terrain/preview?{q}", timeout=5) as r:
                png = r.read()
                assert r.status == 200 and png[:4] == b"\x89PNG"
                print(f"[PASS] GET /api/terrain/preview -> PNG ({len(png)}B)")
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/terrain/owners?{q}", timeout=5) as r:
                own = r.read()
                assert r.status == 200 and len(own) > 1000
                print(f"[PASS] GET /api/terrain/owners -> uint32 raster ({len(own)}B)")

            # Verify /api/terrain/patch returns strict JSON (no Infinity/NaN) and region create/split work
            patch_list = res["state"]["project"]["patches"]
            biggest = max(patch_list, key=lambda item: item["area"])
            other_pid = next((item["id"] for item in patch_list if item["id"] != biggest["id"]), biggest["id"])
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/terrain/patch?{q}&id={biggest['id']}", timeout=5) as r:
                raw_patch = r.read().decode("utf-8")
                def _reject_const(tok: str):
                    raise AssertionError(f"Non-standard JSON constant in /api/terrain/patch: {tok}")
                pinfo = json.loads(raw_patch, parse_constant=_reject_const)
                assert r.status == 200 and "info" in pinfo and "arrows" in pinfo
                print(f"[PASS] GET /api/terrain/patch -> strict JSON (clearance={pinfo['info']['clearance']})")

            w_grid = res["state"]["project"]["width"]
            h_grid = res["state"]["project"]["height"]
            st_code, rect_res = post_json("/api/terrain/region", {
                "revision": rev,
                "selected": [other_pid],
                "tool": "rectangle",
                "points": [[0, 0], [w_grid - 1, h_grid - 1]],
                "mode": "new",
                "clip": False,
            })
            assert st_code == 200 and len(rect_res.get("selected", [])) == 1
            rev = rect_res["state"]["revision"]
            new_pid = rect_res["selected"][0]
            st_code, line_res = post_json("/api/terrain/region", {
                "revision": rev,
                "selected": [other_pid],
                "tool": "line",
                "points": [[0, h_grid // 2], [w_grid - 1, h_grid // 2]],
                "mode": "new",
                "clip": False,
            })
            assert st_code == 200 and new_pid in line_res.get("selected", []) and len(line_res["selected"]) >= 2
            rev = line_res["state"]["revision"]
            print(f"[PASS] POST /api/terrain/region -> new patch #{new_pid} and line split -> {line_res['selected']}")

            # Test interactive map origin & direction re-framing API
            st_code, orig_res = post_json("/api/terrain/set_origin", {
                "revision": rev,
                "x": 1.0,
                "y": 2.0,
                "yaw_deg": 90.0,
            })
            assert st_code == 200 and orig_res.get("origin_info") is not None
            assert orig_res["state"]["project"]["width"] > 10 and orig_res["state"]["project"]["height"] > 10
            print(f"[PASS] POST /api/terrain/set_origin -> {orig_res['message']}")

        # Test POST nav/action set_lock toggle
        for locked in (True, False):
            req = urllib.request.Request(
                f"http://127.0.0.1:{port}/api/v2/nav/action",
                data=json.dumps({"action": "set_lock", "locked": locked}).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=5) as r:
                res = json.loads(r.read().decode("utf-8"))
                assert r.status == 200 and res.get("ok") is True
        print("[PASS] POST /api/v2/nav/action set_lock True->False")

        snap = ROOT / "tests/reports/phase2_sim/keyframe_snapshots.png"
        if snap.exists():
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/reports/phase2_sim/keyframe_snapshots.png", timeout=5) as r:
                body = r.read()
                assert r.status == 200 and len(body) > 10000
                print(f"[PASS] GET /reports/phase2_sim/keyframe_snapshots.png -> 200 ({len(body)}B)")

        print("WEBUI_SMOKE_TEST_PASSED")
        return 0
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except Exception:
            proc.kill()
        if orig_nav_cfg is not None:
            nav_cfg_path.write_text(orig_nav_cfg, encoding="utf-8")


if __name__ == "__main__":
    raise SystemExit(main())
