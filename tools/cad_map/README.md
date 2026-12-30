# CAD 先验地图与半场拼接工具

本目录提供从官方场地 3D 模型生成 v2 先验点云/地形包，以及半场扫描 180° 对称拼接的离线脚本。

## 1. `cad_map_builder.py`（v2 主力工具）

直接读取官方 `.step` / `.stl` / `.npz` 场地模型，输出全套己方视角统一坐标系资产：
- `prior_low.pcd`：低空场内对称墙体先验点云（5 cm 体素，自动适配 RMUC 多高程平台的上层高度上限）；
- `field.stl`：米制二进制 STL 网格；
- `terrain.bin`（`PNAVTRN2`）、`terrain.msgpack`、`terrain.json`、`terrain.png`：修复 250 mm 矮洞净空提取，并通过高度连续性连通分析保留 RMUC 坡道连通高台、隔离无坡道垂直障碍台。

```bash
python3 tools/cad_map/cad_map_builder.py \
  --mesh maps/field_models/RMUL2027_3V3_V1.0.0.step \
  --out maps/cad_rmul
```

> 读取 `.step` 文件需安装 `cadquery-ocp`（如 `~/.venvs/nav-terrain/bin/python`）。

## 2. `stitch_half_field.py`（半场 180° 中心对称拼全场）

将仅扫描己方半场的低空点云绕场地中心 `(length/2, width/2)`（或 `--center-x / --center-y`）旋转 180° 合并降采样；若过滤后无有效点则以非零状态码退出。

```bash
python3 tools/cad_map/stitch_half_field.py \
  --in-pcd maps/custom/half_scan/prior_low.pcd \
  --out-pcd maps/custom/half_scan/prior_stitched.pcd \
  --length 8.0 --width 12.0
```
（RMUL 3v3 为 `8.0 × 12.0 m`，RMUC 7v7 为 `28.0 × 16.0 m`。）

## 3. `cad_to_cloud.py`（离线 STL/NPZ 点云采样与对比）

用于将已三角化的二进制 STL 或 `mesh.npz` 采样为 PCD，并可选按 `terrain.json` 中的 `registration` 变换到地图坐标系与 SLAM 点云对比：

```bash
python3 tools/cad_map/cad_to_cloud.py \
  --mesh /absolute/path/field_mesh.npz \
  --registration-from maps/sim/terrain/terrain.json \
  --voxel 0.05 --out /tmp/cad/cad_map.pcd \
  --compare maps/sim/map.pcd
```
