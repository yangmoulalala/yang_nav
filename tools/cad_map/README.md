# CAD 先验地图与半场拼接工具

本目录提供从官方场地 3D 模型生成 v2 先验点云/地形包，以及半场扫描 180° 对称拼接的离线脚本。

## 1. `cad_map_builder.py`（v2 主力工具）

直接读取官方 `.step` / `.stp` / `.blend` / `.glb` / `.stl` / `.obj` / `.dae` / `.fbx` / `.npz` 场地模型（`.blend`/`.glb` 通过无头 Blender 提取并缓存），输出全套己方视角统一坐标系资产：
- `field.stl`：米制二进制 STL 网格（支持 `--add-perimeter-walls` 自动为缺失围挡的官方模型补齐四边实心围挡）；
- `map_full.pcd`：全表面 3D 采样点云（5 cm 体素）；
- `prior_low.pcd`：基于曲面局部地面 `z_ground_2d` 剥离的低空场内墙体先验点云（0% 地面/拱地/堡垒坡面渗漏，完整保留四周围挡与场内墙体）；
- `terrain.bin`（`PNAVTRN2`）、`terrain.msgpack`、`terrain.json`、`terrain.png`、`nav_map.*`、`speed_mask.*`、`direction_map.png`、`zones.yaml`、`ground_z.npz`：自动识别平地/拱地（`FLAT=0`）、缓坡与堡垒坡（`SLOPE=2`）、250 mm 矮洞（`TUNNEL=7`）、实体高墙（`OBSTACLE=1`，射线穿透可清），以及默认不可通行的台阶/无坡高台/波浪起伏路段/未护悬崖（`HARD_FORBIDDEN=9`，永不穿透，可通过 `--allow-steps`/`--allow-undulation` 调整）；
- `annotation.surf.npz`：`map` 坐标系可编辑面片工程，可在 WebUI「地形标注」页直接二次微调。

```bash
~/.venvs/nav-terrain/bin/python tools/cad_map/cad_map_builder.py \
  --mesh /home/yang/Downloads/RMUC2027_V1.1.0.blend \
  --out maps/rmuc/RMUC2027_V1.1.0_terrain \
  --add-perimeter-walls --terrain-res 0.025
```

> 读取 `.step`/`.stp` 需安装 `cadquery-ocp`（如 `~/.venvs/nav-terrain/bin/python`）；读取 `.blend`/`.glb` 自动调用本机 Blender（`/snap/bin/blender`）。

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
