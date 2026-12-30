# 工作区工具（yang_nav v2）

在仓库根目录执行。常规构建、测试与启停推荐直接使用根目录入口 `bash cli.sh`（自动加载 `config/fastdds_shm.xml` 纯共享内存传输与工作区环境）。

| 入口 | 用途 |
| --- | --- |
| `bash cli.sh run-web` / `bash tools/start_web_ui.sh --port 8080` | 启动 5 标签页响应式 WebUI 工作台（总览与定位匹配、地图与离线优化、地形标注、参数配置、日志与报告） |
| `bash tools/start_navigation.sh [--dry-run] [args...]` | 启动 v2 统一单进程导航栈（`nav_bringup/navigation.launch.py`，支持 `mode:=gazebo\|real\|replay`） |
| `bash tools/record_bag.sh [--dry-run] [--summary]` | 通用断电安全 MCAP 录包工具（默认录制 v2 传感器、定位、导航、底盘与 TF 话题，保存配置快照与 Git 版本） |
| `bash tools/install_foxglove_service.sh [port]` | 安装/更新带 SHM FastDDS 配置的 Foxglove Bridge 用户级 systemd 服务 |
| `bash tools/optimize_map.sh --help` | 调用离线关键帧地图优化器（`offline_mapping_optimizer`）[参数和安装](../src/mapping/offline_mapping_optimizer/README.md) |
| `python3 tools/check_bringup_params.py` | 校验定位与雷达融合配置键集、仿真与真车差异及 TF 归属 |
| [cad_map/](cad_map/README.md) | 官方 STEP/STL CAD 地图生成（`cad_map_builder.py`）、半场 180° 对称拼接（`stitch_half_field.py`）与点云对比 |

## 历史 v1 归档参考目录

- [nav_regress/](nav_regress/README.md)：早期 v1 Nav2 回归脚本集合（仅 `pick_flat_goals.py` 仍被 `nav_terrain` 单元测试引用，v2 闭环回归请使用 `bash cli.sh test --fast` 与 `tests/`）。
- [sim_tests/](sim_tests/README.md)：早期 v1 定位/标定回归脚本参考。
