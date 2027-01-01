# Vendored: livox_ros_driver2

Livox 雷达 ROS2 驱动，为前端 LIO 提供点云 / IMU 输入。

## 来源

`github.com/Livox-SDK/livox_ros_driver2`

## 本地改动

- **config/MID360_config.json**：传感器网络 IP 改为本机部署地址
  （host `192.168.1.5 → 192.168.0.50`，lidar `192.168.1.12 → 192.168.0.121`）。
- **退出死锁修复**（`comm/semaphore.{h,cpp}`、`lds.{h,cpp}`、`lddc.cpp`、`driver_node.cpp`、`livox_ros_driver2.cpp`、`lds_lidar.cpp`、`comm/pub_handler.cpp`）：
  为 `Semaphore` 增加可中断退出态 `Stop()/Reset()` 与锁内 `GetCount()`，在 `Lds::RequestExit()` 中唤醒 `pcd_semaphore_`/`imu_semaphore_` 并在 `Wait()` 前后校验退出标志；将轮询线程启动 3s 延时改为可响应 `exit_signal_` 的 `wait_for`，在 `DeInitLdsLidar()` 中先停止 `PubHandler` 再反初始化 Livox SDK，避免无雷达数据包时节点收到 `SIGINT`/`SIGTERM` 后永久阻塞在 `join()`。

其余源码差异属上游双版本（ROS1/ROS2）分支的版本差，未与本项目集成改动区分，
不在此认领。

- ROS 包维护者及本地集成作者统一为 mozihe（zhujunheng2005@gmail.com）；上游源码版权与许可保留。
