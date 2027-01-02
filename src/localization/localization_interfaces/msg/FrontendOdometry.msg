# 携带明确前端进程身份、重置代次与雷达新鲜度状态的高频预测。
uint64 instance_id
uint64 epoch
nav_msgs/Odometry odometry
# 距上次有效激光后验的流逝时长 (s)，0 表示刚完成激光更新
float32 lidar_age_s
# 0=TRACKING, 1=COASTING_DEGRADED (0.15..1.5s), 2=LIDAR_BLACKOUT (>1.5s 有界航位推算), 3=DEGRADED_INIT
uint8 tracking_state
