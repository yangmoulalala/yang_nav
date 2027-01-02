# 定位健康、锁定与代次状态契约（pnav_localizer -> sentry_nav_core）
uint8 MODE_LOCKED = 0
uint8 MODE_STARTUP_UNLOC = 1
uint8 MODE_DEGRADED_LIO = 2
uint8 MODE_COASTING_IMU = 3
uint8 MODE_LIDAR_BLACKOUT = 4
uint8 MODE_FRONTEND_FAILED = 5

builtin_interfaces/Time stamp
uint64 odom_instance_id
uint64 odom_epoch
uint64 map_epoch
uint8 health_mode
bool locked
bool diverged
float32 lidar_age_s
float32 inlier_ratio
float32 rmse_m
# 推荐导航速度上限 (m/s)；<= 0 表示不额外限速
float32 recommended_max_vel_mps
