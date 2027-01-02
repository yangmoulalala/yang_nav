# 上位机到下位机的单条原子控制帧（消除 /cmd_vel 与 /chassis/yaw_mode / pause_tx 跨话题竞态）
builtin_interfaces/Time stamp
uint64 seq
# 0=FREE_SPIN, 1=NAV_WR, 2=TUNNEL_DUCK
uint8 yaw_mode
float32 vx_gimbal
float32 vy_gimbal
float32 wr_chassis
float32 self_x
float32 self_y
# true 时停发串口下行帧（set_lock 先连发 0.3s 零速刹停再置 true 触发电控离线看门狗）
bool pause_tx
