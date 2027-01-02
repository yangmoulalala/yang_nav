# 下位机到上位机的单条原子状态帧（消除 /chassis/goal_valid 与 /nav/goal_xy 跨话题竞态与闪烁劫持）
builtin_interfaces/Time stamp
uint64 seq
bool goal_valid
# 0=UNFOLDED, 1=FOLDING, 2=FOLDED, 3=UNFOLDING, 4=FAULT
uint8 fold_state
float32 yaw_enc_rad
float32 goal_x
float32 goal_y
