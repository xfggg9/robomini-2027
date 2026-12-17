# 自瞄状态（aimer_node 发布，用于监控/评测/录制）
std_msgs/Header header
# 火控状态：0=IDLE(无目标) 1=TRACK(跟踪/预测) 2=FIRE(已发弹待确认) 3=COOLDOWN(冷却)
uint8 fire_state
# 当前模式：unknown/static/constant/sine（预测器判定的机关运动模式）
string motion_mode
# 目标世界坐标（m）
float64[3] target_position
# 指令角与云台实测角（rad）
float64 target_yaw
float64 target_pitch
float64 gimbal_yaw
float64 gimbal_pitch
# 角度误差（rad，指令-实测）
float64 err_yaw
float64 err_pitch
# 目标距离与预计飞行时间（m, s）
float64 distance
float64 flight_time
# 已识别/已命中/已发弹统计
uint32 hits
uint32 shots
# 最近一次开火是否确认命中（valid 仅来自视觉状态变化）
bool last_hit_valid
# 处理耗时（ms，图像时间戳到 aimer 收到检测帧）
float32 latency_ms
