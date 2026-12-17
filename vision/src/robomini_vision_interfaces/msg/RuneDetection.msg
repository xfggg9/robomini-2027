# 能量机关单帧检测结果（detector_node -> aimer_node）
std_msgs/Header header
# 5 个靶位灯态：0=off(未激活未选中), 1=pending(待激活，唯一有效目标), 2=active(已激活)
uint8[5] states
# 是否存在可用的待激活靶
bool pending_valid
# 待激活靶槽位下标 0..4（无效时为 255）
uint8 pending_index
# 待激活靶中心像素坐标 [u, v]
float64[2] pending_center
# 5 个槽位中心像素坐标 [u0,v0,u1,v1,...,u4,v4]，NaN 表示不在视野内
float64[10] slot_centers
# 5 个槽位估计极角（rad，相对靶盘轴心：atan2(z-az, x-ax)；NaN 表示未知）
float64[5] theta
# 本轮内已激活靶数量（用于火控确认命中：命中后该值 +1）
uint8 active_count
# 整体置信度 0..1
float32 confidence
# 待激活靶代次：检测到新的待激活靶（换靶/阶段重置/丢失后重新捕获）时递增；
# 连续旋转同一 pending 靶不递增。仅由视觉检测派生，不读仿真真值。
uint32 pending_generation
# 检测结果所在仿真时刻（= header.stamp）
