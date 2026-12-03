# 障碍信息（任务书坐标）
std_msgs/Header header
float32 angle      # 障碍方位角 [rad]，0=+x，逆时针正
float32 dist       # 该方向最近距离 [m]
bool valid         # 本帧是否有效（无效时 angle/dist 为 NaN）
