# 方环信息（任务书坐标）
std_msgs/Header header
geometry_msgs/Point center      # 环心
geometry_msgs/Vector3 normal    # 穿行方向（环面法线）
float32 inner_w                 # 内径宽 [m]
float32 inner_h                 # 内径高 [m]
bool valid
