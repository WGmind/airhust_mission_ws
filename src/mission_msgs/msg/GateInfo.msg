# 门的信息（任务书坐标）
std_msgs/Header header
geometry_msgs/Point center      # 门中心
geometry_msgs/Vector3 normal    # 穿行方向（门的法线）
float32 width                   # 门宽 [m]
float32 height                  # 门高 [m]
bool valid                      # 本帧是否检测到
