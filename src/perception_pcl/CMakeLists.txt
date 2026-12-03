cmake_minimum_required(VERSION 3.0.2)
project(perception)

# ============ 找依赖 ============
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  pcl_ros
  pcl_conversions
  tf2
  tf2_geometry_msgs
  tf2_sensor_msgs
  livox_ros_driver2
)

find_package(PCL REQUIRED)

# ============ 导出头文件给别的包用 ============
catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS
    roscpp std_msgs sensor_msgs geometry_msgs nav_msgs
    pcl_ros pcl_conversions livox_ros_driver2
  DEPENDS PCL
)

# ============ 头文件搜索路径 ============
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

# ============ 可执行文件 ============

# 1. 离线测试：main.cpp + perception.cpp
add_executable(test_perception
  src/main.cpp
  src/perception.cpp
)
target_link_libraries(test_perception
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

# 2. 穿环合成测试：test_ring.cpp + perception.cpp
add_executable(test_ring
  src/test_ring.cpp
  src/perception.cpp
)
target_link_libraries(test_ring
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

# 3. ROS 节点：perception_node.cpp + perception.cpp
add_executable(perception_node
  src/perception_node.cpp
  src/perception.cpp
)
target_link_libraries(perception_node
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

# ============ 安装 launch 文件（可选） ============
install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
