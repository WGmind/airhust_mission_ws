cmake_minimum_required(VERSION 3.0.2)
project(perception_pcl)

find_package(catkin REQUIRED COMPONENTS
  roscpp sensor_msgs pcl_ros pcl_conversions mission_msgs nav_msgs
)

catkin_package()

include_directories(${catkin_INCLUDE_DIRS})

add_executable(grid_node src/grid_node.cpp)
target_link_libraries(grid_node ${catkin_LIBRARIES})
add_dependencies(grid_node ${catkin_EXPORTED_TARGETS})
