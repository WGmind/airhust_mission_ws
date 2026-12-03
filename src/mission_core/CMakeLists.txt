cmake_minimum_required(VERSION 3.0.2)
project(mission_core)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  pcl_conversions pcl_ros
  roscpp std_msgs geometry_msgs nav_msgs mavros_msgs mission_msgs gazebo_msgs
)

catkin_package(
  INCLUDE_DIRS include
)

find_package(PCL REQUIRED)
include_directories(include ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})

add_executable(mission_node src/mission_node.cpp)
target_link_libraries(mission_node ${catkin_LIBRARIES})
add_dependencies(mission_node ${catkin_EXPORTED_TARGETS})

add_executable(truth_grid_node src/truth_grid_node.cpp)
target_link_libraries(truth_grid_node ${catkin_LIBRARIES})
add_dependencies(truth_grid_node ${catkin_EXPORTED_TARGETS})

add_executable(grid_from_cloud src/grid_from_cloud.cpp)
target_link_libraries(grid_from_cloud ${catkin_LIBRARIES})
