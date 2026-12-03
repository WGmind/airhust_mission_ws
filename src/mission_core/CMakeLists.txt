cmake_minimum_required(VERSION 3.0.2)
project(mission_core)

find_package(catkin REQUIRED COMPONENTS
  roscpp std_msgs geometry_msgs nav_msgs mavros_msgs mission_msgs
)

catkin_package()

include_directories(include ${catkin_INCLUDE_DIRS})

add_executable(mission_node src/mission_node.cpp)
target_link_libraries(mission_node ${catkin_LIBRARIES})
add_dependencies(mission_node ${catkin_EXPORTED_TARGETS})
