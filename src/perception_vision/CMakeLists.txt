cmake_minimum_required(VERSION 3.0.2)
project(perception_vision)

find_package(catkin REQUIRED COMPONENTS
  roscpp std_msgs sensor_msgs cv_bridge mission_msgs
)

catkin_package()

include_directories(${catkin_INCLUDE_DIRS})

catkin_install_python(PROGRAMS scripts/vision_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY models
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})