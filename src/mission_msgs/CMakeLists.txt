cmake_minimum_required(VERSION 3.0.2)
project(mission_msgs)

find_package(catkin REQUIRED COMPONENTS
  message_generation
  std_msgs
  geometry_msgs
)

add_message_files(
  FILES
  Phase.msg
  QrResult.msg
  TargetPose.msg
  ObstacleInfo.msg
  RingInfo.msg
  GateInfo.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS message_runtime std_msgs geometry_msgs
)
