cmake_minimum_required(VERSION 2.8.3)
project(detection_msgs)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  # std_srvs
  # geometry_msgs
  message_generation
  sensor_msgs
  # nav_msgs
)


 add_message_files(
   FILES
   CameraFormation.msg
   CameraObject.msg
   LidarObject.msg
   Objects.msg
   point3D.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
  # geometry_msgs
  sensor_msgs
  # nav_msgs
)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs  #message_runtime geometry_msgs std_srvs
  DEPENDS system_lib
)








