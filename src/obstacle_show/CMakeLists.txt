cmake_minimum_required(VERSION 3.0.2)
project(obstacle_show)

## Compile as C++11
add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  visualization_msgs
  tf
  object_msgs
  gpscom
)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs visualization_msgs tf object_msgs gpscom
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(obstacle_show_node
  src/obstacle_show_node.cpp
)
add_dependencies(obstacle_show_node
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(obstacle_show_node ${catkin_LIBRARIES})

install(TARGETS obstacle_show_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)