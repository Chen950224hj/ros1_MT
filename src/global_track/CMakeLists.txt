cmake_minimum_required(VERSION 3.0.2)
project(global_track)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-O3)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  object_msgs
  obstacle_msg
  gpscom
  std_msgs
  geometry_msgs
  visualization_msgs
  tf
)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp object_msgs obstacle_msg gpscom std_msgs geometry_msgs visualization_msgs tf
  DEPENDS Eigen3 PCL
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)

add_executable(global_track_node src/global_track_node.cpp)
add_dependencies(global_track_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(global_track_node ${catkin_LIBRARIES} ${PCL_LIBRARIES})

# 老->新 消息中转节点: obstacle_msg::dynamic_obstaclesArray -> object_msgs::DynamicObjectArray
add_executable(obstacle_converter_node src/obstacle_converter.cpp)
add_dependencies(obstacle_converter_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(obstacle_converter_node ${catkin_LIBRARIES})
