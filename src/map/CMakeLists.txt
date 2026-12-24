cmake_minimum_required(VERSION 3.0.2)
project(map)

SET(CMAKE_BUILD_TYPE Debug)
## C++11（兼容 Melodic / Noetic）
add_compile_options(-std=c++11)

## 依赖：消息包 + TF + 本仓 gpscom/mqtt/common/decision
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  nav_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  tf
  tf2_ros
  gpscom
  mqtt
  common
  decision
  cansensor
)

catkin_package(
  CATKIN_DEPENDS
    roscpp
    std_msgs
    nav_msgs
    sensor_msgs
    geometry_msgs
    visualization_msgs
    tf
    gpscom
    mqtt
    common
    decision
    cansensor
)

## 头文件与源文件同在 src/，把 src 加入 include 搜索路径
include_directories(
  src
  ${catkin_INCLUDE_DIRS}
)

## 单一可执行文件 map（.h/.cpp 均在 src/，无动态库）
##   map_node.cpp / .h 不单独拆头
##   map_updater.*                traj 目录扫描 + /paths_markers 轨迹发布
##   vehicle_state_broadcaster.*  TF / 标签
##   waypoint_logger.*            GPS 采点
##   types.h                      公共类型
add_executable(map
  src/map_node.cpp
  src/map_updater.cpp
  src/vehicle_state_broadcaster.cpp
  src/waypoint_logger.cpp
  src/bag_recorder.cpp
)
target_link_libraries(map
  ${catkin_LIBRARIES}
)
add_dependencies(map ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

#############
## Install ##
#############

install(TARGETS map
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)
