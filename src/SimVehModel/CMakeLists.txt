cmake_minimum_required(VERSION 3.0.2)
project(sim_veh_model)
set(CMAKE_CXX_STANDARD 11)

SET(CMAKE_BUILD_TYPE Debug)
SET(CMAKE_VERBOSE_MAKEFILE:BOOL=ON)

find_package(catkin REQUIRED COMPONENTS roscpp rospy std_msgs geometry_msgs message_generation)
find_package(Protobuf REQUIRED)

catkin_package(CATKIN_DEPENDS roscpp rospy std_msgs geometry_msgs message_runtime)



include_directories(include ${catkin_INCLUDE_DIRS})
include_directories(${Protobuf_INCLUDE_DIRS})
include_directories(../../devel/include) 
include_directories(./)

set(NODE_NAME sim_veh_model)

add_executable(${NODE_NAME}
../SimVehModel/src/main.cc
../SimVehModel/src/SimVehModel.cc
../SimVehModel/proto/config.pb.cc
)

target_link_libraries(${NODE_NAME}
${catkin_LIBRARIES}
${Protobuf_LIBRARIES})




