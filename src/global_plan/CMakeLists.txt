cmake_minimum_required(VERSION 3.10)
project(global_plan)

message(STATUS "global plan")
message(STATUS "Author: tzq@zoomlion")

#set(CMAKE_VERBOSE_MAKEFILE "true")

# Compiler
include(CheckCXXCompilerFlag)
CHECK_CXX_COMPILER_FLAG("-std=c++11" COMPILER_SUPPORTS_CXX11)
CHECK_CXX_COMPILER_FLAG("-std=c++0x" COMPILER_SUPPORTS_CXX0X)

if (COMPILER_SUPPORTS_CXX11)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11")
elseif (COMPILER_SUPPORTS_CXX0X)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++0x")
else ()
    message(FATAL_ERROR "The compiler ${CMAKE_CXX_FLAGS} doesn't have C++11 support.
                         Please use a different C++ compiler")
endif ()

set(ADDITIONAL_CXX_FLAG "-Wall -O3 -march=native")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${ADDITIONAL_CXX_FLAG}")

# Eigen
include(cmake/FindEigen.cmake)
include_directories(${EIGEN_INCLUDE_DIR})

# glog
include(cmake/glog.cmake)
include_directories(${GLOG_INCLUDE_DIRS})



# catkin
find_package(
    catkin REQUIRED COMPONENTS
    nav_msgs
    geometry_msgs
    gpscom
    decision
    roscpp
    tf
    std_msgs
    message_generation
)

add_message_files(
   FILES
   grid_plan.msg
   PathPoint.msg
   PathPointArray.msg
)

generate_messages(
   DEPENDENCIES
   std_msgs
   geometry_msgs
)

include_directories(
    include
    ${catkin_INCLUDE_DIRS}
)

catkin_package(
    #  INCLUDE_DIRS include
    #  LIBRARIES path_searcher
    #  CATKIN_DEPENDS nav_mags roscpp tf
    #  DEPENDS system_lib
  CATKIN_DEPENDS roscpp  std_msgs geometry_msgs message_runtime
)

file(GLOB SOURCES_COM "src/common/*.cpp")
file(GLOB SOURCES_RS "src/Reeds_Shepp/*.cpp")

add_library(
    PATH_SEARCHER_LIB SHARED
    src/rs_path.cpp
    src/costmap_subscriber.cpp
    src/goal_pose_subscriber.cpp
    src/init_pose_subscriber.cpp
    src/hybrid_a_star.cpp
    src/hybrid_a_star_flow.cpp
    src/cubic_spline.cpp
    src/utilities/utilities.cpp
    ${SOURCES_COM}
    ${SOURCES_RS}
)

add_dependencies(PATH_SEARCHER_LIB
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(
    PATH_SEARCHER_LIB
    ${catkin_LIBRARIES}
    ${GLOG_LIBRARIES}
)

add_executable(run_global_plan app/run_hybrid_astar.cpp)
target_link_libraries(run_global_plan PATH_SEARCHER_LIB)
