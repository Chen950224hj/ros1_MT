cmake_minimum_required(VERSION 3.0.2)
project(decision)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11 -g -finput-charset=UTF-8 -fexec-charset=UTF-8)
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -pg")


## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  std_srvs
  message_generation
  geometry_msgs
  obstacle_msg
  common
)

find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)

find_package(Boost REQUIRED COMPONENTS log timer)

ADD_DEFINITIONS(-DBOOST_LOG_DYN_LINK)

## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)


## Uncomment this if the package has a setup.py. This macro ensures
## modules and global scripts declared therein get installed
## See http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html
# catkin_python_setup()

################################################
## Declare ROS messages, services and actions ##
################################################

## To declare and build messages, services or actions from within this
## package, follow these steps:
## * Let MSG_DEP_SET be the set of packages whose message types you use in
##   your messages/services/actions (e.g. std_msgs, actionlib_msgs, ...).
## * In the file package.xml:
##   * add a build_depend tag for "message_generation"
##   * add a build_depend and a exec_depend tag for each package in MSG_DEP_SET
##   * If MSG_DEP_SET isn't empty the following dependency has been pulled in
##     but can be declared for certainty nonetheless:
##     * add a exec_depend tag for "message_runtime"
## * In this file (CMakeLists.txt):
##   * add "message_generation" and every package in MSG_DEP_SET to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * add "message_runtime" and every package in MSG_DEP_SET to
#catkin_package(CATKIN_DEPENDS roscpp rospy std_msgs message_runtime)
##   * uncomment the add_*_files sections below as needed
##     and list every .msg/.srv/.action file to be processed
##   * uncomment the generate_messages entry below
##   * add every package in MSG_DEP_SET to generate_messages(DEPENDENCIES ...)

## Generate messages in the 'msg' folder
add_message_files(
    FILES
    TruckAck.msg
    TruckState.msg  
    TruckAvoid.msg   
    msg_Decision2UI.msg
    msg_UI2Decision.msg
    msg_Ctrl2Decision.msg
    msg_Decision2Ctrl.msg
    msg_Decision2Narrow.msg
    msg_Decision2Percept.msg
    msg_Decision2Plan_Trigger.msg
    SingleFault.msg
    BatchFault.msg
)

## Generate services in the 'srv' folder
# add_service_files(
#   FILES
#   Service1.srv
#   Service2.srv
# )

## Generate actions in the 'action' folder
# add_action_files(
#   FILES
#   Action1.action
#   Action2.action
# )

## Generate added messages and services with any dependencies listed here
generate_messages(
   DEPENDENCIES
   std_msgs
   geometry_msgs
)

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################

## To declare and build dynamic reconfigure parameters within this
## package, follow these steps:
## * In the file package.xml:
##   * add a build_depend and a exec_depend tag for "dynamic_reconfigure"
## * In this file (CMakeLists.txt):
##   * add "dynamic_reconfigure" to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * uncomment the "generate_dynamic_reconfigure_options" section below
##     and list every .cfg file to be processed

## Generate dynamic reconfigure parameters in the 'cfg' folder
# generate_dynamic_reconfigure_options(
#   cfg/DynReconf1.cfg
#   cfg/DynReconf2.cfg
# )

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES gpscom
  CATKIN_DEPENDS roscpp rospy std_msgs message_runtime geometry_msgs
#  DEPENDS system_lib
)

find_package(Eigen3 REQUIRED)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
    include ${catkin_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
    ${JSONCPP_INCLUDE_DIRS}
    #util/json
# include
# ${catkin_INCLUDE_DIRS}
)

## Declare a C++ library
# add_library(${PROJECT_NAME}
#   src/${PROJECT_NAME}/gpscom.cpp
# )

## Add cmake target dependencies of the library
## as an example, code may need to be generated before libraries
## either from message generation or dynamic reconfigure
# add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Declare a C++ executable
## With catkin_make all packages are built within a single CMake context
## The recommended prefix ensures that target names across packages don't collide


## Rename C++ executable without prefix
## The above recommended prefix causes long target names, the following renames the
## target back to the shorter version for ease of user use
## e.g. "rosrun someones_pkg node" instead of "rosrun someones_pkg someones_pkg_node"
# set_target_properties(${PROJECT_NAME}_node PROPERTIES OUTPUT_NAME node PREFIX "")

## Add cmake target dependencies of the executable
## same as for the library above
# add_dependencies(${PROJECT_NAME}_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Specify libraries to link a library or executable target against
link_directories(./src)
add_executable(${PROJECT_NAME}  src/main.cpp
                                src/gci/datastream_gci.cpp
                                src/util/timer.cpp
                                src/safety/safety.cpp
                                src/safety/fault_upload_utils.cpp
                                src/safety/fault_config_loader.cpp
                                src/safety/region_check.cpp
                                src/config_header/config_io.cpp
                                # src/record/vas_log.cpp
                                src/util/common.cpp
                                src/decider_constant/decider_constant.cpp
                                src/share_data/share_data.cpp
                                src/decider/driver_mode_decider/drive_mode.cpp
                                src/decider/driver_mode_decider/drivemodebase.cpp
                                src/decider/driver_mode_decider/localautomaticdrive.cpp
                                src/decider/driver_mode_decider/localmanualdrive.cpp
                                src/decider/driver_mode_decider/remoteautomaticdrive.cpp
                                src/decider/driver_mode_decider/remotemanualdrive.cpp
                                src/decider/driver_mode_decider/simulationdrive.cpp
                                src/msg_wrapper/chassis_state_wrapper.cpp
                                src/msg_wrapper/scheduling_task_wrapper.cpp
                                src/msg_wrapper/ui_2_decision_msg_wrapper.cpp
                                src/fsm/event.cpp
                                src/fsm/ui_event.cpp
                                src/task_base/task_base.cpp                                
                                src/task/standby.cpp
                                src/task/dispatch_task.cpp
                                src/task/ui_track_task.cpp
                                src/task_manager/task_manager.cpp
                                src/task/task_factory.cpp                               
                                src/narrow_road_decision/narrow_road_decision.cpp          

)

###src/narrow_road_decision/narrow_road_decision.cpp   

add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES} ${Boost_LIBRARIES} ${JSONCPP_LIBRARIES} -pthread)