cmake_minimum_required(VERSION 3.0.2)
project(mqtt)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 设置 CMAKE_TOOLCHAIN_FILE 以使用 vcpkg 的工具链文件
#set(CMAKE_TOOLCHAIN_FILE "/home/nvidia/vcpkg/scripts/buildsystems/vcpkg.cmake" CACHE STRING "" FORCE)
# 设置 CMAKE_MODULE_PATH 以包含 vcpkg 的模块路径
#set(CMAKE_MODULE_PATH "${CMAKE_MODULE_PATH}" "/home/nvidia/vcpkg/installed/x64-linux/share/minio-cpp/cmake")
#set(CMAKE_PREFIX_PATH "/home/nvidia/vcpkg/installed/x64-linux" CACHE STRING "" FORCE)

# 设置 CMAKE_PREFIX_PATH 以包含 ROS 工作空间
#set(CMAKE_PREFIX_PATH "/home/nvidia/work/Mining_truck_ws/devel" CACHE STRING "" FORCE)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospack
  roslib
  std_msgs
  sensor_msgs
  message_generation
  decision
  global_plan
  model_predictive_control
  obstacle_msg
  cansensor
  behavior
)
find_package(Qt5 REQUIRED Core Widgets)
find_package(miniocpp REQUIRED)
find_package(nlohmann_json 3.7.3 REQUIRED)
#find_package(minio-cpp CONFIG REQUIRED)
# 让 CMake 使用 vcpkg 的 pkg-config 文件
#find_package(PkgConfig REQUIRED)
#pkg_check_modules(MQTT REQUIRED paho-mqttpp3)
#pkg_check_modules(minio-cpp REQUIRED IMPORTED_TARGET miniocpp)

##add_executable(minio src/minio.cpp src/mqtt_client.cpp ${QT_RESOURCES_CPP} ${QT_FORMS_HPP} ${QT_MOC_HPP})
# 把头文件和库都加进来
##target_include_directories(minio PRIVATE ${MINIO_INCLUDE_DIRS})
#target_link_libraries(minio PRIVATE PkgConfig::minio-cpp)

set(QT_LIBRARIES Qt5::Widgets)

## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)


# 4. 把头文件和库目录暴露给后面
include_directories(${MINIO_INCLUDE_DIR})
link_directories(/usr/local/lib)
#link_directories(/usr/local/lib)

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
##     catkin_package(CATKIN_DEPENDS ...)
##   * uncomment the add_*_files sections below as needed
##     and list every .msg/.srv/.action file to be processed
##   * uncomment the generate_messages entry below
##   * add every package in MSG_DEP_SET to generate_messages(DEPENDENCIES ...)

## Generate messages in the 'msg' folder
add_message_files(
    FILES
    ActionData.msg
    BrainCommand.msg
    BrainSwitch.msg
    BrainTask.msg
    BrainTempVel.msg
    BrainLight.msg
    BrainHorn.msg
    Comm.msg
    RouteData.msg
    LinesData.msg
    GPSData.msg
    Detour.msg
    UploadData.msg
    BackendReply.msg
    Point.msg
    ParkingSpot.msg
    ParkingSpotArray.msg
    IsContinue.msg
    ParkPotPark.msg
    UnloadSpace.msg
    FollowDistance.msg
    OverTaking.msg
    #LoadTask.msg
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
   # Or other packages containing msgs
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
#  LIBRARIES mqtt
  CATKIN_DEPENDS roscpp std_msgs message_runtime
#  DEPENDS system_lib
)

###########
## Build ##
###########
file(GLOB QT_FORMS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} ui/*.ui)
file(GLOB QT_RESOURCES RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} resources/*.qrc)
file(GLOB_RECURSE QT_MOC RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} FOLLOW_SYMLINKS include/mqtt/*.hpp *.h)

QT5_ADD_RESOURCES(QT_RESOURCES_CPP ${QT_RESOURCES})
QT5_WRAP_UI(QT_FORMS_HPP ${QT_FORMS})
QT5_WRAP_CPP(QT_MOC_HPP ${QT_MOC})
## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
  include
  config
  ${catkin_INCLUDE_DIRS}
)

include_directories(${MQTT_INCLUDE_DIRS})
include_directories(/usr/local/include)
#include_directories(${minio-cpp_INCLUDE_DIRS})
#include_directories(/home/nvidia/vcpkg/installed/x64-linux/include)
#include_directories(/home/nvidia/vcpkg/installed/x64-linux/include/miniocpp)
#file(GLOB_RECURSE QT_SOURCES RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} FOLLOW_SYMLINKS src/*.cpp)

## Declare a C++ library
# add_library(${PROJECT_NAME}
#   src/${PROJECT_NAME}/mqtt.cpp
# )

## Add cmake target dependencies of the library
## as an example, code may need to be generated before libraries
## either from message generation or dynamic reconfigure
# add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Declare a C++ executable
## With catkin_make all packages are built within a single CMake context
## The recommended prefix ensures that target names across packages don't collide
# add_executable(${PROJECT_NAME}_node src/mqtt_node.cpp)

## Rename C++ executable without prefix
## The above recommended prefix causes long target names, the following renames the
## target back to the shorter version for ease of user use
## e.g. "rosrun someones_pkg node" instead of "rosrun someones_pkg someones_pkg_node"
# set_target_properties(${PROJECT_NAME}_node PROPERTIES OUTPUT_NAME node PREFIX "")

## Add cmake target dependencies of the executable
## same as for the library above
# add_dependencies(${PROJECT_NAME}_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Specify libraries to link a library or executable target against
# target_link_libraries(${PROJECT_NAME}_node
#   ${catkin_LIBRARIES}
# )

#############
## Install ##
#############

# all install targets should use catkin DESTINATION variables
# See http://ros.org/doc/api/catkin/html/adv_user_guide/variables.html

## Mark executable scripts (Python etc.) for installation
## in contrast to setup.py, you can choose the destination
# catkin_install_python(PROGRAMS
#   scripts/my_python_script
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark executables for installation
## See http://docs.ros.org/melodic/api/catkin/html/howto/format1/building_executables.html
# install(TARGETS ${PROJECT_NAME}_node
#   RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark libraries for installation
## See http://docs.ros.org/melodic/api/catkin/html/howto/format1/building_libraries.html
# install(TARGETS ${PROJECT_NAME}
#   ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
# )

## Mark cpp header files for installation
# install(DIRECTORY include/${PROJECT_NAME}/
#   DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
#   FILES_MATCHING PATTERN "*.h"
#   PATTERN ".svn" EXCLUDE
# )

## Mark other files for installation (e.g. launch and bag files, etc.)
# install(FILES
#   # myfile1
#   # myfile2
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
# )

#############
## Testing ##
#############

## Add gtest based cpp test target and link libraries
# catkin_add_gtest(${PROJECT_NAME}-test test/test_mqtt.cpp)
# if(TARGET ${PROJECT_NAME}-test)
#   target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
# endif()

## Add folders to be run by python nosetests
# catkin_add_nosetests(test)
file(GLOB_RECURSE QT_SOURCES RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} FOLLOW_SYMLINKS src/*.cpp)
#add_executable(mqtt ${QT_SOURCES} ${QT_RESOURCES_CPP} ${QT_FORMS_HPP} ${QT_MOC_HPP})
add_executable(mqtt src/mqtt.cpp src/mqtt_client.cpp ${QT_RESOURCES_CPP} ${QT_FORMS_HPP} ${QT_MOC_HPP} )
add_dependencies(mqtt ${PROJECT_NAME}_generate_messages_cpp)
target_link_libraries(mqtt
    miniocpp::miniocpp
    anl
    #${PAHO_MQTT_CPP_LIBRARY}
    #${ZLIB_LIBRARY}  # 添加 zlib 库
    #${CURLPP_LIBRARY}
    #${CRYPTO_LIBRARY}
    #${DL_LIBRARY}  # 添加 libdl
    #${PUGIXML_LIBRARY}
    #${INIH_LIBRARY}
    #${INI_READER_LIBRARY}  # 👈 添加这一行
    paho-mqtt3a
    paho-mqtt3as
    paho-mqttpp3
    nlohmann_json::nlohmann_json  ${QT_LIBRARIES} ${catkin_LIBRARIES}
    )

#file(GLOB_RECURSE QT_SOURCES RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} FOLLOW_SYMLINKS src/http.cpp)
add_executable(http src/http.cpp src/mqtt_client.cpp ${QT_RESOURCES_CPP} ${QT_FORMS_HPP} ${QT_MOC_HPP})
add_dependencies(http ${PROJECT_NAME}_generate_messages_cpp)
target_link_libraries(http
    paho-mqtt3a
    paho-mqtt3as
    paho-mqttpp3
    nlohmann_json::nlohmann_json ${QT_LIBRARIES} ${catkin_LIBRARIES})

#file(GLOB_RECURSE QT_SOURCES RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} FOLLOW_SYMLINKS src/minio.cpp)
#add_executable(minio src/minio.cpp src/mqtt_client.cpp ${QT_RESOURCES_CPP} ${QT_FORMS_HPP} ${QT_MOC_HPP})
#add_dependencies(minio ${PROJECT_NAME}_generate_messages_cpp)
#target_link_libraries(minio
#    ${MINIO_LIBRARY}
#    ${PAHO_MQTT_CPP_LIBRARY}
#    ${ZLIB_LIBRARY}  # 添加 zlib 库
#    ${CURLPP_LIBRARY}
#    ${CRYPTO_LIBRARY}
#    ${DL_LIBRARY}  # 添加 libdl
#    ${PUGIXML_LIBRARY}
#    ${INIH_LIBRARY}
#    ${INI_READER_LIBRARY}  # 👈 添加这一行
#    paho-mqtt3a
#    paho-mqtt3as
#    paho-mqttpp3
#    nlohmann_json::nlohmann_json ${QT_LIBRARIES} ${catkin_LIBRARIES}
#    curl ssl crypto   #minio-cpp 依赖
#    inih
#    )
