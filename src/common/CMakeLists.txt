cmake_minimum_required(VERSION 3.0.2)
project(common)

# 1. 声明消息生成依赖
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  message_generation
  geometry_msgs
 )

# 2. 添加消息文件
add_message_files(
   DIRECTORY
    common_msgs/decision_msgs
   FILES
    TriggerDes2PlanTask.msg
    TriggerDes2PlanCommand.msg
    TriggerDes2PlanNarrow.msg
    TaskType.msg
    DrivingPlan.msg
    ParkingPlan.msg
    MixingPlan.msg
    TrajInfo.msg
    ActiveCommand.msg
    TriggerDes2PlanParam.msg
    RoadTerminatePoint.msg
 )

 add_message_files(
   DIRECTORY
    common_msgs/planning_msgs
   FILES
    PlanInfo.msg
    ObsInfo.msg
    Planning2Decision.msg
    Planning2Control.msg
    Planning2Mqtt.msg
    Planning2Monitor.msg
 )

 add_message_files(
   DIRECTORY
    common_msgs/mqtt_msgs
   FILES
    Mqtt2Planning.msg
    VehicleType.msg
 )

 add_message_files(
   DIRECTORY
    common_msgs/basic_msgs
   FILES
    VehiclePose.msg
    TrajectoryPoint.msg
 )

 add_message_files(
   DIRECTORY
    common_msgs/object_msgs
   FILES
    DynamicObject.msg
    DynamicObjectArray.msg
    Semantic.msg
    Shape.msg
    State.msg
 )

# 3. 统一生成所有消息
 generate_messages(
   DEPENDENCIES
   std_msgs
   geometry_msgs
 )

 # 4. 声明运行时依赖
 catkin_package(
  CATKIN_DEPENDS 
    roscpp rospy std_msgs message_runtime
 )

 # 5. 包含头文件路径
 # include_directories(
 #   include
 #   ${catkin_INCLUDE_DIRS}
 # )
