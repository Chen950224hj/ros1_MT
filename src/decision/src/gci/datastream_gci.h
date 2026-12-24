/***************************************************************************************************************
 ***File name: datastream_gci.cpp
 ***Create date: 2023-09-04
 ***Author: YHH
 ***Function: datastream communication interface
 ***Version: V1.0.0
 ***Remark:
 ***Modify history: First edition created
 ****************************************************************************************************************/

#ifndef DATASTREAM_GCI_H
#define DATASTREAM_GCI_H

// System lib
#include <iostream>
#include <vector>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <boost/timer/timer.hpp>
#include <ros/ros.h>
#include <vector>
#include <fstream>
#include <string>
#include <mutex>
#include <utility>
#include <eigen3/Eigen/Dense> //矩阵
#include <time.h>
#include <pthread.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/time.h>
#include <signal.h>
#include "std_msgs/Int8.h"
#include "std_msgs/Float32.h"
#include "std_msgs/Float32MultiArray.h"

// Personal lib
#include "../util/my_typedef.h"
#include "../util/common.h"
#include "../util/timer.h"
#include "../config_header/config_io.h"
#include "../record/vas_log.h"
#include "../share_data/share_data.h"

#include <cansensor/live_state.h>
#include <mqtt/Comm.h>
#include <mqtt/BackendReply.h>
#include <mqtt/BrainCommand.h>
#include <mqtt/BrainTask.h>
#include <mqtt/BrainSwitch.h>
#include <mqtt/ActionData.h>
#include <mqtt/Detour.h>
#include <mqtt/BrainTempVel.h>
#include <mqtt/BrainLight.h>
#include <mqtt/BrainHorn.h>
#include <mqtt/IsContinue.h>
#include <mqtt/ParkPotPark.h>
#include <mqtt/OverTaking.h>
#include <mqtt/FollowDistance.h>
#include <behavior/BehaviorInfo.h>
#include <behavior/Comm.h>
#include <behavior/ObjectInfo.h>

#include <global_plan/grid_plan.h>

#include <decision/TruckAck.h>
#include <decision/TruckState.h>
#include <decision/TruckAvoid.h>

#include <decision/msg_Decision2UI.h>
#include <decision/msg_UI2Decision.h>
#include <decision/msg_Decision2Narrow.h>

#include <common/TriggerDes2PlanTask.h>
#include <common/TriggerDes2PlanNarrow.h>
#include <common/TriggerDes2PlanCommand.h>
#include <common/TriggerDes2PlanParam.h>
#include <common/Planning2Decision.h>
#include <common/Mqtt2Planning.h>

#include <vehicle_plan/obstacle_pos.h>

#include <decision/msg_Ctrl2Decision.h>
#include <decision/msg_Decision2Ctrl.h>

#include <object_msgs/DynamicObjectArray.h>

#include <obstacle_msg/perception_status.h>
#include <obstacle_msg/wall_status.h>
#include <obstacle_msg/mapping_status.h>
#include <obstacle_msg/fault_status.h>

#include <cansensor/can_state.h>
#include <cansensor/chassis_state.h>
#include <cansensor/chassis_control.h>
#include <cansensor/gateway.h>
#include <gpscom/Gpscom.h>

#include <safety/msg_Safe2Decision.h>

// using namespace std;

namespace zpollo
{
    namespace decider
    {

        class Cdecision_GCI
        {
            ~Cdecision_GCI();
            Cdecision_GCI();
            Cdecision_GCI(const Cdecision_GCI &rCdecision_GCI) = delete;
            Cdecision_GCI &operator=(const Cdecision_GCI &rCdecision_GCI) = delete;

        public:
            static Cdecision_GCI *GetInstance();
            void Action();

            void RosInit();
            // 接收ros其他Node信息
            void RecvGuiSt(const cansensor::live_state &msg);
            void RecvMqttSt(const mqtt::Comm &msg);
            void RecvMqttBackAck(const mqtt::BackendReply &msg);            
            void RecvGlobalPlan(const global_plan::grid_plan &msg);            
            void RecvBrainCmd(const mqtt::BrainCommand &msg);
            void RecvBrainSwitch(const mqtt::BrainSwitch &msg);
            void RecvBrainDetour(const mqtt::Detour &msg);
            void RecvBrainTempVel(const mqtt::BrainTempVel &msg);
            void RecvBrainLight(const mqtt::BrainLight &msg);
            void RecvBrainHorn(const mqtt::BrainHorn &msg);
            void RecvBrainTask(const mqtt::BrainTask &msg);
            void RecvIsContinue(const mqtt::IsContinue &msg);
            void RecvParkPotPark(const mqtt::ParkPotPark &msg);
            void RecvUICmd(const decision::msg_UI2Decision &msg);
            void RecvPlanInfo(const common::Planning2Decision &msg);
            void RecvTrucksInfo(const common::Mqtt2Planning &msg);
            void RecvObstInfo(const vehicle_plan::obstacle_pos &msg);
            void RecvGpsData(const gpscom::Gpscom &msg);
            void RecvVehSt(const cansensor::chassis_state &msg);
            void RecvCansensorSt(const cansensor::can_state &msg);
            void RecvPerceptData(const obstacle_msg::perception_status &msg);
            void RecvPerceptWallData(const obstacle_msg::wall_status &msg);
            void RecvPerceptMapData(const obstacle_msg::mapping_status &msg);
            void RecvFaultStatus(const obstacle_msg::fault_status &msg);
            void RecvCtrlSt(const decision::msg_Ctrl2Decision &msg);
            void RecvCtrl2ChasSt(const cansensor::chassis_control &msg);
            void RecvTrackingCtrl(const model_predictive_control::tracking_control &msg);
            void RecvBehaviorInfo(const behavior::BehaviorInfo &msg);
            void RecvBehaviorCom(const behavior::Comm &msg);
            void RecvObjectInfo(const behavior::ObjectInfo &msg);
            void RecvSafeData(const safety::msg_Safe2Decision &msg);
            void RecvGatewayInfo(const cansensor::gateway &msg);
            void RecvOverTaking(const mqtt::OverTaking &msg);
            void RecvFollowDistance(const mqtt::FollowDistance &msg);
            void RecvVehicleObstaclesData(const object_msgs::DynamicObjectArray &msg);

            
            //--Ros接受发送接口不承担数据打包责任，只负责数据发送接收,责任暂时转移到数据管理端 by czh

            void PublishTruckAckMsg(const decision::TruckAck pub_truck_ack_msg);
            void PublishTruckAvoidMsg(const decision::TruckAvoid &pub_obst_info_msg);
            void PublishTruckStateMsg(const decision::TruckState &pub_truck_st_msg);
            void PublishDecision2UIMsg(const decision::msg_Decision2UI &pub_decision2UI_msg);
            void PublishDecision2CtrlMsg(const decision::msg_Decision2Ctrl &pub_decision2ctrl_msg);
            void PublishDecision2NarrowMsg(const decision::msg_Decision2Narrow &pub_decision2narrow_msg);
            void PublishDecision2PerceptMsg(const decision::msg_Decision2Percept &pub_decision2percept_msg);
            void PublishDecision2PlanTaskTriggerMsg(const common::TriggerDes2PlanTask &pub_decision2plan_task_trigger_msg);
            void PublishDecision2PlanCommandTriggerMsg(const common::TriggerDes2PlanCommand &pub_decision2plan_command_trigger_msg);
            void PublishDecision2PlanParamMsg(const common::TriggerDes2PlanParam &pub_decision2plan_param_msg);
            void PublishDecision2PlanNarrowTriggerMsg(const common::TriggerDes2PlanNarrow &pub_decision2plan_narrow_trigger_msg);



        private:        
            /*订阅gui生命信号*/
            ros::Subscriber sub_gui_st;
            /*订阅mqtt消息*/
            ros::Subscriber sub_mqtt_st;
            /*订阅mqtt握手消息*/
            ros::Subscriber sub_mqtt_back_ack;          
            /*订阅global消息*/
            ros::Subscriber sub_global_plan;
            /*订阅调度任务命令消息*/
            ros::Subscriber sub_brain_cmd;
            /*订阅调度系统驾驶切换消息*/
            ros::Subscriber sub_brain_switch;
            /*订阅调度系统绕障消息*/
            ros::Subscriber sub_brain_detour;
             /*订阅调度系统临时限速消息*/
            ros::Subscriber sub_brain_vel;
             /*订阅调度系统灯光控制消息*/
            ros::Subscriber sub_brain_light;
             /*订阅调度系统鸣笛消息*/
            ros::Subscriber sub_brain_horn;
            /*订阅调度系统任务消息*/
            ros::Subscriber sub_brain_task;

            ros::Subscriber sub_continue_info;

            ros::Subscriber sub_park_pot_park;

            /*订阅UI消息*/
            ros::Subscriber sub_ui_cmd;
            /*订阅车辆底层消息*/
            ros::Subscriber sub_veh_st;
            /*订阅cansensor消息*/
            ros::Subscriber sub_cansensor_st;
            /*订阅GPS息*/
            ros::Subscriber sub_gps_st;
            /*订阅规划消息*/
            ros::Subscriber sub_plan_info;
            ros::Subscriber sub_trucks_info;
            /*订阅障碍物消息*/
            ros::Subscriber sub_obst_info;
            /*订阅感知消息*/
            ros::Subscriber sub_percept_data;
            ros::Subscriber sub_percept_wall_data;
            ros::Subscriber sub_percept_map_data;
            /*获取故障状态消息*/
            ros::Subscriber sub_fault_status;
            /*订阅控制消息*/
            ros::Subscriber sub_ctrl_st;
            /*获取控制发给底盘消息*/
            ros::Subscriber sub_ctrl2chas_st;
            /*获取控制跟踪消息*/
            ros::Subscriber sub_tracking_ctrl;
            /*获取行为接口消息*/
            ros::Subscriber sub_behavior_info;
            /*获取行为通信消息*/
            ros::Subscriber sub_behavior_com;
    
            ros::Subscriber sub_object_info;
            /*获取安全接口消息*/
            ros::Subscriber sub_safe_data;
            /*获取网关信号消息*/
            ros::Subscriber sub_gate_info;
            /*获取超车消息*/
            ros::Subscriber sub_over_taking;
            /*获取跟车距离消息*/
            ros::Subscriber sub_follow_distance;
            /*获取车辆障碍物消息*/
            ros::Subscriber sub_vehicle_obstacles;

            

            /*发布决策->调度系统ack消息*/
            ros::Publisher pub_truck_ack;
            std::mutex pub_truck_ack_mtx;

            /*发布决策->调度系统状态消息*/
            ros::Publisher pub_truck_st;
            std::mutex pub_truck_st_mtx;

            /*发布决策->调度系统障碍物消息*/
            ros::Publisher pub_obst_info;
            std::mutex pub_obst_info_mtx;

            /*发布决策->UI节点消息*/
            ros::Publisher pub_decision2UI;
            std::mutex pub_decision2UI_mtx;

            /*发布决策->调度系统 卡车窄路消息*/
            ros::Publisher pub_decision2narrow;
            std::mutex pub_decision2narrow_mtx;
            
            /*发布决策->感知系统 开始建图*/
            ros::Publisher pub_decision2percept;
            std::mutex pub_decision2percept_mtx;
            
            /*发布决策->控制节点消息*/
            ros::Publisher pub_decision2ctrl;
            std::mutex pub_decision2ctrl_mtx;

            /*发布决策->规划节点 任务消息*/
            ros::Publisher pub_decision2plan_task_trigger;
            std::mutex pub_decision2plan_task_trigger_mtx;

            /*发布决策->规划命令消息*/
            ros::Publisher pub_decision2plan_command_trigger;
            std::mutex pub_decision2plan_command_trigger_mtx;

            /*发布决策->规划参数消息*/
            ros::Publisher pub_decision2plan_param;
            std::mutex pub_decision2plan_param_mtx;

            /*发布决策->规划节点 卡车窄路消息*/
            ros::Publisher pub_decision2plan_narrow_trigger;
            std::mutex pub_decision2plan_narrow_trigger_mtx;


        private:
            static Cdecision_GCI *m_pInstance;
            uint32 loop_count = 0; // 发送帧周期计数
            bool m_scheduling_detour = false;
            ros::NodeHandle nodehandle;
        }; // class Cdecision_GCI
    }
}

#endif // DATASTREAM_GCI_H