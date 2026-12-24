/***************************************************************************************************************
 ***File name: datastream_gci.cpp
 ***Create date: 2023-09-04
 ***Author: YHH
 ***Function: datastream communication interface
 ***Version: V1.0.0
 ***Remark:
 ***Modify history: First edition created
 ****************************************************************************************************************/
#include "datastream_gci.h"
#include "../decider/driver_mode_decider/drive_mode.h"
#include "../fsm/ui_event.h"

namespace zpollo
{
    namespace decider
    {        
        Cdecision_GCI *Cdecision_GCI::m_pInstance = nullptr;

        Cdecision_GCI::Cdecision_GCI()
        {
            RosInit();
        }

        Cdecision_GCI *Cdecision_GCI::GetInstance()
        {
            if (nullptr == m_pInstance)
            {
                if (nullptr == m_pInstance)
                {
                    m_pInstance = new Cdecision_GCI();
                }
            }
            return m_pInstance;
        }

        void Cdecision_GCI::Action()
        {
            static bool m_obst_stop_flag = false;
            static PlanCommand m_last_plan_cmd = PlanCommand::CLOSE_TASK;
            static bool m_last_is_force_overtaking = false;
            static float64 m_last_limit_vel = 0.0;
            static float64 m_last_follow_distance = 0.0;
            ros::spinOnce();
            ShareData::GetInstance()->PublishDataReset();
            PublishDecision2UIMsg(ShareData::GetInstance()->PackDecision2UIMsg());
            PublishTruckStateMsg(ShareData::GetInstance()->PackTruckStateMsg());
            PublishDecision2NarrowMsg(ShareData::GetInstance()->PackDecision2NarrowMsg());
            if (ShareData::GetInstance()->IsTriggerObstPark())
            {
                if(!m_obst_stop_flag)
                {
                    PublishTruckAvoidMsg(ShareData::GetInstance()->PackTruckAvoidMsg());
                }
                m_obst_stop_flag = true;
            }
            else
            {
                m_obst_stop_flag = false;
            }
            PlanCommand crrt_plan_cmd = ShareData::GetInstance()->getCrrtPlanCmd();
            // bool crrt_is_force_overtaking = false;
            // if(ShareData::GetInstance()->PackDecision2PlanCommandTriggerMsg().active_command.type == 8)
            // {
            //     crrt_is_force_overtaking = true;
            // }
            // else
            // {
            //     crrt_is_force_overtaking = false;
            // }
            // if(crrt_plan_cmd != m_last_plan_cmd ||
            //    crrt_is_force_overtaking != m_last_is_force_overtaking)
            // {
            //     LOG(info) << "规划指令 = " << (uint16)crrt_plan_cmd
            //               << " is_force_overtaking = " << (uint16)crrt_is_force_overtaking;
            //     PublishDecision2PlanCommandTriggerMsg(ShareData::GetInstance()->PackDecision2PlanCommandTriggerMsg());
            // }
            // m_last_plan_cmd = crrt_plan_cmd;
            // m_last_is_force_overtaking = crrt_is_force_overtaking;
            
            if(crrt_plan_cmd != m_last_plan_cmd)
            {
                LOG(info) << "规划指令 = " << (uint16)crrt_plan_cmd;
                PublishDecision2PlanCommandTriggerMsg(ShareData::GetInstance()->PackDecision2PlanCommandTriggerMsg());
            }
            m_last_plan_cmd = crrt_plan_cmd;

            auto param_msg = ShareData::GetInstance()->PackDecision2PlanParamMsg();
            if(param_msg.limit_vel != m_last_limit_vel ||
               param_msg.follow_distance != m_last_follow_distance)
            {
                // LOG(info) << "行驶参数更新: limit_vel=" << param_msg.limit_vel
                //           << " follow_distance=" << param_msg.follow_distance;
                PublishDecision2PlanParamMsg(param_msg);
            }
            m_last_limit_vel = param_msg.limit_vel;
            m_last_follow_distance = param_msg.follow_distance;

            PublishDecision2CtrlMsg(ShareData::GetInstance()->PackDecision2CtrlMsg());
        }


        void Cdecision_GCI::RosInit()
        {
            /*获取gui生命信号消息*/
            sub_gui_st = nodehandle.subscribe("gui_live_count", 1, &Cdecision_GCI::RecvGuiSt, this);
            /*获取mqtt通信消息*/
            sub_mqtt_st = nodehandle.subscribe("mqtt_comm", 1, &Cdecision_GCI::RecvMqttSt, this);
            /*获取mqtt握手消息*/
            sub_mqtt_back_ack = nodehandle.subscribe("backend_reply", 1, &Cdecision_GCI::RecvMqttBackAck, this);            
            /*获取global消息*/
            sub_global_plan = nodehandle.subscribe("/run_global_plan/AliveMode", 1, &Cdecision_GCI::RecvGlobalPlan, this);
            /*获取调度任务命令消息*/
            sub_brain_cmd = nodehandle.subscribe("brain_command", 1, &Cdecision_GCI::RecvBrainCmd, this);
            /*获取调度系统驾驶模式切换消息*/
            sub_brain_switch = nodehandle.subscribe("brain_switch", 1, &Cdecision_GCI::RecvBrainSwitch, this);
            /*获取调度系统绕障消息*/
            sub_brain_detour = nodehandle.subscribe("brain_detour", 1, &Cdecision_GCI::RecvBrainDetour, this);
            /*获取调度系统限速消息*/
            sub_brain_vel = nodehandle.subscribe("brain_temp_vel", 1, &Cdecision_GCI::RecvBrainTempVel, this);
            /*获取调度系统灯光控制消息*/
            sub_brain_light = nodehandle.subscribe("brain_light", 1, &Cdecision_GCI::RecvBrainLight, this);
            /*获取调度系统鸣笛消息*/
            sub_brain_horn = nodehandle.subscribe("brain_horn", 1, &Cdecision_GCI::RecvBrainHorn, this);

            /*获取调度系统任务消息*/
            sub_brain_task = nodehandle.subscribe("brain_task", 1, &Cdecision_GCI::RecvBrainTask, this);

            sub_continue_info = nodehandle.subscribe("isContinue_info", 1, &Cdecision_GCI::RecvIsContinue, this);

            sub_park_pot_park = nodehandle.subscribe("parkSpotPark_info", 1, &Cdecision_GCI::RecvParkPotPark, this);

            /*获取UI消息*/
            sub_ui_cmd = nodehandle.subscribe("msg_UI2decision", 1, &Cdecision_GCI::RecvUICmd, this);
            /*获取规划消息*/
            sub_plan_info = nodehandle.subscribe("des_status_info", 1, &Cdecision_GCI::RecvPlanInfo, this);
            /*获取多个卡车的消息*/
            sub_trucks_info = nodehandle.subscribe("planning_mqtt_info", 1, &Cdecision_GCI::RecvTrucksInfo, this);
            /*获取规划障碍物消息*/
            sub_obst_info = nodehandle.subscribe("obs_info", 1, &Cdecision_GCI::RecvObstInfo, this);
            /*获取gps消息*/
            sub_gps_st = nodehandle.subscribe("gps_data", 1, &Cdecision_GCI::RecvGpsData, this);
            /*获取车辆底层消息*/
            sub_veh_st = nodehandle.subscribe("chassis_state", 1, &Cdecision_GCI::RecvVehSt, this);
            /*获取cansensor状态信息*/
            sub_cansensor_st = nodehandle.subscribe("can_state", 1, &Cdecision_GCI::RecvCansensorSt, this);
            /*获取视觉感知消息*/
            sub_percept_data = nodehandle.subscribe("/perception_status", 1, &Cdecision_GCI::RecvPerceptData, this);
            /*获取视觉感知挡墙消息*/
            sub_percept_wall_data = nodehandle.subscribe("/wall/status", 1, &Cdecision_GCI::RecvPerceptWallData, this);
            /*获取视觉感知建图消息*/
            sub_percept_map_data = nodehandle.subscribe("/mapping/status", 1, &Cdecision_GCI::RecvPerceptMapData, this);
            /*获取故障状态消息*/
            sub_fault_status = nodehandle.subscribe("/fault_status", 1, &Cdecision_GCI::RecvFaultStatus, this);
            /*获取控制消息*/
            sub_ctrl_st = nodehandle.subscribe("msg_ctrl2decision", 1, &Cdecision_GCI::RecvCtrlSt, this);
            /*获取控制发给底盘消息*/
            sub_ctrl2chas_st = nodehandle.subscribe("mpc_control", 1, &Cdecision_GCI::RecvCtrl2ChasSt, this);
            /*获取控制跟踪消息*/
            sub_tracking_ctrl = nodehandle.subscribe("/Data_test", 1, &Cdecision_GCI::RecvTrackingCtrl, this);
            /*获取行为接口消息*/
            sub_behavior_info = nodehandle.subscribe("behavior_info", 1, &Cdecision_GCI::RecvBehaviorInfo, this);
            /*获取行为接口通信消息*/
            sub_behavior_com = nodehandle.subscribe("behavior_comm", 1, &Cdecision_GCI::RecvBehaviorCom, this);

            sub_object_info = nodehandle.subscribe("object_info", 1, &Cdecision_GCI::RecvObjectInfo, this);
            /*获取安全接口消息*/
            sub_safe_data = nodehandle.subscribe("msg_safe2decision", 1, &Cdecision_GCI::RecvSafeData, this);
            /*获取网关信号消息*/
            sub_gate_info = nodehandle.subscribe("gateway_state", 1, &Cdecision_GCI::RecvGatewayInfo, this);
            /*获取超车消息*/
            sub_over_taking = nodehandle.subscribe("overTaking_info", 1, &Cdecision_GCI::RecvOverTaking, this);
            /*获取跟车距离消息*/
            sub_follow_distance = nodehandle.subscribe("followDistance_info", 1, &Cdecision_GCI::RecvFollowDistance, this);
            /*获取车辆障碍物消息*/
            sub_vehicle_obstacles = nodehandle.subscribe(ShareData::GetParaInputData().aeb.AEB_VehicleObstaclesTopic, 1, &Cdecision_GCI::RecvVehicleObstaclesData, this);

            /*决策->调度系统ack*/
            pub_truck_ack = nodehandle.advertise<decision::TruckAck>("truck_ack", 1);
            /*决策->调度系统状态*/
            pub_truck_st = nodehandle.advertise<decision::TruckState>("truck_state", 1);
            /*决策->调度系统障碍物*/
            pub_obst_info = nodehandle.advertise<decision::TruckAvoid>("truck_avoid", 1);
            /*决策->调度系统其余卡车加速度信息*/
            pub_decision2narrow = nodehandle.advertise<decision::msg_Decision2Narrow>("msg_decision2mqtt_narrow", 1);
            /*决策->UI*/
            pub_decision2UI = nodehandle.advertise<decision::msg_Decision2UI>("msg_decision2UI", 1);
            /*决策->控制*/
            pub_decision2ctrl = nodehandle.advertise<decision::msg_Decision2Ctrl>("msg_decision2ctrl", 1);
            /*决策->感知*/
            pub_decision2percept = nodehandle.advertise<decision::msg_Decision2Percept>("msg_decision2percept", 1);
            /*决策<->plan 任务消息*/
            pub_decision2plan_task_trigger = nodehandle.advertise<common::TriggerDes2PlanTask>("trigger_decision2plan_task", 1);
            /*决策<->plan 命令消息*/
            pub_decision2plan_command_trigger = nodehandle.advertise<common::TriggerDes2PlanCommand>("trigger_decision2plan_cmd", 1);
            /*决策<->plan 参数消息*/
            pub_decision2plan_param = nodehandle.advertise<common::TriggerDes2PlanParam>("trigger_decision2plan_param", 1);
            /*决策<->plan 加速度消息*/
            pub_decision2plan_narrow_trigger = nodehandle.advertise<common::TriggerDes2PlanNarrow>("trigger_decision2plan_narrow", 1);
            
        }

        /* 接收gui生命信号*/
        void Cdecision_GCI::RecvGuiSt(const cansensor::live_state &msg)
        {
            ShareData::GetInstance()->setGuiLifeSt(msg);
        }

        /* 接收mqtt消息*/
        void Cdecision_GCI::RecvMqttSt(const mqtt::Comm &msg)
        {
            ShareData::GetInstance()->setMqttCommSt(msg);
        }

        /* 接收mqtt 握手消息*/
        void Cdecision_GCI::RecvMqttBackAck(const mqtt::BackendReply &msg)
        {
            ShareData::GetInstance()->setMqttBackAck(msg);
        }

        /* 接收栅格规划消息*/
        void Cdecision_GCI::RecvGlobalPlan(const global_plan::grid_plan &msg)
        {
            ShareData::GetInstance()->setGlobalPlanSt(msg);
        }

        /* 接收调度任务命令消息*/
        void Cdecision_GCI::RecvBrainCmd(const mqtt::BrainCommand &msg)
        {
            ShareData::GetInstance()->setSchedulingCmd(msg);
        }

        /*获取调度系统驾驶模式切换命令消息*/
        void Cdecision_GCI::RecvBrainSwitch(const mqtt::BrainSwitch &msg)
        {
            ShareData::GetInstance()->setSchedulingSwitch(msg);
        }

        /*获取调度系统绕障消息*/
        void Cdecision_GCI::RecvBrainDetour(const mqtt::Detour &msg)
        {
            ShareData::GetInstance()->setSchedulingDetour(msg);
            m_scheduling_detour = true;
        }

        /*获取调度系统限速消息*/
        void Cdecision_GCI::RecvBrainTempVel(const mqtt::BrainTempVel &msg)
        {
            ShareData::GetInstance()->setSchedulingTempVel(msg);
            PublishTruckAckMsg(ShareData::GetInstance()->PackTruckAckMsg(AckType::TEMPVEL, 0));
        }

        /*获取调度系统灯光控制消息*/
        void Cdecision_GCI::RecvBrainLight(const mqtt::BrainLight &msg)
        {
            ShareData::GetInstance()->setSchedulingLight(msg);
            PublishTruckAckMsg(ShareData::GetInstance()->PackTruckAckMsg(AckType::LIGHT, 0));
        }

        /*获取调度系统鸣笛消息*/
        void Cdecision_GCI::RecvBrainHorn(const mqtt::BrainHorn &msg)
        {
            ShareData::GetInstance()->setSchedulingHorn(msg);
            PublishTruckAckMsg(ShareData::GetInstance()->PackTruckAckMsg(AckType::HORN, 0));
        }

        /* 接收调度系统任务消息*/
        void Cdecision_GCI::RecvBrainTask(const mqtt::BrainTask &msg)
        {
            ShareData::GetInstance()->setSchedulingTaskWrapper(SchedulingTaskWrapper(msg, true));
        }

        /* 接收调度系统任务消息*/
        void Cdecision_GCI::RecvIsContinue(const mqtt::IsContinue &msg)
        {
            ShareData::GetInstance()->setSchedulingIsContinue(msg);
        }

        /* 接收调度系统任务消息*/
        void Cdecision_GCI::RecvParkPotPark(const mqtt::ParkPotPark &msg)
        {
            ShareData::GetInstance()->setSchedulingParkPotPark(msg);
        }

        /* 接收UI节点消息*/
        void Cdecision_GCI::RecvUICmd(const decision::msg_UI2Decision &msg)
        {
            ShareData::GetInstance()->setUI2DecisionMsgWrapper(UI2DecisionMsgWrapper(msg));
        }

        /* 接收规划模块状态消息*/
        void Cdecision_GCI::RecvPlanInfo(const common::Planning2Decision &msg)
        {
            ShareData::GetInstance()->setPlanInfo(msg);
        }

        /* 接收多个卡车状态消息*/
        void Cdecision_GCI::RecvTrucksInfo(const common::Mqtt2Planning &msg)
        {
            ShareData::GetInstance()->setTrucksInfo(msg);
        }

        /* 接收规划模块障碍物消息*/
        void Cdecision_GCI::RecvObstInfo(const vehicle_plan::obstacle_pos &msg)
        {
            ShareData::GetInstance()->setObstInfo(msg);

            // PublishTruckAvoidMsg(ShareData::GetInstance()->PackTruckAvoidMsg());
        }

        /* 接收控制消息*/
        void Cdecision_GCI::RecvCtrlSt(const decision::msg_Ctrl2Decision &msg)
        {
            ShareData::GetInstance()->setCtrlData(msg);
        }

        /* 接收控制发给底盘消息*/
        void Cdecision_GCI::RecvCtrl2ChasSt(const cansensor::chassis_control &msg)
        {
            ShareData::GetInstance()->setCtrl2ChasData(msg);
        }        

        /* 接收控制跟踪消息*/
        void Cdecision_GCI::RecvTrackingCtrl(const model_predictive_control::tracking_control &msg)
        {
            ShareData::GetInstance()->setTrackingCtrlData(msg);
        }

        /* 接收行为接口消息*/
        void Cdecision_GCI::RecvBehaviorInfo(const behavior::BehaviorInfo &msg)
        {
            ShareData::GetInstance()->setBehaviorData(msg);
        }        

        /* 接收行为接口消息*/
        void Cdecision_GCI::RecvBehaviorCom(const behavior::Comm &msg)
        {
            ShareData::GetInstance()->setBehaviorComData(msg);
        }        

        void Cdecision_GCI::RecvObjectInfo(const behavior::ObjectInfo &msg)
        {
            ShareData::GetInstance()->setObjectInfoData(msg);
        }  
        

        /* 接收gps消息*/
        void Cdecision_GCI::RecvGpsData(const gpscom::Gpscom &msg)
        {
            ShareData::GetInstance()->setGpsInfo(msg);
        }

        /* 接收车辆adcu状态消息*/
        void Cdecision_GCI::RecvVehSt(const cansensor::chassis_state &msg)
        {
            ShareData::GetInstance()->setChassisStateWrapper(ChassisStateWrapper(msg));
        }

        /* 接收cansensor状态消息*/
        void Cdecision_GCI::RecvCansensorSt(const cansensor::can_state &msg)
        {
            ShareData::GetInstance()->setCansensorInfo(msg);
        }

        /* 接收网关消息*/
        void Cdecision_GCI::RecvGatewayInfo(const cansensor::gateway &msg)
        {
            ShareData::GetInstance()->setGatewayData(msg);
        }  

        /* 接收超车消息*/
        void Cdecision_GCI::RecvOverTaking(const mqtt::OverTaking &msg)
        {
            ShareData::GetInstance()->setOverTaking(msg);
            PublishTruckAckMsg(ShareData::GetInstance()->PackTruckAckMsg(AckType::OVERTAKING, 0));
        }

        /* 接收跟车距离消息*/
        void Cdecision_GCI::RecvFollowDistance(const mqtt::FollowDistance &msg)
        {
            ShareData::GetInstance()->setFollowDistance(msg);
            PublishTruckAckMsg(ShareData::GetInstance()->PackTruckAckMsg(AckType::FOLLOW_DISTANCE, 0));
        }  

        /* 接收感知消息*/
        void Cdecision_GCI::RecvPerceptData(const obstacle_msg::perception_status &msg)
        {
            ShareData::GetInstance()->setPerceptData(msg);
        }

        /* 接收挡墙消息*/
        void Cdecision_GCI::RecvPerceptWallData(const obstacle_msg::wall_status &msg)
        {
            ShareData::GetInstance()->setPerceptWallData(msg);
        }

        /* 接收建图消息*/
        void Cdecision_GCI::RecvPerceptMapData(const obstacle_msg::mapping_status &msg)
        {
            ShareData::GetInstance()->setPerceptMapData(msg);
        }

        /* 接收故障状态消息*/
        void Cdecision_GCI::RecvFaultStatus(const obstacle_msg::fault_status &msg)
        {
            ShareData::GetInstance()->setFaultStatusData(msg);
        }


        /* 接收安全消息*/
        void Cdecision_GCI::RecvSafeData(const safety::msg_Safe2Decision &msg)
        {
            ShareData::GetInstance()->setSafeData(msg);
        }

        /* 接收车辆障碍物消息*/
        void Cdecision_GCI::RecvVehicleObstaclesData(const object_msgs::DynamicObjectArray &msg)
        {
            ShareData::GetInstance()->setVehicleObstaclesData(msg);
        }

        void Cdecision_GCI::PublishDecision2UIMsg(const decision::msg_Decision2UI &pub_decision2UI_msg)
        {
            static uint16 m_delay_times = 0;

            m_delay_times++;
            if(10 == m_delay_times)
            {
                m_delay_times = 0;
                pub_decision2UI_mtx.lock();
                pub_decision2UI.publish(pub_decision2UI_msg);
                pub_decision2UI_mtx.unlock();
            }
        }

        void Cdecision_GCI::PublishTruckStateMsg(const decision::TruckState &pub_truck_st_msg)
        {
            pub_truck_st_mtx.lock();
            pub_truck_st.publish(pub_truck_st_msg);
            pub_truck_st_mtx.unlock();
        }

        void Cdecision_GCI::PublishTruckAckMsg(const decision::TruckAck pub_truck_ack_msg)
        {
            pub_truck_ack_mtx.lock();
            pub_truck_ack.publish(pub_truck_ack_msg);
            pub_truck_ack_mtx.unlock();
        }

        void Cdecision_GCI::PublishTruckAvoidMsg(const decision::TruckAvoid &pub_obst_info_msg)
        {
            pub_obst_info_mtx.lock();
            pub_obst_info.publish(pub_obst_info_msg);
            pub_obst_info_mtx.unlock();
        }

        void Cdecision_GCI::PublishDecision2PlanTaskTriggerMsg(const common::TriggerDes2PlanTask &pub_decision2plan_task_trigger_msg)
        {
            pub_decision2plan_task_trigger_mtx.lock();
            pub_decision2plan_task_trigger.publish(pub_decision2plan_task_trigger_msg);
            pub_decision2plan_task_trigger_mtx.unlock();
        }

        void Cdecision_GCI::PublishDecision2PlanCommandTriggerMsg(const common::TriggerDes2PlanCommand &pub_decision2plan_command_trigger_msg)
        {
            pub_decision2plan_command_trigger_mtx.lock();
            pub_decision2plan_command_trigger.publish(pub_decision2plan_command_trigger_msg);
            pub_decision2plan_command_trigger_mtx.unlock();
        }

        void Cdecision_GCI::PublishDecision2PlanParamMsg(const common::TriggerDes2PlanParam &pub_decision2plan_param_msg)
        {
            pub_decision2plan_param_mtx.lock();
            pub_decision2plan_param.publish(pub_decision2plan_param_msg);
            pub_decision2plan_param_mtx.unlock();
        }
 

        void Cdecision_GCI::PublishDecision2CtrlMsg(const decision::msg_Decision2Ctrl &pub_decision2ctrl_msg)
        {
            pub_decision2ctrl_mtx.lock();
            pub_decision2ctrl.publish(pub_decision2ctrl_msg);
            pub_decision2ctrl_mtx.unlock();
        }

        void Cdecision_GCI::PublishDecision2PlanNarrowTriggerMsg(const common::TriggerDes2PlanNarrow &pub_decision2plan_narrow_trigger_msg)
        {
            pub_decision2plan_narrow_trigger_mtx.lock();
            pub_decision2plan_narrow_trigger.publish(pub_decision2plan_narrow_trigger_msg);
            pub_decision2plan_narrow_trigger_mtx.unlock();
        }
 

        void Cdecision_GCI::PublishDecision2NarrowMsg(const decision::msg_Decision2Narrow &pub_decision2narrow_msg)
        {
            pub_decision2narrow_mtx.lock();
            pub_decision2narrow.publish(pub_decision2narrow_msg);
            pub_decision2narrow_mtx.unlock();
        }

        void Cdecision_GCI::PublishDecision2PerceptMsg(const decision::msg_Decision2Percept &pub_decision2percept_msg)
        {
            pub_decision2percept_mtx.lock();
            pub_decision2percept.publish(pub_decision2percept_msg);
            pub_decision2percept_mtx.unlock();
        }



        

    }
}