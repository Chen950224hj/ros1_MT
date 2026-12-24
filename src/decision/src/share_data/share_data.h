#ifndef SHAREDATA_H
#define SHAREDATA_H
#include "common_interface_data.h"
#include <mutex>

namespace zpollo
{
    namespace decider
    {

        struct LogFaultItem
        {
            std::string moduleName;
            std::string faultCode;
            std::string faultName;
            std::string faultDesc;
            std::string faultTime;
            uint8 faultLevel;
        };

        class ShareData
        {
        private:
            //--数据持久化的职责应该归属日志类 Level:Info  这个责任不属于数据管理类 后面要转移
            std::ofstream trace_file;
            std::vector<LogFaultItem> log_fault_list_;
            std::mutex log_fault_mtx_;

            ShareData() {}
            ~ShareData();

            /*删除拷贝构造函数，禁止对象拷贝*/
            ShareData(const ShareData &rShareData) = delete;
            /*删除赋值运算符重载，禁止对象赋值*/
            ShareData &operator=(const ShareData &rShareData) = delete;

        private:
            /*其他软件节点输入消息*/
            UI2DecisionMsgWrapper uI2DecisionMsgWrapperData; /*UI消息*/    
            cansensor::live_state guiLifeSt;                /*gui生命信号消息*/        
            mqtt::Comm mqttCommSt;                /*mqtt消息*/
            mqtt::BackendReply mqttBackAck;                /*mqtt握手消息*/
            mqtt::BrainCommand schedulingCmd;                /*调度系统命令消息*/
            mqtt::BrainSwitch schedulingSwitch;              /*调度系统驾驶模式切换消息*/
            mqtt::Detour schedulingDetour;              /*调度系统绕障消息*/
            mqtt::BrainTempVel schedulingTempVel;              /*调度系统限速消息*/
            mqtt::BrainLight schedulingLight;              /*调度系统灯光消息*/
            mqtt::BrainHorn schedulingHorn;              /*调度系统鸣笛消息*/
            mqtt::IsContinue schedulingIsContinue;             
            mqtt::ParkPotPark schedulingParkPotPark;          
            SchedulingTaskWrapper schedulingTaskWrapperData; /*调度系统任务消息*/
            global_plan::grid_plan globalPlanSt;                /*栅格规划消息*/
            common::Planning2Decision planInfo;            /*规划轨迹消息*/
            common::Mqtt2Planning trucksInfo;       
            vehicle_plan::obstacle_pos obstInfo;                /*障碍物信息*/
            object_msgs::DynamicObjectArray vehicleObstaclesData; /*车辆障碍物消息*/
            decision::msg_Ctrl2Decision ctrlData;              /*控制消息*/
            cansensor::chassis_control ctrl2ChasData; /*控制发给底盘消息*/
            behavior::BehaviorInfo behaviorData; /*行为接口消息*/        
            behavior::Comm behaviorComData; /*行为接口通信消息*/                        
            behavior::ObjectInfo objectinfoData;                     
            model_predictive_control::tracking_control trackingCtrlData; /*控制跟踪消息*/
            obstacle_msg::perception_status perceptData;                    /*感知消息*/
            obstacle_msg::wall_status perceptwallData;                    /*感知挡墙消息*/
            obstacle_msg::mapping_status perceptmapData;                    /*感知建图消息*/
            obstacle_msg::fault_status faultStatusData;                     /*故障状态消息*/
            safety::msg_Safe2Decision safeData; /*安全接口消息*/    
            gpscom::Gpscom gpsInfo;                          /*GPS消息*/
            ChassisStateWrapper chassisStateWrapper;         /*车辆底盘消息*/
            cansensor::can_state cansensorInfo;         /*cansensor状态消息*/
            cansensor::gateway gatewayData;         /*网关消息*/
            mqtt::OverTaking overTakingData;       /*超车消息*/
            mqtt::FollowDistance followDistanceData; /*跟车距离消息*/
            

            /*组包输出消息*/
            decision::msg_Decision2UI pub_decision2UI_msg;
            decision::msg_Decision2Ctrl pub_decision2ctrl_msg;
            decision::msg_Decision2Percept pub_decision2percept_msg;
            decision::msg_Decision2Narrow pub_decision2narrow_msg;
            common::TriggerDes2PlanTask pub_decision2plan_task_msg;
            common::TriggerDes2PlanNarrow pub_decision2plan_narrow_msg;
            common::TriggerDes2PlanCommand pub_decision2plan_command_msg;
            common::TriggerDes2PlanParam pub_decision2plan_param_msg;

            decision::TruckAvoid pub_decision2gms_obst_msg;
            decision::TruckState pub_decision2gms_st_msg;
            decision::TruckAck pub_decision2gms_ack_msg;

            /*UI或调度系统驾驶模式指令*/
            DriverMode drive_mode_share;

            DriveModeInputData dm_input_data_;
            DriveModeOutputData dm_output_data_;

            StateInputData state_input_data_;
            StateOutputData state_output_data_;

            SafetyInputData safety_input_data_;
            SafetyOutputData safety_output_data_;

            NarrowInputData narrow_input_data_;
            NarrowOutputData narrow_output_data_;

            static Paras Kparas;

            //--数据持久化的职责应该归属日志类 Level:Info  这个责任不属于数据管理类 后面要转移
            void OpenTraceFile();
            void closeTraceFile();
            void RefreshFiles();
            std::string GetNameOfTraceFile();
            void WriteFaultLog();
            void WriteFaultLogHead();

        public:
            static ShareData *GetInstance();
            static ShareData *m_pInstance;

            void SetCurrentFaultList(const std::vector<LogFaultItem> &faultList);

            static Paras GetParaInputData();
            static void LoadPara();

            /*外部模块与共享数据接口函数*/
            void SetDriveModeInputData();
            void SetStateInputData();
            void SetSafetyInputData();
            void SetNarrowInputData();

            void GetInputData(StateInputData &data);
            void GetInputData(DriveModeInputData &data);
            void GetInputData(SafetyInputData &data);
            void GetInputData(NarrowInputData &data);
            void GetInputData(Paras &data);

            void SetOutputData(StateOutputData data);
            void SetOutputData(DriveModeOutputData data);
            void SetOutputData(SafetyOutputData data);
            void SetOutputData(NarrowOutputData data);

            void GetOutputData(SafetyOutputData &data);
            void GetOutputData(DriveModeOutputData &data);
            void GetOutputData(StateOutputData &data);
            void GetOutputData(NarrowOutputData &data);

            //--数据持久化的职责应该归属日志类 Level:Info  这个责任不属于数据管理类 后面要转移
            void SaveKeyData();

            cansensor::live_state getGuiLifeSt() const;
            void setGuiLifeSt(const cansensor::live_state &value);

            mqtt::Comm getMqttCommSt() const;
            void setMqttCommSt(const mqtt::Comm &value);

            mqtt::BackendReply getMqttBackAck() const;
            void setMqttBackAck(const mqtt::BackendReply &value);

            global_plan::grid_plan getGlobalPlanSt() const;
            void setGlobalPlanSt(const global_plan::grid_plan &value);            

            mqtt::BrainCommand getSchedulingCmd() const;
            void setSchedulingCmd(const mqtt::BrainCommand &value);

            mqtt::BrainSwitch getSchedulingSwitch() const;
            void setSchedulingSwitch(const mqtt::BrainSwitch &value);

            mqtt::Detour getSchedulingDetour() const;
            void setSchedulingDetour(const mqtt::Detour &value);

            mqtt::BrainTempVel getSchedulingTempVel() const;
            void setSchedulingTempVel(const mqtt::BrainTempVel &value);

            mqtt::BrainLight getSchedulingLight() const;
            void setSchedulingLight(const mqtt::BrainLight &value);

            mqtt::BrainHorn getSchedulingHorn() const;
            void setSchedulingHorn(const mqtt::BrainHorn &value);

            mqtt::IsContinue getSchedulingContinue() const;
            void setSchedulingIsContinue(const mqtt::IsContinue &value);

            mqtt::ParkPotPark getSchedulingParkPotPark() const;
            void setSchedulingParkPotPark(const mqtt::ParkPotPark &value);


            SchedulingTaskWrapper getSchedulingTaskWrapper() const;
            void setSchedulingTaskWrapper(const SchedulingTaskWrapper &value);

            decision::TruckState PackTruckStateMsg();
            decision::TruckAck PackTruckAckMsg(AckType type,  uint16 error_code);
            decision::TruckAvoid PackTruckAvoidMsg();

            UI2DecisionMsgWrapper getUI2DecisionMsgWrapper() const;
            void setUI2DecisionMsgWrapper(const UI2DecisionMsgWrapper &value);

            decision::msg_Decision2UI PackDecision2UIMsg();
            decision::msg_Decision2Narrow PackDecision2NarrowMsg();

            common::TriggerDes2PlanTask PackDecision2PlanTaskTriggerMsg();
            common::TriggerDes2PlanCommand PackDecision2PlanCommandTriggerMsg();
            common::TriggerDes2PlanNarrow PackDecision2PlanNarrowTriggerMsg();
            common::TriggerDes2PlanParam PackDecision2PlanParamMsg();

            common::Planning2Decision getPlanInfo() const;
            void setPlanInfo(const common::Planning2Decision &value);

            common::Mqtt2Planning getTrucksInfo() const;
            void setTrucksInfo(const common::Mqtt2Planning &value);
    
            vehicle_plan::obstacle_pos getObstInfo() const;
            void setObstInfo(const vehicle_plan::obstacle_pos &value);

            obstacle_msg::perception_status getPerceptData() const;
            void setPerceptData(const obstacle_msg::perception_status &value);

            object_msgs::DynamicObjectArray getVehicleObstaclesData() const;
            void setVehicleObstaclesData(const object_msgs::DynamicObjectArray &value);

            obstacle_msg::wall_status getPerceptWallData() const;
            void setPerceptWallData(const obstacle_msg::wall_status &value);

            obstacle_msg::mapping_status getPerceptMapData() const;
            void setPerceptMapData(const obstacle_msg::mapping_status &value);

            obstacle_msg::fault_status getFaultStatusData() const;
            void setFaultStatusData(const obstacle_msg::fault_status &value);

            safety::msg_Safe2Decision getSafeData() const;
            void setSafeData(const safety::msg_Safe2Decision &value);

            decision::msg_Decision2Ctrl PackDecision2CtrlMsg();

            decision::msg_Decision2Percept PackDecision2PerceptMsg(int type);

            decision::msg_Ctrl2Decision getCtrlData() const;
            void setCtrlData(const decision::msg_Ctrl2Decision &value);

            cansensor::chassis_control getCtrl2ChasData() const;
            void setCtrl2ChasData(const  cansensor::chassis_control  &value);

            behavior::BehaviorInfo getBehaviorData() const;
            void setBehaviorData(const  behavior::BehaviorInfo  &value);    

            model_predictive_control::tracking_control getTrackingCtrlData() const;
            void setTrackingCtrlData(const model_predictive_control::tracking_control &value);

            behavior::Comm getBehaviorComData() const;
            void setBehaviorComData(const  behavior::Comm  &value);    
            
            behavior::ObjectInfo getObjectInfoData() const;
            void setObjectInfoData(const  behavior::ObjectInfo  &value);

            ChassisStateWrapper getChassisStateWrapper() const;
            void setChassisStateWrapper(const ChassisStateWrapper &value);

            gpscom::Gpscom getGpsInfo() const;
            void setGpsInfo(const gpscom::Gpscom &value);

            cansensor::can_state getCansensorInfo() const;
            void setCansensorInfo(const cansensor::can_state &value);

            cansensor::gateway getGatewayData() const;
            void setGatewayData(const cansensor::gateway &value);

            mqtt::OverTaking getOverTaking() const;
            void setOverTaking(const mqtt::OverTaking &value);

            mqtt::FollowDistance getFollowDistance() const;
            void setFollowDistance(const mqtt::FollowDistance &value);


            inline PlanCommand getCrrtPlanCmd()

            {
                // LOG(info) << "getCrrtPlanCmd==" << (uint16)state_output_data_.current_plan_command;

                return state_output_data_.current_plan_command;

            }

            inline bool IsTriggerObstPark()
            {
                if (19 == planInfo.primary_fault)
                {
                    return true;
                }
                else
                {
                    return false;
                }
            }

            void PublishDataReset();

            void UpdateSimulateModeChassisState(bool isRestore = false);

            SafetyOutputData getSafety_output_data() const;

            NarrowOutputData getNarrow_output_data() const;

            mutable std::mutex mutex_;

            uint32 m_final_cnt = 0;

            std::mutex  schedulingTask_mtx;

            mutable std::mutex cansensor_mutex_;
        };

    }
}

#endif // SHAREDATA_H