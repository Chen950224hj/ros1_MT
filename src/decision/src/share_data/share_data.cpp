#include <exception>
#include <unistd.h>
#include <fstream>
#include <istream>
#include <iostream>
#include <dirent.h>
#include <algorithm>
#include <stdio.h>
#include <cstdio>
#include <vector>
#include <sys/stat.h>
#include <sys/types.h>
#include <tf/transform_datatypes.h>

#include "../util/common.h"
#include "../util/my_typedef.h"
#include "../config_header/config_io.h"
#include "../config_header/configuration_list.h"
// #include "../record/vas_log.h"
#include "../task/task_factory.h"
#include "../task_manager/task_manager.h"
#include "../task_base/task_base.h"
#include "../decider_constant/decider_constant.h"

#include "../gci/datastream_gci.h"
#include "../safety/fault_upload_utils.h"

#include "share_data.h"


#define MAX_SPEED_LIMIT 30
namespace zpollo
{
    namespace decider
    {

        ShareData *ShareData::m_pInstance = new ShareData();
        Paras ShareData::Kparas = {};

        ShareData *ShareData::GetInstance()
        {
            if (nullptr == m_pInstance)
            {
                if (nullptr == m_pInstance)
                {
                    m_pInstance = new ShareData();
                }
            }
            return m_pInstance;
        }

        ShareData::~ShareData()
        {
            closeTraceFile();
        }

        SafetyOutputData ShareData::getSafety_output_data() const
        {
            return safety_output_data_;
        }

        void ShareData::SetCurrentFaultList(const std::vector<LogFaultItem> &faultList)
        {
            std::lock_guard<std::mutex> lock(log_fault_mtx_);
            log_fault_list_ = faultList;
        }

        NarrowOutputData ShareData::getNarrow_output_data() const
        {
            return narrow_output_data_;
        }

        SchedulingTaskWrapper ShareData::getSchedulingTaskWrapper() const
        {
            return schedulingTaskWrapperData;
        }

        void ShareData::setSchedulingTaskWrapper(const SchedulingTaskWrapper &value)
        {
            schedulingTask_mtx.lock();
            try
            {
                if (DriverMode::Simulate == drive_mode_share || DriverMode::RemoteAutomation == drive_mode_share)
                {
                    if((!safety_output_data_.is_vehicle_motionless) 
                        || (5 != chassisStateWrapper.getVehicleBaseInfo().wagon_status 
                            && 0 != chassisStateWrapper.getVehicleBaseInfo().wagon_status))
                    {
                        safety_input_data_.is_recv_new_task_in_driving = true;
                        LOG(info) << "行驶或者卸载过程中接收到调度任务！";
                    }
                    else
                    {
                        schedulingTaskWrapperData = value;
                        safety_input_data_.is_recv_new_task_in_driving = false;
                        state_input_data_.dispatch_task = schedulingTaskWrapperData.getSchedulingTask(); 

                        bool is_task_info_abnormal = false;
                        if((uint16)schedulingTaskWrapperData.getSchedulingTask().action_number 
                            != (uint16)schedulingTaskWrapperData.getSchedulingTask().action_data.size())
                        {
                            is_task_info_abnormal = true;
                            LOG(info) << "action_number = " << (uint16)schedulingTaskWrapperData.getSchedulingTask().action_number;
                            LOG(info) << "action_data.size = " << (uint16)schedulingTaskWrapperData.getSchedulingTask().action_data.size();
                        }
                        else
                        {
                            for(int i = 0;i < (uint16)schedulingTaskWrapperData.getSchedulingTask().action_number;i++)
                            {
                                if(PlanMode::ROAD_NET_PLAN == (PlanMode)schedulingTaskWrapperData.getSchedulingTask().action_data[i].type)
                                {
                                    uint16 road_num = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_number;
                                    if(road_num != (uint16)schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_code.size()
                                        || road_num != (uint16)schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_code_return.size()
                                        || road_num != (uint16)schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_vel_limit.size())
                                    {
                                        is_task_info_abnormal = true;
                                        LOG(info) << "road_num = " << road_num;
                                        LOG(info) << "road_code.size = " << (uint16)schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_code.size();
                                        LOG(info) << "road_code_return.size = " << (uint16)schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_code_return.size();
                                        LOG(info) << "road_vel_limit.size = " << (uint16)schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_vel_limit.size();
                                    }
                                }
                            }
                        }


                        if(is_task_info_abnormal)
                        {
                            LOG(info) << "调度任务数组信息不匹配！";
                            safety_input_data_.is_task_info_abnormal = true;
                        }
                        else
                        {
                            safety_input_data_.is_task_info_abnormal = false;
                            TaskManager::GetInstance()->setPCurrentTask(TaskFactory::CreateTask(DeciderConstant::DISPATCH_TASK));
                        }
                    }
                    
                }
                else
                {
                    LOG(info) << "未满足待机状态接收到调度任务！";
                }
            }
            catch (std::invalid_argument &e)
            {
                LOG(info) << e.what();
            }
            schedulingTask_mtx.unlock();
        }

        cansensor::live_state ShareData::getGuiLifeSt() const
        {
            return guiLifeSt;
        }

        void ShareData::setGuiLifeSt(const cansensor::live_state &value)
        {
            guiLifeSt = value;
        }

        mqtt::Comm ShareData::getMqttCommSt() const
        {
            return mqttCommSt;
        }

        void ShareData::setMqttCommSt(const mqtt::Comm &value)
        {
            mqttCommSt = value;
        }

        mqtt::BackendReply ShareData::getMqttBackAck() const
        {
            return mqttBackAck;
        }

        void ShareData::setMqttBackAck(const mqtt::BackendReply &value)
        {
            mqttBackAck = value;
        }

        global_plan::grid_plan ShareData::getGlobalPlanSt() const
        {
            return globalPlanSt;
        }

        void ShareData::setGlobalPlanSt(const global_plan::grid_plan &value)
        {
            globalPlanSt = value;
        }
   
        mqtt::BrainCommand ShareData::getSchedulingCmd() const
        {
            return schedulingCmd;
        }

        void ShareData::setSchedulingCmd(const mqtt::BrainCommand &value)
        {
            schedulingCmd = value;
        }

        mqtt::BrainSwitch ShareData::getSchedulingSwitch() const
        {
            return schedulingSwitch;
        }

        mqtt::Detour ShareData::getSchedulingDetour() const
        {
            return schedulingDetour;
        }

        mqtt::BrainTempVel ShareData::getSchedulingTempVel() const
        {
            return schedulingTempVel;
        }

        mqtt::BrainLight ShareData::getSchedulingLight() const
        {
            return schedulingLight;
        }

        mqtt::BrainHorn ShareData::getSchedulingHorn() const
        {
            return schedulingHorn;
        }

        mqtt::IsContinue ShareData::getSchedulingContinue() const
        {
            return schedulingIsContinue;
        }

        mqtt::ParkPotPark ShareData::getSchedulingParkPotPark() const
        {
            return schedulingParkPotPark;
        }

        void ShareData::setSchedulingSwitch(const mqtt::BrainSwitch &value)
        {
            schedulingSwitch = value;
            drive_mode_share = (DriverMode)schedulingSwitch.action;

            if (DriverMode::ManualWork == drive_mode_share)
            {
                LOG(info) << "调度申请人工驾驶！！！";
            }
            else if (DriverMode::RemoteAutomation == drive_mode_share)
            {
                LOG(info) << "调度申请自动驾驶！！！";
                // 自动驾驶授权时，将人工干预状态置为false
                dm_output_data_.is_man_intervent = false;
            }
            else
            {
                LOG(info) << "调度申请驾驶模式异常！！！";
            }
        }

        void ShareData::setSchedulingDetour(const mqtt::Detour &value)
        {
            schedulingDetour = value;
        }

        void ShareData::setSchedulingTempVel(const mqtt::BrainTempVel &value)
        {
            schedulingTempVel = value;
        }

        void ShareData::setSchedulingLight(const mqtt::BrainLight &value)
        {
            schedulingLight = value;
        }

        void ShareData::setSchedulingHorn(const mqtt::BrainHorn &value)
        {
            schedulingHorn = value;
        }

        void ShareData::setSchedulingIsContinue(const mqtt::IsContinue &value)
        {
            schedulingIsContinue = value;
        }

        void ShareData::setSchedulingParkPotPark(const mqtt::ParkPotPark &value)
        {
            schedulingParkPotPark = value;
        }

        UI2DecisionMsgWrapper ShareData::getUI2DecisionMsgWrapper() const
        {
            return uI2DecisionMsgWrapperData;
        }

        void ShareData::setUI2DecisionMsgWrapper(const UI2DecisionMsgWrapper &value)
        {
            uI2DecisionMsgWrapperData = value;
            drive_mode_share = (DriverMode)uI2DecisionMsgWrapperData.getUICmd().drive_mode_cmd;

            static bool m_last_collect_traj_cmd = false;
            static bool m_crrt_collect_traj_cmd = false;

            m_crrt_collect_traj_cmd = uI2DecisionMsgWrapperData.getUICmd().collect_traj_cmd;
            if((DriverMode::ManualWork == drive_mode_share && m_crrt_collect_traj_cmd)
                || (DriverMode::ManualWork == drive_mode_share && m_last_collect_traj_cmd && !m_crrt_collect_traj_cmd))

            {
                Cdecision_GCI::GetInstance()->PublishDecision2PlanTaskTriggerMsg(PackDecision2PlanTaskTriggerMsg());

            }
            m_last_collect_traj_cmd = m_crrt_collect_traj_cmd;

            try
            {
                if (DriverMode::Simulate == drive_mode_share || DriverMode::LocalAutomation == drive_mode_share)
                {
                    if (uI2DecisionMsgWrapperData.getUICmd().trace_traj_cmd)
                    {
                        // TaskManager::GetInstance()->Enqueue(TaskFactory::CreateTask(DeciderConstant::UI_TRACK_TASK));
                        TaskManager::GetInstance()->setPCurrentTask(TaskFactory::CreateTask(DeciderConstant::UI_TRACK_TASK));
                    }
                }
            }
            catch (std::invalid_argument &e)
            {
                LOG(info) << "UI轨迹跟踪任务值不在协议约定范围内：" << e.what();
            }

            if (DriverMode::ManualWork == drive_mode_share)
            {
                LOG(info) << "UI申请人工驾驶！！！";
            }
            else if (DriverMode::LocalAutomation == drive_mode_share)
            {
                LOG(info) << "UI申请自动驾驶！！！";
                // 自动驾驶授权时，将人工干预状态置为false
                dm_output_data_.is_man_intervent = false;
            }
            else if (DriverMode::Simulate == drive_mode_share)
            {
                LOG(info) << "UI申请仿真模式！！！";
            }
            else
            {
                LOG(info) << "UI申请驾驶模式异常！！！";
            }
        }

        decision::msg_Ctrl2Decision ShareData::getCtrlData() const
        {
            return ctrlData;
        }

        void ShareData::setCtrlData(const decision::msg_Ctrl2Decision &value)
        {
            ctrlData = value;
        }

       cansensor::chassis_control ShareData::getCtrl2ChasData() const
        {
            return ctrl2ChasData;
        }

        void ShareData::setCtrl2ChasData(const  cansensor::chassis_control  &value)
        {
            ctrl2ChasData = value;
        }

        behavior::BehaviorInfo ShareData::getBehaviorData() const
        {
            return behaviorData;
        }

        void ShareData::setBehaviorData(const behavior::BehaviorInfo  &value)
        {
            behaviorData = value;
        }  

        model_predictive_control::tracking_control ShareData::getTrackingCtrlData() const
        {
            return trackingCtrlData;
        }

        void ShareData::setTrackingCtrlData(const model_predictive_control::tracking_control &value)
        {
            trackingCtrlData = value;
        }

        behavior::ObjectInfo ShareData::getObjectInfoData() const
        {
            return objectinfoData;
        }

        void ShareData::setObjectInfoData(const behavior::ObjectInfo  &value)
        {
            objectinfoData = value;
        }  

        behavior::Comm ShareData::getBehaviorComData() const
        {
            return behaviorComData;
        }

        void ShareData::setBehaviorComData(const  behavior::Comm  &value)
        {
            behaviorComData = value;
        }  

        obstacle_msg::perception_status ShareData::getPerceptData() const
        {
            return perceptData;
        }

        void ShareData::setPerceptData(const obstacle_msg::perception_status &value)
        {
            perceptData = value;
        }

        object_msgs::DynamicObjectArray ShareData::getVehicleObstaclesData() const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return vehicleObstaclesData;
        }

        void ShareData::setVehicleObstaclesData(const object_msgs::DynamicObjectArray &value)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            vehicleObstaclesData = value;
        }

        obstacle_msg::wall_status ShareData::getPerceptWallData() const
        {
            return perceptwallData;
        }

        void ShareData::setPerceptWallData(const obstacle_msg::wall_status &value)
        {
            perceptwallData = value;
        }

        obstacle_msg::mapping_status ShareData::getPerceptMapData() const
        {
            return perceptmapData;
        }

        void ShareData::setPerceptMapData(const obstacle_msg::mapping_status &value)
        {
            perceptmapData = value;
        }

        obstacle_msg::fault_status ShareData::getFaultStatusData() const
        {
            return faultStatusData;
        }

        void ShareData::setFaultStatusData(const obstacle_msg::fault_status &value)
        {
            faultStatusData = value;
        }

        safety::msg_Safe2Decision ShareData::getSafeData() const
        {
            return safeData;
        }

        void ShareData::setSafeData(const safety::msg_Safe2Decision &value)
        {
            safeData = value;
        }     

        vehicle_plan::obstacle_pos ShareData::getObstInfo() const
        {
            return obstInfo;
        }

        void ShareData::setObstInfo(const vehicle_plan::obstacle_pos &value)
        {
            obstInfo = value;
        }

        common::Planning2Decision ShareData::getPlanInfo() const
        {
            return planInfo;
        }

        void ShareData::setPlanInfo(const common::Planning2Decision &value)
        {
            planInfo = value;
        }

        common::Mqtt2Planning ShareData::getTrucksInfo() const
        {
            return trucksInfo;
        }

        void ShareData::setTrucksInfo(const common::Mqtt2Planning &value)
        {
            trucksInfo = value;
        }

        gpscom::Gpscom ShareData::getGpsInfo() const
        {
            return gpsInfo;
        }

        void ShareData::setGpsInfo(const gpscom::Gpscom &value)
        {
            gpsInfo = value;
        }

        ChassisStateWrapper ShareData::getChassisStateWrapper() const
        {
            return chassisStateWrapper;
        }

        cansensor::gateway ShareData::getGatewayData() const
        {
            return gatewayData;
        }

        void ShareData::setGatewayData(const cansensor::gateway &value)
        {
            gatewayData = value;
        }

        mqtt::OverTaking ShareData::getOverTaking() const
        {
            return overTakingData;
        }

        void ShareData::setOverTaking(const mqtt::OverTaking &value)
        {
            overTakingData = value;
        }

        mqtt::FollowDistance ShareData::getFollowDistance() const
        {
            return followDistanceData;
        }

        void ShareData::setFollowDistance(const mqtt::FollowDistance &value)
        {
            followDistanceData = value;
        }

        void ShareData::setChassisStateWrapper(const ChassisStateWrapper &value)
        {
            chassisStateWrapper = value;
            if (chassisStateWrapper.IsVehicleExistIntervention())
            {
                drive_mode_share = DriverMode::ManualWork;
            }
        }

        void ShareData::setCansensorInfo(const cansensor::can_state &value)
        {
            std::lock_guard<std::mutex> lock(cansensor_mutex_);
            cansensorInfo = value;
        }

        cansensor::can_state ShareData::getCansensorInfo() const
        {
            std::lock_guard<std::mutex> lock(cansensor_mutex_);
            return cansensorInfo;
        }

        void ShareData::GetInputData(DriveModeInputData &data)
        {
            if (typeid(data) == typeid(DriveModeInputData))
            {
                data = dm_input_data_;
            }
        }

        void ShareData::GetInputData(StateInputData &data)
        {
            if (typeid(data) == typeid(StateInputData))
            {
                data = state_input_data_;
            }
        }

        void ShareData::GetInputData(SafetyInputData &data)
        {
            if (typeid(data) == typeid(SafetyInputData))
            {
                data = safety_input_data_;
            }
        }

        void ShareData::GetInputData(NarrowInputData &data)
        {
            if (typeid(data) == typeid(NarrowInputData))
            {
                data = narrow_input_data_;
            }
        }

        void ShareData::GetInputData(Paras &data)
        {
            if (typeid(data) == typeid(Paras))
            {
                data = Kparas;
            }
        }

        Paras ShareData::GetParaInputData()
        {
            return Kparas;
        }

        void ShareData::GetOutputData(SafetyOutputData &data)
        {
            if (typeid(data) == typeid(SafetyOutputData))
            {
                data = safety_output_data_;
            }
        }

        void ShareData::GetOutputData(NarrowOutputData &data)
        {
            if (typeid(data) == typeid(NarrowOutputData))
            {
                data = narrow_output_data_;
            }
        }

        void ShareData::GetOutputData(DriveModeOutputData &data)
        {
            if (typeid(data) == typeid(DriveModeOutputData))
            {
                data = dm_output_data_;
            }
        }

        void ShareData::GetOutputData(StateOutputData &data)
        {
            if (typeid(data) == typeid(StateOutputData))
            {
                data = state_output_data_;
            }
        }

        void ShareData::SetOutputData(StateOutputData data)
        {
            if (typeid(data) == typeid(StateOutputData))
            {
                state_output_data_ = data;
            }
        }

        void ShareData::SetOutputData(DriveModeOutputData data)
        {
            if (typeid(data) == typeid(DriveModeOutputData))
            {
                dm_output_data_ = data;
            }
        }

        void ShareData::SetOutputData(SafetyOutputData data)
        {
            if (typeid(data) == typeid(SafetyOutputData))
            {
                safety_output_data_ = data;
            }
        }

        void ShareData::SetOutputData(NarrowOutputData data)
        {
            if (typeid(data) == typeid(NarrowOutputData))
            {
                narrow_output_data_ = data;
            }
        }
        /*@brief 加载配置文件 */
        void ShareData::LoadPara()
        {
            // initLog();
            Config::UseDefaultPath(std::string("decisioncfg.ini"));

            Kparas.vehicle.length = Config::Get<float32>("Vehicle", "length");
            Kparas.vehicle.width = Config::Get<float32>("Vehicle", "width");
            Kparas.vehicle.height = Config::Get<float32>("Vehicle", "height");
            Kparas.vehicle.wheelBase = Config::Get<float32>("Vehicle", "wheelbase");
            Kparas.vehicle.rear_overhang = Config::Get<float32>("Vehicle", "rear_overhang");
            Kparas.vehicle.code = Config::Get<float32>("Vehicle", "code");

            Kparas.controller.DestinationError = Config::Get<float32>("Controller", "DestinationError");
            Kparas.controller.SafeStopDistance = Config::Get<float32>("Controller", "SafeStopDistance");
            Kparas.controller.SafeStopDec = Config::Get<float32>("Controller", "SafeStopDec");
            Kparas.controller.EmergStopDec = Config::Get<float32>("Controller", "EmergStopDec");
            Kparas.controller.StartAcc = Config::Get<float32>("Controller", "StartAcc");
            Kparas.controller.FrictCoefficient = Config::Get<float32>("Controller", "FrictCoefficient");
            Kparas.controller.RoadLoadForwardSpeed = Config::Get<float32>("Controller", "RoadLoadForwardSpeed");
            Kparas.controller.RoadLoadBackSpeed = Config::Get<float32>("Controller", "RoadLoadBackSpeed");
            Kparas.controller.RoadUnloadForwardSpeed = Config::Get<float32>("Controller", "RoadUnloadForwardSpeed");
            Kparas.controller.RoadUnloadBackSpeed = Config::Get<float32>("Controller", "RoadUnloadBackSpeed");
            Kparas.controller.GripForwardSpeed = Config::Get<float32>("Controller", "GripForwardSpeed");
            Kparas.controller.GripBackSpeed = Config::Get<float32>("Controller", "GripBackSpeed");
            Kparas.controller.ObstStopDist_20kmh = Config::Get<float32>("Controller", "ObstStopDist_20kmh");
            Kparas.controller.ObstStopDist_15kmh = Config::Get<float32>("Controller", "ObstStopDist_15kmh");
            Kparas.controller.ObstStopDist_10kmh = Config::Get<float32>("Controller", "ObstStopDist_10kmh");
            Kparas.controller.ObstStopDist_5kmh = Config::Get<float32>("Controller", "ObstStopDist_5kmh");
            Kparas.controller.MaxLineOffset = Config::Get<float32>("Controller", "MaxLineOffset");            
            Kparas.controller.BehaviorSwitch = Config::Get<float32>("Controller", "BehaviorSwitch");
            
            Kparas.threshold.MainThreadFreq = Config::Get<uint32>("Threshold", "MainThreadFreq");
            Kparas.threshold.CommThreadFreq = Config::Get<uint32>("Threshold", "CommThreadFreq");
            Kparas.threshold.ObstRemoveTimes = Config::Get<uint32>("Threshold", "ObstRemoveTimes");
            Kparas.threshold.HeartCkcTimes = Config::Get<uint32>("Threshold", "HeartCkcTimes");
            Kparas.threshold.SpeedCkcTimes = Config::Get<uint32>("Threshold", "SpeedCkcTimes");            
            Kparas.threshold.SpeedThreshold = Config::Get<uint32>("Threshold", "SpeedThreshold");
            Kparas.threshold.FileSaveCycles = Config::Get<uint32>("Threshold", "FileSaveCycles");
            Kparas.threshold.Filenum = Config::Get<uint32>("Threshold", "Filenum");
            Kparas.threshold.LiftDriveTimes = Config::Get<uint32>("Threshold", "LiftDriveTimes");
	        Kparas.threshold.HornTimes = Config::Get<uint32>("Threshold", "HornTimes");   
            Kparas.threshold.StartDelayTimes = Config::Get<uint32>("Threshold", "StartDelayTimes");               
            Kparas.threshold.DebounceTimes = Config::Get<uint32>("Threshold", "DebounceTimes");    
            Kparas.threshold.RollbackCkcTimes = Config::Get<uint32>("Threshold", "RollbackCkcTimes");    
            Kparas.threshold.RollbackSpeedThreshold = Config::Get<uint32>("Threshold", "RollbackSpeedThreshold");    
            Kparas.threshold.BrakePedalThreshold = Config::Get<uint32>("Threshold", "BrakePedalThreshold");    
            Kparas.threshold.DumpSpeedThreshold = Config::Get<uint32>("Threshold", "DumpSpeedThreshold");    
            Kparas.threshold.DumpCkcTimes = Config::Get<uint32>("Threshold", "DumpCkcTimes");    
            Kparas.threshold.DumpPositionCkcTimes = Config::Get<uint32>("Threshold", "DumpPositionCkcTimes");    
            Kparas.threshold.DumpHoldTimeThreshold = Config::Get<uint32>("Threshold", "DumpHoldTimeThreshold");    
            Kparas.threshold.WallDetectStartDist = Config::Get<float32>("Threshold", "WallDetectStartDist");
            Kparas.threshold.WallDetectStopDist = Config::Get<float32>("Threshold", "WallDetectStopDist");
            
            Kparas.version.SoftwareVersion_x = Config::Get<uint32>("Version", "SoftwareVersion_x");
            Kparas.version.SoftwareVersion_y = Config::Get<uint32>("Version", "SoftwareVersion_y");
            Kparas.version.SoftwareVersion_z = Config::Get<uint32>("Version", "SoftwareVersion_z");
            Kparas.version.SoftwareVersion = Config::Get<std::string>("Version", "SoftwareVersion");

            Kparas.narrow_road.t_th = Config::Get<float32>("narrow_road", "t_th");
            Kparas.narrow_road.a_max = Config::Get<float32>("narrow_road", "a_max");
            Kparas.narrow_road.a_min = Config::Get<float32>("narrow_road", "a_min");
            Kparas.narrow_road.alpha = Config::Get<float32>("narrow_road", "alpha");
            Kparas.narrow_road.beta = Config::Get<float32>("narrow_road", "beta");
            Kparas.narrow_road.gamma = Config::Get<float32>("narrow_road", "gamma");
            Kparas.narrow_road.start_narrow_point_x = Config::Get<float32>("narrow_road", "start_narrow_point_x");
            Kparas.narrow_road.start_narrow_point_y = Config::Get<float32>("narrow_road", "start_narrow_point_y");
            Kparas.narrow_road.over_narrow_point_x = Config::Get<float32>("narrow_road", "over_narrow_point_x");
            Kparas.narrow_road.over_narrow_point_y = Config::Get<float32>("narrow_road", "over_narrow_point_y");
            Kparas.narrow_road.start_conflict_point_x = Config::Get<float32>("narrow_road", "start_conflict_point_x");
            Kparas.narrow_road.start_conflict_point_y = Config::Get<float32>("narrow_road", "start_conflict_point_y");
            Kparas.narrow_road.over_conflict_point_x = Config::Get<float32>("narrow_road", "over_conflict_point_x");
            Kparas.narrow_road.over_conflict_point_y = Config::Get<float32>("narrow_road", "over_conflict_point_y");

            Kparas.aeb.AEB_Enable = Config::Get<uint32>("AEB", "AEB_Enable");
            Kparas.aeb.AEB_SensorSource = Config::Get<uint32>("AEB", "AEB_SensorSource");
            Kparas.aeb.AEB_VehicleObstaclesTopic = Config::Get<std::string>("AEB", "AEB_VehicleObstaclesTopic");
            Kparas.aeb.AEB_MinSpeed = Config::Get<float32>("AEB", "AEB_MinSpeed");
            Kparas.aeb.AEB_ReactionTime = Config::Get<float32>("AEB", "AEB_ReactionTime");
            Kparas.aeb.AEB_MaxDeceleration = Config::Get<float32>("AEB", "AEB_MaxDeceleration");
            Kparas.aeb.AEB_SafetyMargin = Config::Get<float32>("AEB", "AEB_SafetyMargin");
            Kparas.aeb.AEB_TTC_Emergency = Config::Get<float32>("AEB", "AEB_TTC_Emergency");
            Kparas.aeb.AEB_TTC_Medium = Config::Get<float32>("AEB", "AEB_TTC_Medium");
            Kparas.aeb.AEB_TTC_Mild = Config::Get<float32>("AEB", "AEB_TTC_Mild");
            Kparas.aeb.AEB_TTC_Warning = Config::Get<float32>("AEB", "AEB_TTC_Warning");
            Kparas.aeb.AEB_ConfirmFrames = Config::Get<float32>("AEB", "AEB_ConfirmFrames");
            Kparas.aeb.AEB_LateralMargin = Config::Get<float32>("AEB", "AEB_LateralMargin");
            Kparas.aeb.AEB_safety_distance = Config::Get<float32>("AEB", "AEB_safety_distance");
        }

        void ShareData::SetDriveModeInputData()
        {
            static  DriverMode  m_last_drivemode = DriverMode::ManualWork;
            static  DriverMode  m_crrt_drivemode = DriverMode::ManualWork;

            m_crrt_drivemode = dm_output_data_.current_drive_mode;
            if((DriverMode::RemoteAutomation == m_last_drivemode || DriverMode::LocalAutomation == m_last_drivemode)
                &&  DriverMode::ManualWork == m_crrt_drivemode)
            {
                drive_mode_share = DriverMode::ManualWork; 
            }
            m_last_drivemode = m_crrt_drivemode;

            if (dm_output_data_.is_man_intervent)
            {
                drive_mode_share = DriverMode::ManualWork;                
            }

            dm_input_data_.vehicle_base_info = chassisStateWrapper.getVehicleBaseInfo();
            dm_input_data_.drive_mode_share = drive_mode_share;
            dm_input_data_.is_vehicle_motionless = safety_output_data_.is_vehicle_motionless;
            //dm_input_data_.is_exist_fault = safety_output_data_.IsExistFault();
            dm_input_data_.is_exist_fault = false;
            dm_input_data_.fliter_current_driving_state = safety_output_data_.fliter_current_driving_state;
            dm_input_data_.fliter_brake_pedel_state = safety_output_data_.fliter_brake_pedel_state;
            dm_input_data_.fliter_ehi_operation_state = safety_output_data_.fliter_ehi_operation_state;
        }

        void ShareData::SetSafetyInputData()
        {
            safety_input_data_.gui_life_data = guiLifeSt;
            safety_input_data_.cansensor_st = getCansensorInfo();            
            safety_input_data_.mqtt_data = mqttCommSt;
            safety_input_data_.ui_ctrl_cmd = uI2DecisionMsgWrapperData.getUICmd();
            safety_input_data_.vehicle_base_info = chassisStateWrapper.getVehicleBaseInfo();
            safety_input_data_.gps_info = gpsInfo;
            safety_input_data_.dispatch_task = schedulingTaskWrapperData.getSchedulingTask();
            safety_input_data_.planInfo = planInfo;
            safety_input_data_.global_plan= globalPlanSt;
            safety_input_data_.ctrl_data = ctrlData;
            safety_input_data_.tracking_ctrl = trackingCtrlData;
            safety_input_data_.behaviorComData = behaviorComData;            
            safety_input_data_.percept_data = perceptData;      
            safety_input_data_.perceptwall_data = perceptwallData;   
            safety_input_data_.perceptmap_data = perceptmapData;
            safety_input_data_.fault_status_data = faultStatusData;
            safety_input_data_.safeData = safeData;    
            // safety_input_data_.ctrl2ChasData = ctrl2ChasData;
            safety_input_data_.obstacle_dist = obstInfo.dis;
            safety_input_data_.obstacle_lifecn = obstInfo.life_count;

            safety_input_data_ .obst_stop_dist_20kmh = Kparas.controller.ObstStopDist_20kmh;
            safety_input_data_ .obst_stop_dist_15kmh = Kparas.controller.ObstStopDist_15kmh;
            safety_input_data_ .obst_stop_dist_10kmh = Kparas.controller.ObstStopDist_10kmh;
            safety_input_data_ .obst_stop_dist_5kmh = Kparas.controller.ObstStopDist_5kmh;
            
            safety_input_data_ .SpeedCkcTimes = Kparas.threshold.SpeedCkcTimes;
            safety_input_data_ .HeartCkcTimes = Kparas.threshold.HeartCkcTimes;      
            safety_input_data_ .StartDelayTimes = Kparas.threshold.StartDelayTimes;      
            safety_input_data_ .SpeedThreshold = Kparas.threshold.SpeedThreshold;

            safety_input_data_ .is_start_dump  = state_output_data_.is_start_dump;

            safety_input_data_ .RollbackCkcTimes = Kparas.threshold.RollbackCkcTimes;
            safety_input_data_ .RollbackSpeedThreshold = Kparas.threshold.RollbackSpeedThreshold;
            safety_input_data_ .BrakePedalThreshold = Kparas.threshold.BrakePedalThreshold;
            safety_input_data_ .DumpSpeedThreshold = Kparas.threshold.DumpSpeedThreshold;
            safety_input_data_ .DumpCkcTimes = Kparas.threshold.DumpCkcTimes;
            safety_input_data_ .DumpPositionCkcTimes = Kparas.threshold.DumpPositionCkcTimes;
            safety_input_data_ .DumpHoldTimeThreshold = Kparas.threshold.DumpHoldTimeThreshold;

            safety_input_data_.current_action_state = state_output_data_.current_action_state;
            safety_input_data_.current_drive_mode = dm_output_data_.current_drive_mode;
            safety_input_data_.vehicleObstaclesData = getVehicleObstaclesData();

            safety_input_data_.over_taking_data = overTakingData;
            safety_input_data_.follow_distance_data = followDistanceData;

            safety_input_data_.ack_reply = mqttBackAck.reply;
        }

        void ShareData::SetNarrowInputData()
        {
            narrow_input_data_.gui_life_data = guiLifeSt;
            narrow_input_data_.cansensor_st = cansensorInfo;;            
            narrow_input_data_.mqtt_data = mqttCommSt;
            narrow_input_data_.ui_ctrl_cmd = uI2DecisionMsgWrapperData.getUICmd();
            narrow_input_data_.vehicle_base_info = chassisStateWrapper.getVehicleBaseInfo();
            narrow_input_data_.gps_info = gpsInfo;
            narrow_input_data_.planInfo = planInfo;
            narrow_input_data_.global_plan= globalPlanSt;
            narrow_input_data_.ctrl_data = ctrlData;
            narrow_input_data_.behaviorComData = behaviorComData;            
            narrow_input_data_.percept_data = perceptData;      
            narrow_input_data_.safeData = safeData;    
            narrow_input_data_.obstacle_dist = obstInfo.dis;
            narrow_input_data_.obstacle_lifecn = obstInfo.life_count;
            narrow_input_data_ .obst_stop_dist_20kmh = Kparas.controller.ObstStopDist_20kmh;
            narrow_input_data_ .obst_stop_dist_15kmh = Kparas.controller.ObstStopDist_15kmh;
            narrow_input_data_ .obst_stop_dist_10kmh = Kparas.controller.ObstStopDist_10kmh;
            narrow_input_data_ .obst_stop_dist_5kmh = Kparas.controller.ObstStopDist_5kmh;
            narrow_input_data_.trucksInfo = trucksInfo;
            narrow_input_data_ .SpeedCkcTimes = Kparas.threshold.SpeedCkcTimes;
            narrow_input_data_ .HeartCkcTimes = Kparas.threshold.HeartCkcTimes;      
            narrow_input_data_ .StartDelayTimes = Kparas.threshold.StartDelayTimes;      
            narrow_input_data_ .SpeedThreshold = Kparas.threshold.SpeedThreshold;

            narrow_input_data_.current_action_state = state_output_data_.current_action_state;
            narrow_input_data_.current_drive_mode = dm_output_data_.current_drive_mode;

            narrow_input_data_.ack_reply = mqttBackAck.reply;
        }

        void ShareData::SetStateInputData()
        {
            state_input_data_.vehicle_base_info = chassisStateWrapper.getVehicleBaseInfo();
            state_input_data_.dispatch_task = schedulingTaskWrapperData.getSchedulingTask();
            state_input_data_.behaviorData = behaviorData;
            state_input_data_.planInfo = planInfo;
            state_input_data_.tracking_ctrl = trackingCtrlData;
            state_input_data_.gps_info = gpsInfo;

            state_input_data_.schedulingCmd = (TaskCmd)schedulingCmd.action;
            state_input_data_.current_drive_mode = dm_output_data_.current_drive_mode;

            state_input_data_.is_agreed_exception = safety_output_data_.is_agreed_exception; 
            state_input_data_.is_emerg_fault = safety_output_data_.is_emerg_fault;
            state_input_data_.is_general_fault = safety_output_data_.is_general_fault;
            state_input_data_.is_traj_end = safety_output_data_.is_traj_end;
            if(safety_output_data_.is_traj_end)
            {
                m_final_cnt++;
            }         
            state_input_data_.is_vehicle_motionless = safety_output_data_.is_vehicle_motionless;
            state_input_data_.is_aeb_triggered = safety_output_data_.aeb_triggered;
           
            state_input_data_.obst_mode = obstInfo.obs_mode;
            state_input_data_.behavior_switch = Kparas.controller.BehaviorSwitch;
            
            state_input_data_.brake_measure = safeData.brake_measures;

            state_input_data_.is_temp_detour = schedulingDetour.action;   
            state_input_data_.is_temp_over_taking = overTakingData.action;
            state_input_data_.is_temp_speed_limit = (uint16)schedulingTempVel.isEnabled;  

            float64 tireLocation = chassisStateWrapper.getVehicleBaseInfo().TPMS_TireLocation;
            const int validTireIds[] = {0, 1, 16, 17, 18, 19, 32, 33, 34, 35};
            int index = -1;
            for(int i = 0; i < 10; i++) {
                if(tireLocation == validTireIds[i]) {
                    index = i;
                    break;
                }
            }
            if(index >= 0) {
                state_input_data_.tire_id[index] = tireLocation;
                state_input_data_.tire_press[index] = chassisStateWrapper.getVehicleBaseInfo().TPMS_TirePress;
                state_input_data_.tire_temp[index] = chassisStateWrapper.getVehicleBaseInfo().TPMS_TireTemp;
            }

        }

        /*************************************************
         * Function:PackTruckAckMsg
         * Description:组包决策消息(发给调度系统ACK消息)
         * Pa】ram:
         * Author: Creat by YHH
         * Data: Creat 2023-12-26；Modify 20240906
         * Return:
         *************************************************/
        decision::TruckAck ShareData::PackTruckAckMsg(AckType type,  uint16 error_code)
        {
            pub_decision2gms_ack_msg.type = (int8)type;
            
            if(0 == error_code)
            {
                pub_decision2gms_ack_msg.status = 0;
            }
            else
            {
                pub_decision2gms_ack_msg.status = 1;
            }

            if(AckType::TASK == type)
            {
                pub_decision2gms_ack_msg.task_id = schedulingTaskWrapperData.getSchedulingTask().task_id;
                pub_decision2gms_ack_msg.msg_id = schedulingTaskWrapperData.getSchedulingTask().msg_id;
                pub_decision2gms_ack_msg.task_error_code = error_code;
                pub_decision2gms_ack_msg.cmd_error_code = 0;
                pub_decision2gms_ack_msg.switch_error_code = 0;
                pub_decision2gms_ack_msg.detour_error_code = 0;
            }
            else if(AckType::CMD == type)
            {
                pub_decision2gms_ack_msg.task_id = "";
                pub_decision2gms_ack_msg.msg_id = schedulingCmd.msgid;
                pub_decision2gms_ack_msg.task_error_code = 0;
                pub_decision2gms_ack_msg.cmd_error_code = error_code;
                pub_decision2gms_ack_msg.switch_error_code = 0;
                pub_decision2gms_ack_msg.detour_error_code = 0;
            }
            else if(AckType::SWITCH == type)
            {
                pub_decision2gms_ack_msg.task_id = "";
                pub_decision2gms_ack_msg.msg_id = "";   
                pub_decision2gms_ack_msg.cmd_error_code = 0;
                pub_decision2gms_ack_msg.task_error_code = 0;
                pub_decision2gms_ack_msg.switch_error_code = error_code;
                pub_decision2gms_ack_msg.detour_error_code = 0;
            }
            else if(AckType::DETOUR == type)
            {
                pub_decision2gms_ack_msg.task_id = "";
                pub_decision2gms_ack_msg.msg_id = schedulingDetour.msgid;
                pub_decision2gms_ack_msg.cmd_error_code = 0;
                pub_decision2gms_ack_msg.task_error_code = 0;
                pub_decision2gms_ack_msg.switch_error_code = 0;
                pub_decision2gms_ack_msg.detour_error_code = error_code;
            }
            else
            {
                if(AckType::TEMPVEL == type)
                {
                    pub_decision2gms_ack_msg.task_id = schedulingTempVel.taskId;
                    pub_decision2gms_ack_msg.msg_id = schedulingTempVel.msgID;                
                }
                else if(AckType::LIGHT == type)
                {
                    pub_decision2gms_ack_msg.task_id = schedulingLight.taskId;
                    pub_decision2gms_ack_msg.msg_id = schedulingLight.msgID;                
                }           
                else if(AckType::HORN == type)
                {
                    pub_decision2gms_ack_msg.task_id = schedulingHorn.taskId;
                    pub_decision2gms_ack_msg.msg_id = schedulingHorn.msgID;                
                }
                else if(AckType::OVERTAKING == type)
                {
                    pub_decision2gms_ack_msg.task_id = "";
                    pub_decision2gms_ack_msg.msg_id = overTakingData.msgID;
                }
                else if(AckType::FOLLOW_DISTANCE == type)
                {
                    pub_decision2gms_ack_msg.task_id = followDistanceData.taskID;
                    pub_decision2gms_ack_msg.msg_id = followDistanceData.msgID;
                }
                else
                {
                    pub_decision2gms_ack_msg.task_id = "";
                    pub_decision2gms_ack_msg.msg_id = "";   
                }   
                
                pub_decision2gms_ack_msg.cmd_error_code = 0;
                pub_decision2gms_ack_msg.task_error_code = 0;
                pub_decision2gms_ack_msg.switch_error_code = 0;
                pub_decision2gms_ack_msg.detour_error_code = 0;                
            }

            return pub_decision2gms_ack_msg;
        }

        /*************************************************
         * Function:PackTruckAvoidMsg
         * Description:组包决策消息(发给调度系统障碍物消息)
         * Param:
         * Author: Creat by YHH
         * Data: Creat 2023-12-27
         * Return:
         *************************************************/
        decision::TruckAvoid ShareData::PackTruckAvoidMsg()
        {
            pub_decision2gms_obst_msg.task_id = schedulingTaskWrapperData.getSchedulingTask().task_id;

            pub_decision2gms_obst_msg.position[0] = gpsInfo.e;
            pub_decision2gms_obst_msg.position[1] = gpsInfo.n;
            pub_decision2gms_obst_msg.position[2] = gpsInfo.Altitude;
            pub_decision2gms_obst_msg.heading = gpsInfo.Heading;

            pub_decision2gms_obst_msg.obs_dis = obstInfo.dis;
            pub_decision2gms_obst_msg.obs_x = obstInfo.obs_x;
            pub_decision2gms_obst_msg.obs_y = obstInfo.obs_y;
            pub_decision2gms_obst_msg.obs_type = obstInfo.type;

            pub_decision2gms_obst_msg.time = GetTime();

            return pub_decision2gms_obst_msg;
        }

        /*************************************************
         * Function:PackTruckStateMsg
         * Description:组包决策消息(发给调度系统状态消息)
         * Param:
         * Author: Creat by YHH
         * Data: Creat 2023-12-26
         * Return:
         *************************************************/
        decision::TruckState ShareData::PackTruckStateMsg()
        {
            pub_decision2gms_st_msg.soc = chassisStateWrapper.getVehicleBaseInfo().IC_FuelLevel;

            pub_decision2gms_st_msg.position[0] = gpsInfo.e;
            pub_decision2gms_st_msg.position[1] = gpsInfo.n;
            pub_decision2gms_st_msg.position[2] = gpsInfo.Altitude;
            pub_decision2gms_st_msg.heading = gpsInfo.Heading;
            pub_decision2gms_st_msg.velocity = gpsInfo.vel;
            pub_decision2gms_st_msg.pitch = gpsInfo.Pitch;
            pub_decision2gms_st_msg.roll = gpsInfo.Roll;
            pub_decision2gms_st_msg.gpsState = gpsInfo.Status;
            pub_decision2gms_st_msg.acc[0] = gpsInfo.acc_x;
            pub_decision2gms_st_msg.acc[1] = gpsInfo.acc_y;
            pub_decision2gms_st_msg.acc[2] = gpsInfo.acc_z;

            pub_decision2gms_st_msg.tripDistance = chassisStateWrapper.getVehicleBaseInfo().IC_TripDistance;
            pub_decision2gms_st_msg.totalDistance = chassisStateWrapper.getVehicleBaseInfo().IC_TotalDistance;
            pub_decision2gms_st_msg.ActualCurverature = chassisStateWrapper.getVehicleBaseInfo().ActualCurverature;

            pub_decision2gms_st_msg.drive_mode_state = (uint16)dm_output_data_.current_drive_mode;

            pub_decision2gms_st_msg.vehicleLevel1FaultCode = safety_output_data_.vehicle_level1_fault_code;
            pub_decision2gms_st_msg.vehicleLevel2FaultCode = safety_output_data_.vehicle_level2_fault_code;
            pub_decision2gms_st_msg.vehicleLevel3FaultCode = safety_output_data_.vehicle_level3_fault_code;
            pub_decision2gms_st_msg.systemLevel1FaultCode = safety_output_data_.system_level1_fault_code;
            pub_decision2gms_st_msg.systemLevel2FaultCode = safety_output_data_.system_level2_fault_code;
            pub_decision2gms_st_msg.systemLevel3FaultCode = safety_output_data_.system_level3_fault_code;

            pub_decision2gms_st_msg.global_plan_status = planInfo.primary_fault;

            pub_decision2gms_st_msg.actionState = (uint16)state_output_data_.current_action_state;

            pub_decision2gms_st_msg.parentStateCode = state_output_data_.current_state_code.parentCode;
            pub_decision2gms_st_msg.subStateCode    = state_output_data_.current_state_code.subCode;
            pub_decision2gms_st_msg.fullStateCode   = state_output_data_.current_state_code.code;

            // pub_decision2gms_st_msg.is_slip = ctrlData.is_slip;
            pub_decision2gms_st_msg.is_slip = (int8)ctrlData.is_slip;

            pub_decision2gms_st_msg.loadStatus = pub_decision2ctrl_msg.load_status;

            if (!dm_output_data_.is_man_intervent
                && (4 != safety_output_data_.fliter_current_driving_state)
                && (3 != safety_output_data_.fliter_current_driving_state)
                && chassisStateWrapper.getVehicleBaseInfo().Auto_Drive_Ready)
            {
                pub_decision2gms_st_msg.autoDriveReady = 1;
            }
            else
            {
                if(!chassisStateWrapper.getVehicleBaseInfo().Auto_Drive_Ready
                    && (DriverMode::ManualWork != dm_output_data_.current_drive_mode))
                {
                    pub_decision2gms_st_msg.autoDriveReady = pub_decision2gms_st_msg.autoDriveReady;
                }
                else
                {
                    pub_decision2gms_st_msg.autoDriveReady = 0;
                }
            }

            pub_decision2gms_st_msg.crrt_vel_limit = 3.6* planInfo.current_speed_limit;

            float64 tireLocation = chassisStateWrapper.getVehicleBaseInfo().TPMS_TireLocation;
            const int validTireIds[] = {0, 1, 16, 17, 18, 19, 32, 33, 34, 35};
            int index = -1;
            for(int i = 0; i < 10; i++) {
                if(tireLocation == validTireIds[i]) {
                    index = i;
                    break;
                }
            }
            if(index >= 0) {
                pub_decision2gms_st_msg.tireId[index] = tireLocation;
                pub_decision2gms_st_msg.tirePress[index] = chassisStateWrapper.getVehicleBaseInfo().TPMS_TirePress;
                pub_decision2gms_st_msg.tireTemp[index] = chassisStateWrapper.getVehicleBaseInfo().TPMS_TireTemp;
            }

            pub_decision2gms_st_msg.totalWeight = chassisStateWrapper.getVehicleBaseInfo().WS_TotalWeight;

            // if((1 == safety_output_data_.fliter_brake_pedel_state) || (17 == safety_output_data_.fliter_ehi_operation_state)){
            //     pub_decision2gms_st_msg.Intervention = 1;
            // }
            if(1 == safety_output_data_.fliter_brake_pedel_state){
                pub_decision2gms_st_msg.brakePedelState = 1;
                pub_decision2gms_st_msg.Intervention = 1;
            }
            // if(17 == safety_output_data_.fliter_ehi_operation_state){
            //     pub_decision2gms_st_msg.ehiOperationState = 1;
            // }

            return pub_decision2gms_st_msg;
        }           
        
        /*************************************************
         * Function:PackDecision2UIMsg
         * Description:组包决策消息(发给UI模块)
         * Param:
         * Author: Creat by YHH
         * Data: Creat 2023-09-06
         * Return:
         *************************************************/
        decision::msg_Decision2UI ShareData::PackDecision2UIMsg()
        {
            // 当前驾驶模式状态
            if (DriverMode::LocalAutomation == dm_output_data_.current_drive_mode)
            {
                pub_decision2UI_msg.drive_mode_state = 1;
            }
            else if (DriverMode::RemoteControl == dm_output_data_.current_drive_mode)
            {
                pub_decision2UI_msg.drive_mode_state = 2;
            }
            else if (DriverMode::RemoteAutomation == dm_output_data_.current_drive_mode)
            {
                pub_decision2UI_msg.drive_mode_state = 3;
            }
            else if (DriverMode::Simulate == dm_output_data_.current_drive_mode)
            {
                pub_decision2UI_msg.drive_mode_state = 4;
            }
            else
            {
                pub_decision2UI_msg.drive_mode_state = 0;
            }
            uI2DecisionMsgWrapperData.FillMsgDecisionUI(pub_decision2UI_msg);

            pub_decision2UI_msg.vehicleLevel1FaultCode = safety_output_data_.vehicle_level1_fault_code;
            pub_decision2UI_msg.vehicleLevel2FaultCode = safety_output_data_.vehicle_level2_fault_code;
            pub_decision2UI_msg.vehicleLevel3FaultCode = safety_output_data_.vehicle_level3_fault_code;
            pub_decision2UI_msg.systemLevel1FaultCode = safety_output_data_.system_level1_fault_code;
            pub_decision2UI_msg.systemLevel2FaultCode = safety_output_data_.system_level2_fault_code;
            pub_decision2UI_msg.systemLevel3FaultCode = safety_output_data_.system_level3_fault_code;


            pub_decision2UI_msg.autodrvnotRdyReason = safety_output_data_.ADCU_AutoDrvNotRdyReason;
            pub_decision2UI_msg.autoDrvExistReason = safety_output_data_.ADCU_AutoDrvExistReason;

            // pub_decision2UI_msg.plan_mode_state = pub_decision2plan_trigger_msg.plan_mode;
            pub_decision2UI_msg.action_state = (uint16)state_output_data_.current_action_state;

            float64 tireLocation = chassisStateWrapper.getVehicleBaseInfo().TPMS_TireLocation;
            const int validTireIds[] = {0, 1, 16, 17, 18, 19, 32, 33, 34, 35};
            int index = -1;
            for(int i = 0; i < 10; i++) {
                if(tireLocation == validTireIds[i]) {
                    index = i;
                    break;
                }
            }
            if(index >= 0) {
                pub_decision2UI_msg.tireId[index] = tireLocation;
                pub_decision2UI_msg.tirePress[index] = chassisStateWrapper.getVehicleBaseInfo().TPMS_TirePress;
                pub_decision2UI_msg.tireTemp[index] = chassisStateWrapper.getVehicleBaseInfo().TPMS_TireTemp;
            }
            pub_decision2UI_msg.autoDriveReady = chassisStateWrapper.getVehicleBaseInfo().Auto_Drive_Ready;
            pub_decision2UI_msg.totalWeight = chassisStateWrapper.getVehicleBaseInfo().WS_TotalWeight;

            // if((1 == safety_output_data_.fliter_brake_pedel_state) || (17 == safety_output_data_.fliter_ehi_operation_state)){
            //     pub_decision2UI_msg.Intervention = 1;
            // }
            
            if(1 == safety_output_data_.fliter_brake_pedel_state){
                pub_decision2UI_msg.brakePedelState = 1;
                pub_decision2UI_msg.Intervention = 1;
            }
            // if(17 == safety_output_data_.fliter_ehi_operation_state){
            //     pub_decision2UI_msg.ehiOperationState = 1;
            // }


            return pub_decision2UI_msg;
        }

        /*************************************************
         * Function:msg_Decision2Narrow
         * Description:组包决策窄路消息(发给Mqtt)
         * Param:
         * Data: Creat 2025-09-08
         * Return:
         *************************************************/
        decision::msg_Decision2Narrow ShareData::PackDecision2NarrowMsg()
        {

            pub_decision2narrow_msg.is_start_game = narrow_output_data_.is_start_game;
            pub_decision2narrow_msg.is_conflict = narrow_output_data_.is_conflict;
            // pub_decision2narrow_msg.is_narrow = narrow_output_data_.is_narrow;
            return pub_decision2narrow_msg;
        }

        /*************************************************
         * Function:msg_Decision2Percept
         * Description:组包决策感知消息(发给感知)
         * Param:
         * Data: Creat 2026-07-03
         * Return:
         *************************************************/
        decision::msg_Decision2Percept ShareData::PackDecision2PerceptMsg(int type)
        {
            pub_decision2percept_msg.start = false;
            pub_decision2percept_msg.spot_points.clear();
            double x1 = 0.0, y1 = 0.0;
            double x2 = 0.0, y2 = 0.0;
            double x3 = 0.0, y3 = 0.0;
            double x4 = 0.0, y4 = 0.0;
            bool has_valid_data = false;
            
            auto task = schedulingTaskWrapperData.getSchedulingTask();
            int action_number =task.action_number;
            for (int i = 0; i < action_number; i++)
            {
                const auto& action_data = task.action_data[i];
                const auto& unload_spaces = action_data.unload_spaces;
                if(unload_spaces.empty())
                {
                    // ROS_DEBUG("Action[%zu] has no unload spaces", i);
                    continue;
                }
                
                if(unload_spaces.size() < 4)
                {
                    // ROS_WARN("Action[%zu] has only %zu unload spaces, need at least 4", 
                    //         i, unload_spaces.size());
                    continue;
                }
                x1 = unload_spaces[0].x;
                y1 = unload_spaces[0].y;
                x2 = unload_spaces[1].x;
                y2 = unload_spaces[1].y;
                x3 = unload_spaces[2].x;
                y3 = unload_spaces[2].y;
                x4 = unload_spaces[3].x;
                y4 = unload_spaces[3].y;
                // ROS_INFO("Read unload spaces from Action[%d]:", i);
                // ROS_INFO("  Point 1: (%.6f, %.6f)", x1, y1);
                // ROS_INFO("  Point 2: (%.6f, %.6f)", x2, y2);
                // ROS_INFO("  Point 3: (%.6f, %.6f)", x3, y3);
                // ROS_INFO("  Point 4: (%.6f, %.6f)", x4, y4);

                 // 只处理第一个有数据的action
                break;
              
            } 
        
            float points[8] = {
                            (float)x1, (float)y1,
                            (float)x2, (float)y2,
                            (float)x3, (float)y3,
                            (float)x4, (float)y4
                        };

            if(type == 1)
            {
                pub_decision2percept_msg.start = true;
                for (int j = 0; j < 8; j++)  
                {
                    pub_decision2percept_msg.spot_points.push_back(points[j]);
                }
            }

            if(type == 0)
            {
                pub_decision2percept_msg.start = false;
                pub_decision2percept_msg.spot_points.clear();
            }
        
        
            return pub_decision2percept_msg;
        }


        /*************************************************
         * Function:TriggerDes2PlanCommand
         * Description:组包决策指令消息(发给规划模块)
         * Param:
         * Data: Creat 2023-10-26(YHH)
         * Return:
         *************************************************/
        common::TriggerDes2PlanCommand ShareData::PackDecision2PlanCommandTriggerMsg()
        {
            pub_decision2plan_command_msg.header.stamp = ros::Time::now();

            pub_decision2plan_command_msg.active_command.type = (uint16)state_output_data_.current_plan_command;

            // LOG(info) << "PackDecision_current_plan_command==" << (uint16)state_output_data_.current_plan_command;

            // if (state_output_data_.current_plan_command == PlanCommand::TEMP_SPEED_LIMIT)
            // {
            //     if ((schedulingTempVel.limit > 0) && (narrow_output_data_.CarA_speed == 0))
            //     {
            //         pub_decision2plan_command_msg.active_command.limit_vel = schedulingTempVel.limit;
            //     }
            //     else if ((narrow_output_data_.CarA_speed > 0) && (schedulingTempVel.limit == 0))
            //     {
            //         pub_decision2plan_command_msg.active_command.limit_vel = narrow_output_data_.CarA_speed;
            //     }
            //     else if ((schedulingTempVel.limit > 0) && (narrow_output_data_.CarA_speed > 0))
            //     {
            //         if (narrow_output_data_.CarA_speed < schedulingTempVel.limit)
            //         {
            //             pub_decision2plan_command_msg.active_command.limit_vel = narrow_output_data_.CarA_speed;
            //         }
            //         else
            //         {
            //             pub_decision2plan_command_msg.active_command.limit_vel = schedulingTempVel.limit;
            //         }
            //     }
            // }
            // if( state_output_data_.current_plan_command == PlanCommand::TEMP_SPEED_LIMIT)
            // {
            //     // pub_decision2plan_command_msg.active_command.limit_vel = schedulingTempVel.limit;
            // }
            // else
            // {
            //     // pub_decision2plan_command_msg.active_command.limit_vel = MAX_SPEED_LIMIT;
            // }

            // if( state_output_data_.current_plan_command == PlanCommand::PARK_POT_PARK)
            // {
            //     pub_decision2plan_command_msg.active_command.stop_pose.position_x = 0;
            //     pub_decision2plan_command_msg.active_command.stop_pose.position_y = 0;
            //     pub_decision2plan_command_msg.active_command.stop_pose.heading = 0;   
            // }
            // else
            // {
            //     pub_decision2plan_command_msg.active_command.stop_pose.position_x = 0;
            //     pub_decision2plan_command_msg.active_command.stop_pose.position_y = 0;
            //     pub_decision2plan_command_msg.active_command.stop_pose.heading = 0;    
            // }      
            // pub_decision2plan_command_msg.active_command.follow_distance = followDistanceData.followDistance;

            // static int8 was_overtaking_action = 0;
            // int8 crrt_overtaking_action = overTakingData.action;
            // if(crrt_overtaking_action && !was_overtaking_action)
            // {
            //     LOG(info) << "收到强行超车调度命令，触发 is_force_overtaking=true";
            //     // pub_decision2plan_command_msg.active_command.is_force_overtaking = true;
            //     overTakingData.action = 0;
            // }
            // else if(state_output_data_.current_action_state == ActionState::FORCE_OVERTAKE)
            // {
            //     // pub_decision2plan_command_msg.active_command.is_force_overtaking = true;
            // }
            // else
            // {
            //     // pub_decision2plan_command_msg.active_command.is_force_overtaking = false;
            // }
            // was_overtaking_action = crrt_overtaking_action;
            
            return pub_decision2plan_command_msg;
        }

        /*************************************************
         * Function:TriggerDes2PlanParam
         * Description:组包决策行驶参数消息(发给规划模块)
         *   从 BrainTempVel / FollowDistance 取值, <=0 表示不生效
         * Param:
         * Return:
         *************************************************/
        common::TriggerDes2PlanParam ShareData::PackDecision2PlanParamMsg()
        {
            common::TriggerDes2PlanParam msg;
            msg.header.stamp = ros::Time::now();

            msg.limit_vel = (schedulingTempVel.isEnabled == 1 && schedulingTempVel.limit > 0)
                            ? (float64)schedulingTempVel.limit : 0.0;

            msg.follow_distance = (followDistanceData.followDistance > 0)
                                  ? followDistanceData.followDistance : 0.0;

            return pub_decision2plan_param_msg;
        }

        /*************************************************
         * Function:TriggerDes2PlanNarrow
         * Description:组包决策窄路消息(发给mqtt模块)
         * Param:
         * Data: Creat 2025-09-05
         * Return:
         *************************************************/
        common::TriggerDes2PlanNarrow ShareData::PackDecision2PlanNarrowTriggerMsg(){

            pub_decision2plan_narrow_msg.is_narrow = narrow_output_data_.is_start_game;
            pub_decision2plan_narrow_msg.is_narrow = narrow_output_data_.is_conflict;

            return pub_decision2plan_narrow_msg;
        }
        
        /*************************************************
         * Function:TriggerDes2PlanTask
         * Description:组包决策指令消息(发给规划模块)
         * Param:
         * Data: Creat 2025-10-26(YHH) 
         * Return:
         *************************************************/
        common::TriggerDes2PlanTask ShareData::PackDecision2PlanTaskTriggerMsg()
        {
            const std::string kTrajRoute = std::string(get_current_dir_name()) + "/traj_files/";
            uI2DecisionMsgWrapperData.FillDecision2PlanTriggerMsg(pub_decision2plan_task_msg);

             /*UI任务*/
            if (uI2DecisionMsgWrapperData.getUICmd().trace_traj_cmd && (DriverMode::LocalAutomation == dm_output_data_.current_drive_mode || DriverMode::Simulate == dm_output_data_.current_drive_mode))
            {
                pub_decision2plan_task_msg.auto_driving_detour_switch = false;
                pub_decision2plan_task_msg.auto_parking_detour_switch = false;
                pub_decision2plan_task_msg.perception_switch = false;
                pub_decision2plan_task_msg.task_id = std::to_string(1);
                pub_decision2plan_task_msg.is_connected = false;

                pub_decision2plan_task_msg.sub_task.clear();
                common::TaskType t_sub_task =  {};              
                common::TrajInfo t_traj = {};        
                
                if (PlanMode::ROAD_NET_PLAN == (PlanMode)uI2DecisionMsgWrapperData.getUICmd().plan_mode_cmd)
                {
                    t_sub_task.type = 1; 
                    // t_sub_task.driving_info.traj_info[0].traj_name = uI2DecisionMsgWrapperData.getUICmd().roadnet_traj_name;
                    t_traj.traj_name = uI2DecisionMsgWrapperData.getUICmd().roadnet_traj_name;
                    t_sub_task.load_type = uI2DecisionMsgWrapperData.getUICmd().load_status;
                    
                    if(2 == uI2DecisionMsgWrapperData.getUICmd().load_status)
                    {
                        t_traj.limit_vel = Kparas.controller.RoadLoadForwardSpeed;
                    }
                    else
                    {
                        t_traj.limit_vel = Kparas.controller.RoadUnloadForwardSpeed;
                    }
                    // pub_decision2plan_task_msg.sub_task.push_back(t_sub_task);
                    t_sub_task.driving_info.traj_info.push_back(t_traj);
                }

                if (PlanMode::GRID_MAP_PLAN == (PlanMode)uI2DecisionMsgWrapperData.getUICmd().plan_mode_cmd)
                {
                    t_sub_task.type = 2; 
                    t_sub_task.load_type = uI2DecisionMsgWrapperData.getUICmd().load_status;

                    t_sub_task.parking_info.type = 1;
                    t_sub_task.parking_info.target_pose.position_x = uI2DecisionMsgWrapperData.getUICmd().tgt_x;
                    t_sub_task.parking_info.target_pose.position_y = uI2DecisionMsgWrapperData.getUICmd().tgt_y;
                    t_sub_task.parking_info.target_pose.heading = uI2DecisionMsgWrapperData.getUICmd().tgt_yaw;

                    t_sub_task.parking_info.forward_limit_vel = Kparas.controller.GripForwardSpeed;
                    t_sub_task.parking_info.backward_limit_vel = Kparas.controller.GripBackSpeed;

                    pub_decision2plan_task_msg.sub_task.push_back(t_sub_task);
                }

                if (PlanMode::TRAJ_PLAN == (PlanMode)uI2DecisionMsgWrapperData.getUICmd().plan_mode_cmd)
                {
                    t_sub_task.type = 3; 

                    t_traj.traj_name = uI2DecisionMsgWrapperData.getUICmd().local_traj_name;
                    t_sub_task.load_type = uI2DecisionMsgWrapperData.getUICmd().load_status;
                    
                    if(2 == uI2DecisionMsgWrapperData.getUICmd().load_status)
                    {
                        t_traj.limit_vel = Kparas.controller.RoadLoadForwardSpeed;
                        t_traj.backward_limit_vel = Kparas.controller.RoadLoadBackSpeed;
                    }
                    else
                    {
                        t_traj.limit_vel = Kparas.controller.RoadUnloadForwardSpeed;
                        t_traj.backward_limit_vel = Kparas.controller.RoadUnloadBackSpeed;
                    }
                    // pub_decision2plan_task_msg.sub_task.push_back(t_sub_task);
                    t_sub_task.mixing_info.traj_info.push_back(t_traj);
                }
                pub_decision2plan_task_msg.sub_task.push_back(t_sub_task);
            }
            else
            {
                pub_decision2plan_task_msg.auto_driving_detour_switch = schedulingTaskWrapperData.getSchedulingTask().auto_diving_detour_switch;
                pub_decision2plan_task_msg.auto_parking_detour_switch = schedulingTaskWrapperData.getSchedulingTask().auto_parking_detourswitch;
                pub_decision2plan_task_msg.perception_switch = false;

                // LOG(info) << "d task_id = " << schedulingTaskWrapperData.getSchedulingTask().task_id;

                pub_decision2plan_task_msg.task_id = schedulingTaskWrapperData.getSchedulingTask().task_id;

                pub_decision2plan_task_msg.is_connected = false;

                pub_decision2plan_task_msg.sub_task.clear();
                int action_number = schedulingTaskWrapperData.getSchedulingTask().action_number;
                common::TaskType t_sub_tasks[action_number] = {};
                
                for(int i = 0;i < action_number;i++)
                {
                    if (PlanMode::ROAD_NET_PLAN == (PlanMode)schedulingTaskWrapperData.getSchedulingTask().action_data[i].type)
                    {
                        t_sub_tasks[i].type = 1; 

                        uint16 road_num = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_number;
                        common::TrajInfo t_traj[road_num] = {};

                        if(0 == schedulingTaskWrapperData.getSchedulingTask().load_status)
                        {
                            for(int j = 0;j < road_num;j++ )
                            {
                                t_traj[j].traj_name = kTrajRoute + schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_code[j] + ".txt";
                                // t_traj[j].road_type = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_type[j];
                                if(Kparas.controller.RoadLoadForwardSpeed > schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_vel_limit[j])
                                {
                                    t_traj[j].limit_vel = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_vel_limit[j];
                                }
                                else
                                {
                                    t_traj[j].limit_vel = Kparas.controller.RoadLoadForwardSpeed;
                                }
                                // if(Kparas.controller.RoadLoadBackSpeed > schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_back_vel_limit[j])
                                // {
                                //     t_traj[j].backward_limit_vel = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_back_vel_limit[j];
                                // }
                                // else
                                // {
                                //     t_traj[j].backward_limit_vel = Kparas.controller.RoadLoadBackSpeed;
                                // }
                                t_sub_tasks[i].driving_info.traj_info.push_back(t_traj[j]);
                            }
                        }
                        else
                        {
                            for(int k = 0;k < road_num;k++ )
                            {
                                t_traj[k].traj_name = kTrajRoute + schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_code[k] + ".txt";
                                // t_traj[k].road_type = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_type[k];
                                
                                if(Kparas.controller.RoadUnloadForwardSpeed > schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_vel_limit[k])
                                {
                                    t_traj[k].limit_vel = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_vel_limit[k];
                                }
                                else
                                {
                                    t_traj[k].limit_vel = Kparas.controller.RoadUnloadForwardSpeed;
                                }
                                // if(Kparas.controller.RoadUnloadBackSpeed > schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_back_vel_limit[k])
                                // {
                                //     t_traj[k].backward_limit_vel = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_back_vel_limit[k];
                                // }
                                // else
                                // {
                                //     t_traj[k].backward_limit_vel = Kparas.controller.RoadUnloadBackSpeed;
                                // }
                                t_sub_tasks[i].driving_info.traj_info.push_back(t_traj[k]);
                            }      
                        }

                        t_sub_tasks[i].driving_info.terminate_point.stop_pose.position_x = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_code_position_x;
                        t_sub_tasks[i].driving_info.terminate_point.stop_pose.position_y = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_code_position_y;
                        t_sub_tasks[i].driving_info.terminate_point.stop_pose.heading = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_code_position_heading;
                        t_sub_tasks[i].driving_info.terminate_point.RoadCodeStr = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_code_str;
                    }

                    if (PlanMode::GRID_MAP_PLAN == (PlanMode)schedulingTaskWrapperData.getSchedulingTask().action_data[i].type)
                    {
                        t_sub_tasks[i].type = 2; 
                        t_sub_tasks[i].load_type = uI2DecisionMsgWrapperData.getUICmd().load_status;

                        static uint8 type ;
                        type = schedulingTaskWrapperData.getSchedulingTask().action_data[i].target_position_type;
                        LOG(info) << "target_position_type = "<< (uint16)type;
                        if ( type == 2 ||  type == 4  ){
                            t_sub_tasks[i].parking_info.type = 1; //泊车任务类型:泊入
                            LOG(info) << "泊车任务类型 = "<< t_sub_tasks[i].parking_info.type;
                        }
                        else {
                            t_sub_tasks[i].parking_info.type = 2; //泊车任务类型:泊出
                        }
                        // 小车代码
                        // if ( type == 1  ){
                        //     t_sub_tasks[i].parking_info.type = 0; //泊车任务类型:泊入
                        //     LOG(info) << "泊车任务类型 = "<< t_sub_tasks[i].parking_info.type;
                        // }
                        // else {
                        //     t_sub_tasks[i].parking_info.type = 1; //泊车任务类型:泊出
                        // }
                        t_sub_tasks[i].parking_info.target_pose.position_x = schedulingTaskWrapperData.getSchedulingTask().action_data[i].target_position_x;
                        t_sub_tasks[i].parking_info.target_pose.position_y = schedulingTaskWrapperData.getSchedulingTask().action_data[i].target_position_y;
                        t_sub_tasks[i].parking_info.target_pose.heading = schedulingTaskWrapperData.getSchedulingTask().action_data[i].target_position_heading;

                        t_sub_tasks[i].parking_info.start_pose.position_x = schedulingTaskWrapperData.getSchedulingTask().action_data[i].start_position_x;
                        t_sub_tasks[i].parking_info.start_pose.position_y = schedulingTaskWrapperData.getSchedulingTask().action_data[i].start_position_y;
                        t_sub_tasks[i].parking_info.start_pose.heading = schedulingTaskWrapperData.getSchedulingTask().action_data[i].start_position_heading;

                        t_sub_tasks[i].parking_info.region_id = schedulingTaskWrapperData.getSchedulingTask().action_data[i].region_id;

                        t_sub_tasks[i].parking_info.forward_limit_vel = Kparas.controller.GripForwardSpeed;
                        t_sub_tasks[i].parking_info.backward_limit_vel = Kparas.controller.GripBackSpeed;
                    }

                    if (PlanMode::CONNECT_TASK == (PlanMode)schedulingTaskWrapperData.getSchedulingTask().action_data[i].type)
                    {
                        t_sub_tasks[i].type = 3; 

                        uint16 road_num = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_number;
                        common::TrajInfo t_traj[road_num] = {};
                        

                        if(0 == schedulingTaskWrapperData.getSchedulingTask().load_status)
                        {
                            for(int j = 0;j < road_num;j++ )
                            {
                                t_traj[j].traj_name = kTrajRoute + schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_code[j] + ".txt";
                                // t_traj[j].road_type = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_type[j];
                                if(Kparas.controller.RoadLoadForwardSpeed > schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_vel_limit[j])
                                {
                                    t_traj[j].limit_vel = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_vel_limit[j];
                                }
                                else
                                {
                                    t_traj[j].limit_vel = Kparas.controller.RoadLoadForwardSpeed;
                                }
                                // if(Kparas.controller.RoadLoadBackSpeed > schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_back_vel_limit[j])
                                // {
                                //     t_traj[j].backward_limit_vel = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_back_vel_limit[j];
                                // }
                                // else
                                // {
                                //     t_traj[j].backward_limit_vel = Kparas.controller.RoadLoadBackSpeed;
                                // }
                                t_sub_tasks[i].mixing_info.traj_info.push_back(t_traj[j]);
                            }
                        }
                        else
                        {
                            for(int k = 0;k < road_num;k++ )
                            {
                                t_traj[k].traj_name = kTrajRoute + schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_code[k] + ".txt";
                                // t_traj[k].road_type = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_type[k];
                                if(Kparas.controller.RoadUnloadForwardSpeed > schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_vel_limit[k])
                                {
                                    t_traj[k].limit_vel = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_vel_limit[k];
                                }
                                else
                                {
                                    t_traj[k].limit_vel = Kparas.controller.RoadUnloadForwardSpeed;
                                }

                                // if(Kparas.controller.RoadUnloadBackSpeed > schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_back_vel_limit[k])
                                // {
                                //     t_traj[k].backward_limit_vel = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_back_vel_limit[k];
                                // }
                                // else
                                // {
                                //     t_traj[k].backward_limit_vel = Kparas.controller.RoadUnloadBackSpeed;
                                // }
                                t_sub_tasks[i].mixing_info.traj_info.push_back(t_traj[k]);
                            }      
                        }
                        // t_sub_tasks[i].driving_info.terminate_point.RoadCodeStr = schedulingTaskWrapperData.getSchedulingTask().action_data[i].road_code_str;
                        // pub_decision2plan_task_msg.sub_task.push_back(t_sub_task);
                        // t_sub_task.mixing_info.traj_info.push_back(t_traj);
                    }

                    pub_decision2plan_task_msg.sub_task.push_back(t_sub_tasks[i]);
                }
            }
            
            pub_decision2plan_task_msg.reference_offset = Kparas.controller.MaxLineOffset * rand()/static_cast<float64>(RAND_MAX);
            LOG(info) << "轨迹随机偏移 = "<< pub_decision2plan_task_msg.reference_offset;

            return pub_decision2plan_task_msg;
        }


        /*************************************************
         * Function:PackDecision2CtrlMsg
         * Description:组包决策消息(发给控制模块)
         * Param:
         * Author: Creat by YHH
         * Data: Creat 2023-09-04
         * Return:
         *************************************************/
        decision::msg_Decision2Ctrl ShareData::PackDecision2CtrlMsg()
        {
            static uint16 m_dump_count = 0;
            static uint16 m_dump_finish_count = 0;

            static bool m_last_is_vehicle_motionless = false;
            static bool m_crrt_is_vehicle_motionless = false;
            static uint8 m_horn_cnt = 0;

            const double front_rear_slip_threshold = 0.15;
            const double rear1_rear2_slip_threshold = 0.15;
            const double wheel_slip_threshold = 0.15;
            const double alex_slip_threshold = 0.15;
            

            pub_decision2ctrl_msg.life_count++;

            if (!dm_output_data_.is_man_intervent
                && chassisStateWrapper.getVehicleBaseInfo().Auto_Drive_Ready
                && (4 != safety_output_data_.fliter_current_driving_state)
                && (3 != safety_output_data_.fliter_current_driving_state)
                && (DriverMode::LocalAutomation == drive_mode_share || DriverMode::RemoteAutomation == drive_mode_share))
            {
                pub_decision2ctrl_msg.auto_drive_allow = true;
            }
            else
            {
                if(!chassisStateWrapper.getVehicleBaseInfo().Auto_Drive_Ready
                    && (3 != safety_output_data_.fliter_current_driving_state)
                    && (DriverMode::ManualWork != dm_output_data_.current_drive_mode))
                {
                    pub_decision2ctrl_msg.auto_drive_allow = pub_decision2ctrl_msg.auto_drive_allow;
                }
                else
                {
                    pub_decision2ctrl_msg.auto_drive_allow = false;
                }
            }
            
            /*仿真模式下强制有效*/
            if (DriverMode::Simulate == dm_output_data_.current_drive_mode)
            {
                pub_decision2ctrl_msg.auto_drive_allow = true;
            }

            if(state_output_data_.is_start_dump  && !state_input_data_.is_finish_dump && (DriverMode::ManualWork != dm_output_data_.current_drive_mode))
            {
                pub_decision2ctrl_msg.dump_action = 1; // 举升

                if(2 == chassisStateWrapper.getVehicleBaseInfo().ADCU_WagonBoxPos)
                {
                    pub_decision2ctrl_msg.dump_action = 2; // 保持
                    m_dump_count++;
                    if(m_dump_count > Kparas.threshold.LiftDriveTimes)
                    {
                        pub_decision2ctrl_msg.dump_action = 4; // 停止
                    }
                }

                if(m_dump_count > 100 + Kparas.threshold.LiftDriveTimes )
                {
                    pub_decision2ctrl_msg.dump_action = 3; // 回落
                    if(0 == chassisStateWrapper.getVehicleBaseInfo().ADCU_WagonBoxPos)
                    {
                        state_input_data_.is_finish_dump = true;
                        pub_decision2ctrl_msg.dump_action = 0; // 未请求卸货
                        m_dump_count = 0;
                    }
                }
            }
            else
            {
                /*数据同步*/
                if(state_input_data_.is_finish_dump)
                {                    
                    m_dump_finish_count++;
                    if(m_dump_finish_count > 3)
                    {
                        m_dump_finish_count = 0;
                        state_input_data_.is_finish_dump = false;
                    }
                }
                else
                {
                    state_input_data_.is_finish_dump = false;
                }

                pub_decision2ctrl_msg.dump_action = 0; // 未请求卸货
                m_dump_count = 0;
            }

            if(1 == uI2DecisionMsgWrapperData.getUICmd().load_status || 2 == uI2DecisionMsgWrapperData.getUICmd().load_status)
            {
                pub_decision2ctrl_msg.load_status = uI2DecisionMsgWrapperData.getUICmd().load_status;
            }
            else
            {
                pub_decision2ctrl_msg.load_status = schedulingTaskWrapperData.getSchedulingTask().load_status + 1;
            }

            pub_decision2ctrl_msg.total_weight = chassisStateWrapper.getVehicleBaseInfo().WS_TotalWeight;

            /*喇叭控制*/
            m_crrt_is_vehicle_motionless = safety_output_data_.is_vehicle_motionless;    
            if(schedulingHorn.isEnabled && DriverMode::ManualWork != dm_output_data_.current_drive_mode)
            {
                if((!m_crrt_is_vehicle_motionless && m_last_is_vehicle_motionless) && (ActionState::DUMP_MINERAL_ING != state_output_data_.current_action_state))
                {
                    pub_decision2ctrl_msg.horn_req = 1;
                }
                if(pub_decision2ctrl_msg.horn_req)
                {
                    m_horn_cnt++;
                    if( m_horn_cnt > Kparas.threshold.HornTimes)
                    {
                        pub_decision2ctrl_msg.horn_req = 0;
                        m_horn_cnt = 0;
                    }
                }
            }
            else
            {
        
                // if((safeData.brake_measures > 0) && (DriverMode::ManualWork == dm_output_data_.current_drive_mode) && !safety_output_data_.fliter_brake_pedel_state)
                if((safeData.brake_measures > 0) && (DriverMode::ManualWork == dm_output_data_.current_drive_mode))
                {
                    pub_decision2ctrl_msg.horn_req = 1;
                }
                else
                {
                    pub_decision2ctrl_msg.horn_req = 0;
                    m_horn_cnt = 0;        
                }        
            }
            m_last_is_vehicle_motionless = m_crrt_is_vehicle_motionless;

            /*灯光控制*/
            if(schedulingLight.control & 0x01)
            {
                pub_decision2ctrl_msg.low_beam_req = 1;
            }
            else
            {
                pub_decision2ctrl_msg.low_beam_req = 0;
            }

            if(schedulingLight.control & 0x02)
            {
                pub_decision2ctrl_msg.high_beam_req = 1;
            }
            else
            {
                pub_decision2ctrl_msg.high_beam_req = 0;
            }
            
            if(schedulingLight.control & 0x04)
            {
                pub_decision2ctrl_msg.blind_Lamp_req = 1;
            }
            else
            {
                pub_decision2ctrl_msg.blind_Lamp_req = 0;
            }

            if(schedulingLight.control & 0x08)
            {
                pub_decision2ctrl_msg.front_work_lamp_req = 1;
            }
            else
            {
                pub_decision2ctrl_msg.front_work_lamp_req = 0;
            }

            if(schedulingLight.control & 0x10)
            {
                pub_decision2ctrl_msg.plat_work_lamp_req = 1;
            }
            else
            {
                pub_decision2ctrl_msg.plat_work_lamp_req = 0;
            }

            if(schedulingLight.control & 0x20)
            {
                pub_decision2ctrl_msg.fog_lamp_req = 1;
            }
            else
            {
                pub_decision2ctrl_msg.fog_lamp_req = 0;
            }

            if(safety_output_data_.system_level2_fault_code & (uint32)0x2000000)
            {
                pub_decision2ctrl_msg.is_redundant_brake = 1;
            }
            else
            {
                pub_decision2ctrl_msg.is_redundant_brake = 0;
            }            


            return pub_decision2ctrl_msg;
        }

        void ShareData::PublishDataReset()
        {
            static DriverMode m_crrt_drive_mode = DriverMode::ManualWork;
            static DriverMode m_last_drive_mode = DriverMode::ManualWork;

            static ActionState m_crrt_action_st = ActionState::RESEVER;
            static ActionState m_last_action_st = ActionState::RESEVER;

            static bool detour_processed = false ;
            static bool detour_waiting = false ;
            static int wait_counter = 0 ;
            static const int WAITI_CYCLES = 15 ;
            m_crrt_drive_mode =  dm_output_data_.current_drive_mode;
            if((DriverMode::ManualWork == m_crrt_drive_mode) && (DriverMode::RemoteAutomation == m_last_drive_mode))
            {
                schedulingSwitch.action = 0;
                overTakingData.action = 0;
            }
            m_last_drive_mode = m_crrt_drive_mode;
            m_crrt_action_st = state_output_data_.current_action_state;
            bool was_force_overtake = (ActionState::FORCE_OVERTAKE == m_last_action_st);
            bool is_force_overtake = (ActionState::FORCE_OVERTAKE == m_crrt_action_st);
            bool was_detour = (ActionState::DETOUR_OBST == m_last_action_st);
            bool is_detour = (ActionState::DETOUR_OBST == m_crrt_action_st);

            if(was_force_overtake && !is_force_overtake)
            {
                overTakingData.action = 0;
            }
            if(was_detour && !is_detour)
            {
                schedulingDetour.action = 0;
            }
            m_last_action_st = m_crrt_action_st;

            if(mqttCommSt.connection  && mqttBackAck.reply )
            {
                mqttBackAck.reply = 0;
            }
        }

        void ShareData::UpdateSimulateModeChassisState(bool isRestore)
        {
            chassisStateWrapper.SimulateModeUpdate(isRestore);
        }

        /***************************************************************************
       # 函数名: OpenTraceFile
       # 函数功能：创建日志文件
       # 输入参数: 无
       # 返回值：无
       # 作者：created by YHH
       # 时间：2023/09/02
       ***************************************************************************/
        void ShareData::OpenTraceFile()
        {          
            if (trace_file.is_open())
            {
                trace_file.close();
            }
            std::string trace_file_path = std::string(get_current_dir_name()) + "/logs/Decision/";

            if (access(trace_file_path.data(), F_OK) == -1)
            {
                LOG(info) << "directory \"" << trace_file_path << "\" is't exist !!! create directory.";
                mkdir(trace_file_path.data(), S_IRWXU);
            }
            else
            {
                RefreshFiles();
            }
            trace_file.open(trace_file_path + GetNameOfTraceFile(), std::ios::out | std::ios::trunc);
        }

        /***************************************************************************
       # 函数名: RefreshFiles
       # 函数功能：保留最新的日志文件
       # 输入参数: 无
       # 返回值：无
       # 作者：created by YHH
       # 时间：2024/06/06
       ***************************************************************************/
        void ShareData::RefreshFiles()
        {
            DIR* dirStream;
            std::string  trace_file_path = std::string(get_current_dir_name()) + "/logs/Decision/";
            dirStream = opendir(trace_file_path.c_str());
            
            struct dirent* dirInfo;   
            std::vector<std::string> trace_file_name;
            trace_file_name.clear();
            while(0 != (dirInfo = readdir(dirStream)))
            {
                trace_file_name.push_back(dirInfo->d_name);
            }
              
            if(trace_file_name.size())
            {
                std::sort(trace_file_name.begin(), trace_file_name.end(), std::greater<std::string>());
                if(trace_file_name.size() >= Kparas.threshold.Filenum)
                {
                    for(int i = Kparas.threshold.Filenum - 1;i < trace_file_name.size();i++)
                    {
                        std::string command = "find " + trace_file_path + " -name '" + trace_file_name[i] + "' -delete" ;
                        std::system(command.c_str());
                    }
                }
            }
            closedir(dirStream);              
        }

        /***************************************************************************
        # 函数名: GetNameOfTraceFile
        # 函数功能：获取文件名
        # 输入参数: 无
        # 返回值：无
        # 作者：created by YHH
        # 时间：2023/09/02
        ***************************************************************************/
        std::string ShareData::GetNameOfTraceFile()
        {
            std::time_t timestamp;
            std::time(&timestamp);
            std::tm *now = std::localtime(&timestamp);

            std::string pattern("%F-%H-%M-%S");
            std::stringstream sstream;
            sstream.imbue(std::locale(sstream.getloc()));
            sstream << std::put_time(now, pattern.data());

            std::string trace_file_name = sstream.str();
            const char *const trace_file_type = ".csv";
            return (trace_file_name + std::string(trace_file_type));
        }

        void ShareData::closeTraceFile()
        {
            if (trace_file.is_open())
                trace_file.close();
        }

        std::string GetFaultLevelStr(uint8 level)
        {
            switch (level)
            {
                case 1: return "一般";
                case 2: return "告警";
                case 3: return "严重";
                default: return "未知";
            }
        }

        void ShareData::WriteFaultLogHead()
        {
            trace_file
                << "\t" << std::setw(2) << "Des_本时刻故障数" << ","
                << "\t" << std::setw(2) << "Des_本时刻故障明细" << ",";
        }

        std::string ReplaceCommaForCsv(const std::string &src)
        {
            std::string res = src;
            for (size_t i = 0; i < res.size(); ++i)
            {
                if (',' == res[i])
                {
                    res[i] = '_';
                }
            }
            return res;
        }

        void ShareData::WriteFaultLog()
        {
            std::vector<LogFaultItem> faultList;
            {
                std::lock_guard<std::mutex> lock(log_fault_mtx_);
                faultList = log_fault_list_;
            }

            std::stringstream detail;
            for (size_t i = 0; i < faultList.size(); ++i)
            {
                const LogFaultItem &fault = faultList[i];
                if (i > 0)
                {
                    detail << ";";
                }
                detail << ReplaceCommaForCsv(fault.moduleName) << "|"
                       << fault.faultCode << "|"
                       << GetFaultLevelStr(fault.faultLevel) << "|"
                       << ReplaceCommaForCsv(unicodeToUtf8(fault.faultName)) << "|";
                    //    << ReplaceCommaForCsv(unicodeToUtf8(fault.faultDesc)) << "|"
                    //    << fault.faultTime;
            }

            trace_file << "\t" << std::setw(2) << faultList.size() << ","
                       << "\t" << std::setw(2) << detail.str() << ",";
        }

       /***************************************************************************
        # 函数名: SaveKeyData
        # 函数功能：保存决策关键数据
        # 输入参数: 无
        # 返回值：无
        # 作者：created by YHH
        # 时间：2023/8/23
        ***************************************************************************/
        void ShareData::SaveKeyData()
        {
            static bool is_print_head = true;

            //LOG(info) << "cpu已使用"<< get_sysCpuUsage() << "%";

            if (is_print_head == true)
            {
                OpenTraceFile();
                trace_file
                    << "当前时刻" << std::setw(2) << ","
                    << "\t" << std::setw(2) << "Des_驾驶模式"
                    << ","
                    << "\t" << std::setw(2) << "Des_决策状态"
                    << ","
                    << "\t" << std::setw(2) << "驾驶模式输入指令"
                    << ","
                    << "\t" << std::setw(2) << "Des_是否人工干预"
                    << ","
                    << "\t" << std::setw(2) << "Des_是否到达终点"
                    << ","
                    << "\t" << std::setw(2) << "Des_终点计数值"
                    << ","
                    << "\t" << std::setw(2) << "Des_是否静止"
                    << ","
                    << "\t" << std::setw(2) << "Des_是否紧急故障"
                    << ","
                    << "\t" << std::setw(2) << "Des_是否一般故障"
                    << ","
                   << "\t" << std::setw(2) << "Des_车辆1级故障"
                    << ","
                    << "\t" << std::setw(2) << "Des_车辆2级故障"
                    << ","
                    << "\t" << std::setw(2) << "Des_车辆3级故障"
                    << ","
                    << "\t" << std::setw(2) << "Des_系统1级故障"
                    << ","
                    << "\t" << std::setw(2) << "Des_系统2级故障"
                    << ","
                    << "\t" << std::setw(2) << "Des_系统3级故障"
                    << ","
                    << "\t" << std::setw(2) << "Des_行驶过程中接收到新任务"
                    << ","
                    << "\t" << std::setw(2) << "Des_复合状态码"
                    << ","
                    << "\t" << std::setw(2) << "Des_cpu使用率%"
                    << ","

                    << "\t" << std::setw(2) << "障碍物总数"
                    << ","
                    << "\t" << std::setw(2) << "有效边界点数"
                    << ","
                    << "\t" << std::setw(2) << "全部障碍物数"
                    << ","
                    << "\t" << std::setw(2) << "全部边界点数"
                    << ","
                    << "\t" << std::setw(2) << "静止障碍物数"
                    << ","
                    << "\t" << std::setw(2) << "最近X(m)"
                    << ","
                    << "\t" << std::setw(2) << "最近Y(m)"
                    << ","
                    << "\t" << std::setw(2) << "最近碰撞距离(m)"
                    << ","
                    << "\t" << std::setw(2) << "平均X(m)"
                    << ","
                    << "\t" << std::setw(2) << "标准差X(m)"
                    << ","
                    << "\t" << std::setw(2) << "数据有效"
                    << ","
                    << "\t" << std::setw(2) << "AEB_触发"
                    << ","
                    // << "\t" << std::setw(2) << "AEB_距离(m)"
                    // << ","
                    << "\t" << std::setw(2) << "AEB_触发距离(m)"
                    << ","
                    << "\t" << std::setw(2) << "AEB_TTC(s)"
                    << ","
                    << "\t" << std::setw(2) << "AEB_安全距离(m)"
                    << ","
                    << "\t" << std::setw(2) << "AEB_车速(km/h)"
                    << ","
                    << "\t" << std::setw(2) << "AEB_保持帧数"
                    << ","
                    << "\t" << std::setw(2) << "AEB_激活"
                    << ","
                    << "\t" << std::setw(2) << "障碍物1_x(m)"
                    << ","
                    << "\t" << std::setw(2) << "障碍物1_y(m)"
                    << ","
                    << "\t" << std::setw(2) << "障碍物2_x(m)"
                    << ","
                    << "\t" << std::setw(2) << "障碍物2_y(m)"
                    << ","
                    << "\t" << std::setw(2) << "障碍物3_x(m)"
                    << ","
                    << "\t" << std::setw(2) << "障碍物3_y(m)"
                    << ","
                    << "\t" << std::setw(2) << "障碍物4_x(m)"
                    << ","
                    << "\t" << std::setw(2) << "障碍物4_y(m)"
                    << ","
                    << "\t" << std::setw(2) << "障碍物5_x(m)"
                    << ","
                    << "\t" << std::setw(2) << "障碍物5_y(m)"
                    << ","
                    << "\t" << std::setw(2) << "边界点1_x(m)"
                    << ","
                    << "\t" << std::setw(2) << "边界点1_y(m)"
                    << ","
                    << "\t" << std::setw(2) << "边界点2_x(m)"
                    << ","
                    << "\t" << std::setw(2) << "边界点2_y(m)"
                    << ","
                    << "\t" << std::setw(2) << "边界点3_x(m)"
                    << ","
                    << "\t" << std::setw(2) << "边界点3_y(m)"
                    << ","
                    << "\t" << std::setw(2) << "边界点4_x(m)"
                    << ","
                    << "\t" << std::setw(2) << "边界点4_y(m)"
                    << ","
                    << "\t" << std::setw(2) << "边界点5_x(m)"
                    << ","
                    << "\t" << std::setw(2) << "边界点5_y(m)"
                    << ","


                    << "\t" << std::setw(2) << "life_ui"
                    << ","
                    << "\t" << std::setw(2) << "life_gps"
                    << ","
                    << "\t" << std::setw(2) << "life_global"
                    << ","
                    << "\t" << std::setw(2) << "life_mqtt"
                    << ","
                    << "\t" << std::setw(2) << "life_veh"
                    << ","
                    << "\t" << std::setw(2) << "life_plan"
                    << ","
                    << "\t" << std::setw(2) << "life_ctrl"
                    << ","
                    << "\t" << std::setw(2) << "life_per"
                    << ","
                    << "\t" << std::setw(2) << "life_costmap"
                    << ","
                    << "\t" << std::setw(2) << "life_safe"
                    << ","

                    << "\t" << std::setw(2) << "Safe_制动措施"
                    << ","


                    << "\t" << std::setw(2) << "Per_平均输出频率"
                    << ","
                    << "\t" << std::setw(2) << "Per_预处理模块耗时"
                    << ","
                    << "\t" << std::setw(2) << "Per_地面分割耗时"
                    << ","
                    << "\t" << std::setw(2) << "Per_尘滤除耗时"
                    << ","
                    << "\t" << std::setw(2) << "Per_栅格地图映射耗时"
                    << ","
                    << "\t" << std::setw(2) << "Per_挡墙高度"
                    << ","
                    << "\t" << std::setw(2) << "Per_角度"
                    << ","
                    << "\t" << std::setw(2) << "Per_缺口宽度"
                    << ","

                    << "\t" << std::setw(2) << "GW_接收信号强度指示"
                    << ","
                    << "\t" << std::setw(2) << "GW_参考信号接收功率"
                    << ","
                    << "\t" << std::setw(2) << "GW_参考信号接收质量"
                    << ","
                    << "\t" << std::setw(2) << "GW_信号与干扰加噪声比"
                    << ","

                    << "\t" << std::setw(2) << "Beh_行为状态"
                    << ","

                    << "\t" << std::setw(2) << "Des_是否开始卸载"
                    << ","
                    << "\t" << std::setw(2) << "Des_是否完成卸载"
                    << ","
                    << "\t" << std::setw(2) << "Des2ctrl_life"
                    << ","
                    << "\t" << std::setw(2) << "Des2ctrl_自动驾驶申请"
                    << ","
                    << "\t" << std::setw(2) << "Des2ctrl_装载设置"
                    << "," 
                    << "\t" << std::setw(2) << "Des2ctrl_车斗控制"
                    << ","
                    << "\t" << std::setw(2) << "Des2ctrl_是否鸣笛"
                    << ","
                    << "\t" << std::setw(2) << "Ctrl_是否超速"
                    << ","
                    << "\t" << std::setw(2) << "Ctrl_是否卡住"
                    << ","
                    << "\t" << std::setw(2) << "Ctrl_是否打滑"
                    << ","
                    << "\t" << std::setw(2) << "Ctrl_规划速度异常"
                    << ","
                    << "\t" << std::setw(2) << "Ctrl_规划话题无消息"
                    << ","
                    << "\t" << std::setw(2) << "Ctrl_启动挂挡异常"
                    << ","
                    << "\t" << std::setw(2) << "Ctrl_目标油门开度"
                    << ","
                    << "\t" << std::setw(2) << "Ctrl_目标车辆减速度"
                    << ","

                    << "\t" << std::setw(2) << "Des2plan_任务时间戳"
                    << ","
                    << "\t" << std::setw(2) << "Des2plan_任务ID"
                    << ","
                    << "\t" << std::setw(2) << "Des2plan_路网自动绕障"
                    << ","
                    << "\t" << std::setw(2) << "Des2plan_栅格自动绕障"
                    << ","
                    << "\t" << std::setw(2) << "Des2plan_感知开关"
                    << ","
                    << "\t" << std::setw(2) << "Des2plan_是否衔接任务"
                    << ","
                    << "\t" << std::setw(2) << "Des2plan_命令时间戳"
                    << ","
                    << "\t" << std::setw(2) << "Des2plan_命令类型"
                    << ","
                    // << "\t" << std::setw(2) << "Des2plan_临时限速值"
                    // << ","
                    // << "\t" << std::setw(2) << "Des2plan_强行超车开关"
                    // << ","
                    // << "\t" << std::setw(2) << "Des2plan_跟车距离"
                    // << ","
                    << "\t" << std::setw(2) << "Plan_一级故障"
                    << ","
                    << "\t" << std::setw(2) << "Plan_二级故障"
                    << ","
                    << "\t" << std::setw(2) << "Plan_任务ID"
                    << ","
                    << "\t" << std::setw(2) << "Plan_任务状态"
                    << ","
                    << "\t" << std::setw(2) << "Plan_当前限速"
                    << ","
                    << "\t" << std::setw(2) << "Plan_绕障标志"
                    << ","
                    << "\t" << std::setw(2) << "Plan_会车标志"
                    << ","
                    << "\t" << std::setw(2) << "Plan_跟车标志"
                    << ","
                    << "\t" << std::setw(2) << "Plan_强行超车标志"
                    << ","

                    << "\t" << std::setw(2) << "Veh_驾驶模式过滤值"
                    << ","
                    << "\t" << std::setw(2) << "Veh_制动踏板过滤值"
                    << ","
                    // << "\t" << std::setw(2) << "Veh_转向操作模式过滤值"
                    // << ","
                    << "\t" << std::setw(2) << "Veh_驾驶模式"
                    << ","
                    << "\t" << std::setw(2) << "Veh_自动驾驶准备"
                    << ","
                    << "\t" << std::setw(2) << "Veh_制动踏板开度"
                    << ","
                    // << "\t" << std::setw(2) << "Veh_转向操作模式"
                    // << ","
                    << "\t" << std::setw(2) << "Veh_故障代码"
                    << ","
                    << "\t" << std::setw(2) << "Veh_故障等级"
                    << ","
                    << "\t" << std::setw(2) << "Veh_车斗状态"
                    << ","
                    << "\t" << std::setw(2) << "Veh_车斗位置"
                    << ","
                    << "\t" << std::setw(2) << "Veh_当前档位"
                    << ","
                    << "\t" << std::setw(2) << "Veh_当前曲率"
                    << ","
                    << "\t" << std::setw(2) << "Veh_驻车状态"
                    << ","
                    << "\t" << std::setw(2) << "Veh_制动状态"
                    << ","
                    << "\t" << std::setw(2) << "Veh_气喇叭状态"
                    << ","
                    << "\t" << std::setw(2) << "Veh_电喇叭状态"
                    << ","
                    << "\t" << std::setw(2) << "Veh_ABS激活状态"
                    << ","
                    << "\t" << std::setw(2) << "Veh_Fule"
                    << ","
                    << "\t" << std::setw(2) << "Veh_当前车速"
                    << ","
                    << "\t" << std::setw(2) << "Veh_前桥气压回路"
                    << ","
                    << "\t" << std::setw(2) << "Veh_后桥气压回路"
                    << ","
                    << "\t" << std::setw(2) << "Veh_取力器状态"
                    << ","
                    // << "\t" << std::setw(2) << "Veh_缓速器目标扭矩百分比"
                    // << ","
                    // << "\t" << std::setw(2) << "Veh_缓速器实际扭矩百分比"
                    // << ","
                    << "\t" << std::setw(2) << "Veh_油门踏板开度"
                    << ","
                    // << "\t" << std::setw(2) << "Veh_自动驾驶无法进入原因"
                    // << ","
                    // << "\t" << std::setw(2) << "Veh_自动驾驶退出原因"
                    // << ","
                    << "\t" << std::setw(2) << "Veh_车辆模式反馈"
                    << ","
                    << "\t" << std::setw(2) << "Veh_总重量"
                    << ","
                    << "\t" << std::setw(2) << "Veh_轮胎ID"
                    << ","
                    << "\t" << std::setw(2) << "Veh_1轴左1胎压"
                    << ","
                    << "\t" << std::setw(2) << "Veh_1轴左1胎温"
                    << ","
                    << "\t" << std::setw(2) << "Veh_1轴左2胎压"
                    << ","
                    << "\t" << std::setw(2) << "Veh_1轴左2胎温"
                    << ","
                    << "\t" << std::setw(2) << "Veh_2轴左1胎压"
                    << ","
                    << "\t" << std::setw(2) << "Veh_2轴左1胎温"
                    << ","
                    << "\t" << std::setw(2) << "Veh_2轴左2胎压"
                    << ","
                    << "\t" << std::setw(2) << "Veh_2轴左2胎温"
                    << ","
                    << "\t" << std::setw(2) << "Veh_2轴左3胎压"
                    << ","
                    << "\t" << std::setw(2) << "Veh_2轴左3胎温"
                    << ","
                    << "\t" << std::setw(2) << "Veh_2轴左4胎压"
                    << ","
                    << "\t" << std::setw(2) << "Veh_2轴左4胎温"
                    << ","
                    << "\t" << std::setw(2) << "Veh_3轴左1胎压"
                    << ","
                    << "\t" << std::setw(2) << "Veh_3轴左1胎温"
                    << ","
                    << "\t" << std::setw(2) << "Veh_3轴左2胎压"
                    << ","
                    << "\t" << std::setw(2) << "Veh_3轴左2胎温"
                    << ","
                    << "\t" << std::setw(2) << "Veh_3轴左3胎压"
                    << ","
                    << "\t" << std::setw(2) << "Veh_3轴左3胎温"
                    << ","
                    << "\t" << std::setw(2) << "Veh_3轴左4胎压"
                    << ","
                    << "\t" << std::setw(2) << "Veh_3轴左4胎温"
                    << ","
                    << "\t" << std::setw(2) << "Veh_轮胎状态"
                    << ","
                    << "\t" << std::setw(2) << "Veh_车轮传感器状态"
                    << ","
                    << "\t" << std::setw(2) << "Veh_轮胎气压报警"
                    << ","
                    << "\t" << std::setw(2) << "Veh_轮胎温度报警"
                    << ","
                    << "\t" << std::setw(2) << "Veh_轮胎漏气速率"
                    << ","
                    << "\t" << std::setw(2) << "Veh_轮胎防爆装置状态"
                    << ","
                    << "\t" << std::setw(2) << "Veh_前轴平均速度"
                    << ","
                    << "\t" << std::setw(2) << "Veh_前轴左轮相对速度"
                    << ","
                    << "\t" << std::setw(2) << "Veh_前轴右轮相对速度"
                    << ","
                    << "\t" << std::setw(2) << "Veh_后轴1左轮相对速度"
                    << ","
                    << "\t" << std::setw(2) << "Veh_后轴1右轮相对速度"
                    << ","
                    << "\t" << std::setw(2) << "Veh_后轴2左轮相对速度"
                    << ","
                    << "\t" << std::setw(2) << "Veh_后轴2右轮相对速度"
                    << ","


                    << "\t" << std::setw(2) << "GPS_V"
                    << ","
                    << "\t" << std::setw(2) << "GPS_X"
                    << ","
                    << "\t" << std::setw(2) << "GPS_Y"
                    << ","
                    << "\t" << std::setw(2) << "GPS_状态"
                    << ","

                    << "\t" << std::setw(2) << "UI_感知开关"
                    << ","
                    << "\t" << std::setw(2) << "UI_装载设置"
                    << ","
                    << "\t" << std::setw(2) << "UI_驾驶模式命令"
                    << ","
                    << "\t" << std::setw(2) << "UI_采集路点命令"
                    << ","
                    << "\t" << std::setw(2) << "UI_开始跟踪命令"
                    << ","
                    << "\t" << std::setw(2) << "UI_本地路点文件名"
                    << ","
                    << "\t" << std::setw(2) << "UI_路网文件名"
                    << ","

                    << "\t" << std::setw(2) << "与调度服务器通信状态"
                    << ","
                    << "\t" << std::setw(2) << "与调度系统握手失败"
                    << ","
                    << "\t" << std::setw(2) << "Des_是否任务开始"
                    << ","
                    << "\t" << std::setw(2) << "Des_是否任务结束"
                    << ","
                    << "\t" << std::setw(2) << "Des_是否任务废止"
                    << ","
                    << "\t" << std::setw(2) << "Dis_是否临时限速"
                    << ","
                    << "\t" << std::setw(2) << "Dis_临时限速值"
                    << ","
                    << "\t" << std::setw(2) << "Dis_鸣笛控制"
                    << ","
                    << "\t" << std::setw(2) << "Dis_灯光控制"
                    << ","
                    << "\t" << std::setw(2) << "Dis_cmd"
                    << ","
                    << "\t" << std::setw(2) << "Dis_模式切换"
                    << ","         
                    << "\t" << std::setw(2) << "Dis_绕障命令"
                    << ","   
                    << "\t" << std::setw(2) << "Dis_强行超车开关"
                    << ","
                    << "\t" << std::setw(2) << "Dis_跟车距离"
                    << ","
                    << "\t" << std::setw(2) << "Dis_taskid"
                    << ","           
                    << "\t" << std::setw(2) << "Dis_msgid"
                    << ","
                    << "\t" << std::setw(2) << "Dis_装载设置"
                    << ","
                    << "\t" << std::setw(2) << "Dis_子任务数目"
                    << ","
                    << "\t" << std::setw(2) << "Dis_子任务1类型"
                    << ","
                    << "\t" << std::setw(2) << "Dis_子任务2类型"
                    << ","
                    << "\t" << std::setw(2) << "Dis_region_id"
                    << ","
                    << "\t" << std::setw(2) << "Dis_栅格限速"
                    << ","
                    << "\t" << std::setw(2) << "Dis_目标X"
                    << ","
                    << "\t" << std::setw(2) << "Dis_目标Y"
                    << ","
                    << "\t" << std::setw(2) << "Dis_目标YAW"
                    << ","
                    << "\t" << std::setw(2) << "Dis_目标点属性"
                    << ","
                    << "\t" << std::setw(2) << "Dis_目标区域名"
                    << ","
                    << "\t" << std::setw(2) << "mqtt_继续"
                    << ","
                    << "\t" << std::setw(2) << "mqtt_停车点X"
                    << ","
                    << "\t" << std::setw(2) << "mqtt_停车点Y"
                    << ","
                    << "\t" << std::setw(2) << "mqtt_停车点YAW"
                    << ","
                    << "\t" << std::setw(2) << "narrow_carA_安全收益"
                    << ","
                    << "\t" << std::setw(2) << "narrow_carB_安全收益"
                    << ","
                    << "\t" << std::setw(2) << "narrow_carA_效率收益"
                    << ","
                    << "\t" << std::setw(2) << "narrow_carB_效率收益"
                    << ","
                    << "\t" << std::setw(2) << "narrow_carA_舒适收益"
                    << ","
                    << "\t" << std::setw(2) << "narrow_carB_舒适收益"
                    << ","
                    << "\t" << std::setw(2) << "narrow_carA_驾驶收益"
                    << ","
                    << "\t" << std::setw(2) << "narrow_carB_驾驶收益"
                    << ","
                    << "\t" << std::setw(2) << "narrow_carA_加速度"
                    << ","
                    << "\t" << std::setw(2) << "narrow_carB_加速度"
                    << ","
                    << "\t" << std::setw(2) << "Dis_路段数目"
                    << ","
                    << "\t" << std::setw(2) << "Dis_路段序列"
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << "Dis_路段限速序列"
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ","
                    << "\t" << std::setw(2) << ""
                    << ",";

                WriteFaultLogHead();
                trace_file << std::endl;

                is_print_head = false;
            }

            std::string driver_mode_str = "人工驾驶";
            if (dm_output_data_.current_drive_mode == DriverMode::LocalAutomation)
            {
                driver_mode_str = "UI自动驾驶";
            }
            else if (dm_output_data_.current_drive_mode == DriverMode::RemoteAutomation)
            {
                driver_mode_str = "自动驾驶";
            }
            else if (dm_output_data_.current_drive_mode == DriverMode::RemoteControl)
            {
                driver_mode_str = "远程驾驶";
            }
            else if (dm_output_data_.current_drive_mode == DriverMode::Simulate)
            {
                driver_mode_str = "仿真模式";
            }
            else
            {
                driver_mode_str = "人工驾驶";
            }
            
            int8        task_type[2] = {};
            int8        roadnet_number = 0;
            std::string    roadnet_seq[20] = {};
            float64     road_vel_limit[20] = {};
            // std::string    roadnet_seq_return[20] = {};
            uint16      log_region_id = 0;
            float64     log_target_position_x = 0.0;
            float64     log_target_position_y = 0.0;
            float64     log_target_position_heading = 0.0;
            int8           log_target_position_type = 0;
            std::string      log_target_area_name = {};
            float64     log_grip_vel = 0.0;
            
            schedulingTask_mtx.lock();          
            if(schedulingTaskWrapperData.getSchedulingTask().action_number > 0)
            {
                for(int k = 0;k < 2 && k < schedulingTaskWrapperData.getSchedulingTask().action_number;k++)
                {
                    task_type[k] = schedulingTaskWrapperData.getSchedulingTask().action_data[k].type;
                    if(PlanMode::GRID_MAP_PLAN == (PlanMode) schedulingTaskWrapperData.getSchedulingTask().action_data[k].type)
                    {
                        log_grip_vel = schedulingTaskWrapperData.getSchedulingTask().action_data[k].velocity_limit;
                        log_region_id = schedulingTaskWrapperData.getSchedulingTask().action_data[k].region_id;
                        log_target_position_x = schedulingTaskWrapperData.getSchedulingTask().action_data[k].target_position_x;
                        log_target_position_y = schedulingTaskWrapperData.getSchedulingTask().action_data[k].target_position_y;
                        log_target_position_heading = schedulingTaskWrapperData.getSchedulingTask().action_data[k].target_position_heading;
                        log_target_position_type = schedulingTaskWrapperData.getSchedulingTask().action_data[k].target_position_type;
                        log_target_area_name = schedulingTaskWrapperData.getSchedulingTask().action_data[k].target_area_name;
                    }

                    if(PlanMode::ROAD_NET_PLAN == (PlanMode) schedulingTaskWrapperData.getSchedulingTask().action_data[k].type)
                    {
                        roadnet_number = schedulingTaskWrapperData.getSchedulingTask().action_data[k].road_number;
                        for(int kk = 0;kk < roadnet_number;kk++)
                        {
                            roadnet_seq[kk] =  schedulingTaskWrapperData.getSchedulingTask().action_data[k].road_code[kk];
                            road_vel_limit[kk] =  schedulingTaskWrapperData.getSchedulingTask().action_data[k].road_vel_limit[kk];
                            // roadnet_seq_return[kk] =  schedulingTaskWrapperData.getSchedulingTask().action_data[k].road_code_return[kk];
                        }
                    }
                }
            }
            schedulingTask_mtx.unlock();


            std::string time = GetTime();
            trace_file << time << std::setw(2) << ","
                                << "\t" << std::setw(2) << driver_mode_str << ","
                                << "\t" << std::setw(2) << (uint16)state_output_data_.current_action_state << ","
                                << "\t" << std::setw(2) << (uint16)dm_input_data_.drive_mode_share << ","
                                << "\t" << std::setw(2) << dm_output_data_.is_man_intervent << ","
                                << "\t" << std::setw(2) << (uint16)safety_output_data_.is_traj_end << ","
                                << "\t" << std::setw(2) << m_final_cnt<< ","
                                << "\t" << std::setw(2) << (uint16)safety_output_data_.is_vehicle_motionless << ","
                                << "\t" << std::setw(2) << (uint16)safety_output_data_.is_emerg_fault << ","
                                << "\t" << std::setw(2) << (uint16)safety_output_data_.is_general_fault << ","
                                << "\t" << std::setw(2) << std::hex << (uint32)safety_output_data_.vehicle_level1_fault_code << ","
                                << "\t" << std::setw(2) << std::hex << (uint32)safety_output_data_.vehicle_level2_fault_code << ","
                                << "\t" << std::setw(2) << std::hex << (uint32)safety_output_data_.vehicle_level3_fault_code << ","
                                << "\t" << std::setw(2) << std::hex << (uint64)safety_output_data_.system_level1_fault_code << ","
                                << "\t" << std::setw(2) << std::hex << (uint32)safety_output_data_.system_level2_fault_code << ","
                                << "\t" << std::setw(2) << std::hex << (uint32)safety_output_data_.system_level3_fault_code << ","
                                << "\t" << std::setw(2) << std::dec << (uint16)safety_input_data_.is_recv_new_task_in_driving << ","
                                << "\t" << std::setw(2) << (uint32)state_output_data_.current_state_code.code<< ","
                                << "\t" << std::setw(2) << get_sysCpuUsage() << ","                                  

                                << "\t" << std::setw(2) << safety_output_data_.obstacle_count<< ","
                                << "\t" << std::setw(2) << safety_output_data_.valid_point_count<< ","
                                << "\t" << std::setw(2) << safety_output_data_.total_obstacle_count<< ","
                                << "\t" << std::setw(2) << safety_output_data_.total_point_count<< ","
                                << "\t" << std::setw(2) << safety_output_data_.static_obstacle_count<< ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << safety_output_data_.min_obstacle_x<< ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << safety_output_data_.min_obstacle_y<< ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << safety_output_data_.min_obstacle_collision_dist<< ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << safety_output_data_.avg_obstacle_x<< ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << safety_output_data_.std_obstacle_x<< ","
                                << "\t" << std::setw(2) << safety_output_data_.obstacle_data_valid<< ","
                                << "\t" << std::setw(2) << (uint16)safety_output_data_.aeb_triggered<< ","
                                // << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << safety_output_data_.aeb_distance<< ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << safety_output_data_.aeb_hold_distance<< ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << safety_output_data_.aeb_ttc<< ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << safety_output_data_.aeb_safety_distance<< ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << safety_output_data_.aeb_velocity<< ","
                                << "\t" << std::setw(2) << safety_output_data_.aeb_hold_counter<< ","
                                << "\t" << std::setw(2) << (uint16)safety_output_data_.aeb_active<< ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_obstacle_x[0] < 999.0f ? safety_output_data_.valid_obstacle_x[0] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_obstacle_x[0] < 999.0f ? safety_output_data_.valid_obstacle_y[0] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_obstacle_x[1] < 999.0f ? safety_output_data_.valid_obstacle_x[1] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_obstacle_x[1] < 999.0f ? safety_output_data_.valid_obstacle_y[1] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_obstacle_x[2] < 999.0f ? safety_output_data_.valid_obstacle_x[2] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_obstacle_x[2] < 999.0f ? safety_output_data_.valid_obstacle_y[2] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_obstacle_x[3] < 999.0f ? safety_output_data_.valid_obstacle_x[3] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_obstacle_x[3] < 999.0f ? safety_output_data_.valid_obstacle_y[3] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_obstacle_x[4] < 999.0f ? safety_output_data_.valid_obstacle_x[4] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_obstacle_x[4] < 999.0f ? safety_output_data_.valid_obstacle_y[4] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_point_x[0] < 999.0f ? safety_output_data_.valid_point_x[0] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_point_x[0] < 999.0f ? safety_output_data_.valid_point_y[0] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_point_x[1] < 999.0f ? safety_output_data_.valid_point_x[1] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_point_x[1] < 999.0f ? safety_output_data_.valid_point_y[1] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_point_x[2] < 999.0f ? safety_output_data_.valid_point_x[2] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_point_x[2] < 999.0f ? safety_output_data_.valid_point_y[2] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_point_x[3] < 999.0f ? safety_output_data_.valid_point_x[3] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_point_x[3] < 999.0f ? safety_output_data_.valid_point_y[3] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_point_x[4] < 999.0f ? safety_output_data_.valid_point_x[4] : 0.0f) << ","
                                << "\t" << std::setw(2) << std::fixed << std::setprecision(2) << (safety_output_data_.valid_point_x[4] < 999.0f ? safety_output_data_.valid_point_y[4] : 0.0f) << ","


                                
                                << "\t" << std::setw(2) << std::dec << (uint16)guiLifeSt.gui_live_count << ","
                                << "\t" << std::setw(2) << (uint16)gpsInfo.Alive_Mode << ","
                                << "\t" << std::setw(2) << globalPlanSt.Alive_Mode << ","
                                << "\t" << std::setw(2) << mqttCommSt.heart_beat << ","
                                << "\t" << std::setw(2) << chassisStateWrapper.getVehicleBaseInfo().live_count << ","
                                << "\t" << std::setw(2) << planInfo.header.stamp << ","
                                << "\t" << std::setw(2) << ctrlData.life_count << ","
                                << "\t" << std::setw(2) << (uint16)perceptData.alive_signal << ","   
                                << "\t" << std::setw(2) << (uint32)obstInfo.life_count << "," 
                                << "\t" << std::setw(2) << (uint32)safeData.life_count << ","      

                                << "\t" << std::setw(2) << (uint32)safeData.brake_measures << ","                         

                                << "\t" << std::setw(2) << perceptData.fps << ","
                                << "\t" << std::setw(2) << perceptData.pre_cost << ","
                                << "\t" << std::setw(2) << perceptData.seg_cost << ","
                                << "\t" << std::setw(2) << perceptData.dust_filter_cost << ","
                                << "\t" << std::setw(2) << perceptData.map_cost << ","
                                << "\t" << std::setw(2) << perceptwallData.wall_height << ","
                                << "\t" << std::setw(2) << perceptwallData.wall_angle << ","
                                << "\t" << std::setw(2) << perceptwallData.gap_width << ","
                                
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << gatewayData.GW_Rssi<< ","
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << gatewayData.GW_Rsrp<< ","
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << gatewayData.GW_Rsrq<< ","
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << gatewayData.GW_Sinr<< ","

                                << "\t" << std::setw(2) << (uint16)behaviorData.behavior << ","

                                << "\t" << std::setw(2) << (uint16)state_output_data_.is_start_dump << ","
                                << "\t" << std::setw(2) << (uint16)state_input_data_.is_finish_dump << ","
                                << "\t" << std::setw(2) << pub_decision2ctrl_msg.life_count << ","
                                << "\t" << std::setw(2) << (uint16)pub_decision2ctrl_msg.auto_drive_allow << ","
                                << "\t" << std::setw(2) << (uint16)pub_decision2ctrl_msg.load_status << ","
                                << "\t" << std::setw(2) << (uint16)pub_decision2ctrl_msg.dump_action << ","
                                << "\t" << std::setw(2) << (uint16)pub_decision2ctrl_msg.horn_req << ","
                                << "\t" << std::setw(2) << (uint16)ctrlData.exceeding_speed_limit<< ","
                                << "\t" << std::setw(2) << (uint16)ctrlData.is_stuck<< ","
                                << "\t" << std::setw(2) << (uint16)ctrlData.is_slip<< ","
                                << "\t" << std::setw(2) << (uint16)ctrlData.is_plan_vel_normal<< ","
                                << "\t" << std::setw(2) << (uint16)ctrlData.plan_message_error<< ","
                                << "\t" << std::setw(2) << (uint16)ctrlData.start_shift_normal<< ","
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << ctrl2ChasData.TargetThrottle<< ","
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << ctrl2ChasData.TargetDec<< ","


                                << "\t" << std::setw(2) << timeToStr(pub_decision2plan_task_msg.header).c_str()<< ","
                                << "\t" << std::setw(2) << pub_decision2plan_task_msg.task_id<< ","
                                << "\t" << std::setw(2) << (uint16)pub_decision2plan_task_msg.auto_driving_detour_switch<< ","
                                << "\t" << std::setw(2) << (uint16)pub_decision2plan_task_msg.auto_parking_detour_switch<< ","
                                << "\t" << std::setw(2) << (uint16)pub_decision2plan_task_msg.perception_switch<< ","
                                << "\t" << std::setw(2) << (uint16)pub_decision2plan_task_msg.is_connected<< ","
				<< "\t" << std::setw(2) << timeToStr(pub_decision2plan_command_msg.header).c_str()<< ","
                                << "\t" << std::setw(2) << pub_decision2plan_command_msg.active_command.type<< ","
                                // << "\t" << std::setw(2) << pub_decision2plan_command_msg.active_command.limit_vel<< ","
                                // << "\t" << std::setw(2) << (uint16)pub_decision2plan_command_msg.active_command.is_force_overtaking<< ","
                                // << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << pub_decision2plan_command_msg.active_command.follow_distance<< ","
                                << "\t" << std::setw(2) << planInfo.primary_fault << ","
                                << "\t" << std::setw(2) << planInfo.secondary_fault << ","
                                << "\t" << std::setw(2) << planInfo.task_id << ","
                                << "\t" << std::setw(2) << planInfo.task_status << ","
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << planInfo.current_speed_limit << ","
                                << "\t" << std::setw(2) << (uint16)planInfo.plan_status.detour_flag << ","
                                << "\t" << std::setw(2) << (uint16)planInfo.plan_status.meet_flag << ","
                                << "\t" << std::setw(2) << (uint16)planInfo.plan_status.car_following_model << ","
                                << "\t" << std::setw(2) << (uint16)planInfo.plan_status.overtaking_flag << ","


                                << "\t" << std::setw(2) << safety_output_data_.fliter_current_driving_state << ","
                                << "\t" << std::setw(2) << safety_output_data_.fliter_brake_pedel_state << ","
                                // << "\t" << std::setw(2) << safety_output_data_.fliter_ehi_operation_state << ","
                                << "\t" << std::setw(2) << (uint16)chassisStateWrapper.getVehicleBaseInfo().ADCU_Drive_Mode << ","
                                << "\t" << std::setw(2) << chassisStateWrapper.getVehicleBaseInfo().Auto_Drive_Ready << ","
                                << "\t" << std::setw(2) << chassisStateWrapper.getVehicleBaseInfo().ADCU_BrkPedPos << ","
                                // << "\t" << std::setw(2) << chassisStateWrapper.getVehicleBaseInfo().EHI_Operation_State << ","
                                << "\t" << std::setw(2) <<  (uint16)chassisStateWrapper.getVehicleBaseInfo().ADCU_FaultCode << ","
                                << "\t" << std::setw(2) <<  (uint16)chassisStateWrapper.getVehicleBaseInfo().ADCU_FaultLvl << ","
                                << "\t" << std::setw(2) << (uint16)chassisStateWrapper.getVehicleBaseInfo().wagon_status << ","
                                << "\t" << std::setw(2) << (uint16)chassisStateWrapper.getVehicleBaseInfo().ADCU_WagonBoxPos << ","
                                << "\t" << std::setw(2) << chassisStateWrapper.getVehicleBaseInfo().ActualGear << ","
                                << "\t" << std::setw(2) << chassisStateWrapper.getVehicleBaseInfo().ActualCurverature << ","
                                << "\t" << std::setw(2) << chassisStateWrapper.getVehicleBaseInfo().park_status << ","
                                << "\t" << std::setw(2) << chassisStateWrapper.getVehicleBaseInfo().foundation_brake << ","
                                << "\t" << std::setw(2) <<  (uint16)chassisStateWrapper.getVehicleBaseInfo().LCC_HornAirSta<< ","
                                << "\t" << std::setw(2) <<  (uint16)chassisStateWrapper.getVehicleBaseInfo().LCC_HornElcSta<< ","
                                << "\t" << std::setw(2) <<  (uint16)chassisStateWrapper.getVehicleBaseInfo().ADCU_EBS_ABS_Actv << ","
                                << "\t" << std::setw(2) <<  (uint16)chassisStateWrapper.getVehicleBaseInfo().IC_FuelLevel << ","
                                << "\t" << std::setw(2) << chassisStateWrapper.getVehicleBaseInfo().ActualSpeed << ","
                                << "\t" << std::setw(2) << chassisStateWrapper.getVehicleBaseInfo().IC_FrontPress << ","
                                << "\t" << std::setw(2) << chassisStateWrapper.getVehicleBaseInfo().IC_RearPress << ","
                                << "\t" << std::setw(2) <<  (uint16)chassisStateWrapper.getVehicleBaseInfo().THCU_PTOSta << ","
                                // << "\t" << std::setw(2) <<  chassisStateWrapper.getVehicleBaseInfo().ADCU_RtdTgtTqPct << ","
                                // << "\t" << std::setw(2) <<  chassisStateWrapper.getVehicleBaseInfo().ADCU_AMTActTq << ","
                                << "\t" << std::setw(2) <<  chassisStateWrapper.getVehicleBaseInfo().ADCU_AccPedPos << ","
                                // << "\t" << std::setw(2) <<  chassisStateWrapper.getVehicleBaseInfo().ADCU_AutoDrvNotRdyReason << ","
                                // << "\t" << std::setw(2) <<  chassisStateWrapper.getVehicleBaseInfo().ADCU_AutoDrvExistReason << ","
                                << "\t" << std::setw(2) <<  chassisStateWrapper.getVehicleBaseInfo().THCU_VehMode << ","
                                << "\t" << std::setw(2) <<  chassisStateWrapper.getVehicleBaseInfo().WS_TotalWeight << ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_id << ","
         
                                << "\t" << std::setw(2) <<  state_input_data_.tire_press[0]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_temp[0]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_press[1]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_temp[1]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_press[2]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_temp[2]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_press[3]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_temp[3]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_press[4]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_temp[4]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_press[5]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_temp[5]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_press[6]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_temp[6]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_press[7]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_temp[7]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_press[8]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_temp[8]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_press[9]<< ","
                                << "\t" << std::setw(2) <<  state_input_data_.tire_temp[9]<< ","

                                << "\t" << std::setw(2) <<  (uint16)chassisStateWrapper.getVehicleBaseInfo().TPMS_TireSta << ","
                                << "\t" << std::setw(2) <<  (uint16)chassisStateWrapper.getVehicleBaseInfo().TPMS_TireSensorSta << ","
                                << "\t" << std::setw(2) <<  (uint16)chassisStateWrapper.getVehicleBaseInfo().TPMS_TirePressWarn << ","
                                << "\t" << std::setw(2) <<  (uint16)chassisStateWrapper.getVehicleBaseInfo().TPMS_TireTempWarn << "," 
                                << "\t" << std::setw(2) <<  chassisStateWrapper.getVehicleBaseInfo().TPMS_TireAirLeakageRate << ","
                                << "\t" << std::setw(2) <<  (uint16)chassisStateWrapper.getVehicleBaseInfo().TPMS_TireProofSta << ","
                                << "\t" << std::setw(2) <<  chassisStateWrapper.getVehicleBaseInfo().EBS_FrontAxle_AvgSpd << ","
                                << "\t" << std::setw(2) <<  chassisStateWrapper.getVehicleBaseInfo().EBS_FrontAxleLeft_RelSpd << ","
                                << "\t" << std::setw(2) <<  chassisStateWrapper.getVehicleBaseInfo().EBS_FrontAxleRight_RelSpd << ","
                                << "\t" << std::setw(2) <<  chassisStateWrapper.getVehicleBaseInfo().EBS_RearAxle1Left_RelSpd << ","
                                << "\t" << std::setw(2) <<  chassisStateWrapper.getVehicleBaseInfo().EBS_RearAxle1Right_RelSpd << ","
                                << "\t" << std::setw(2) <<  chassisStateWrapper.getVehicleBaseInfo().EBS_RearAxle2Left_RelSpd << ","
                                << "\t" << std::setw(2) <<  chassisStateWrapper.getVehicleBaseInfo().EBS_RearAxle2Right_RelSpd << ","

                                

                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(4) << 3.6 * gpsInfo.vel << ","
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << gpsInfo.e << ","
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << gpsInfo.n << ","
                                << "\t" << std::setw(2) << (uint16)gpsInfo.Status << ","


                                << "\t" << std::setw(2) << (uint16)uI2DecisionMsgWrapperData.getUICmd().percept_switch << ","
                                << "\t" << std::setw(2) << (uint16)uI2DecisionMsgWrapperData.getUICmd().load_status << ","
                                << "\t" << std::setw(2) << (uint16)uI2DecisionMsgWrapperData.getUICmd().drive_mode_cmd << ","
                                << "\t" << std::setw(2) << (uint16)uI2DecisionMsgWrapperData.getUICmd().collect_traj_cmd << ","
                                << "\t" << std::setw(2) << (uint16)uI2DecisionMsgWrapperData.getUICmd().trace_traj_cmd << ","
                                << "\t" << std::setw(2) << uI2DecisionMsgWrapperData.getUICmd().local_traj_name << ","
                                << "\t" << std::setw(2) << uI2DecisionMsgWrapperData.getUICmd().roadnet_traj_name << ","

                                << "\t" << std::setw(2) << (uint16)mqttCommSt.connection << ","
                                << "\t" << std::setw(2) << (uint16)mqttBackAck.reply << ","
                                << "\t" << std::setw(2) << (uint16)state_output_data_.is_task_start << ","
                                << "\t" << std::setw(2) << (uint16)state_output_data_.is_task_finish << ","
                                << "\t" << std::setw(2) << (uint16)state_output_data_.is_task_abolish << ","
                                << "\t" << std::setw(2) << (uint16)schedulingTempVel.isEnabled << ","
                                << "\t" << std::setw(2) << (uint16)schedulingTempVel.limit << ","
                                << "\t" << std::setw(2) << (uint16)schedulingHorn.isEnabled << ","
                                << "\t" << std::setw(2) << (uint16)schedulingLight.control << ","
                                << "\t" << std::setw(2) << (uint16)schedulingCmd.action << ","
                                << "\t" << std::setw(2) << (uint16)schedulingSwitch.action << ","   
                                << "\t" << std::setw(2) << (uint16)schedulingDetour.action << ","  
                                << "\t" << std::setw(2) << (uint16)overTakingData.action << ","
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << followDistanceData.followDistance << ","
                                << "\t" << std::setw(2) << schedulingTaskWrapperData.getSchedulingTask().task_id << ","
                                << "\t" << std::setw(2) << schedulingTaskWrapperData.getSchedulingTask().msg_id << ","  
                                << "\t" << std::setw(2) << (uint16)(schedulingTaskWrapperData.getSchedulingTask().load_status+1) << ","
                                << "\t" << std::setw(2) << (uint16)schedulingTaskWrapperData.getSchedulingTask().action_number << ","
                                << "\t" << std::setw(2) << (uint16) task_type[0] << ","
                                << "\t" << std::setw(2) << (uint16) task_type[1] << ","
                                << "\t" << std::setw(2) << log_region_id << ","
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << log_grip_vel << ","
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << log_target_position_x << ","
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << log_target_position_y << ","
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << log_target_position_heading << ","
                                << "\t" << std::setw(2) <<  (uint16)log_target_position_type << ","
                                << "\t" << std::setw(2) <<  log_target_area_name << ","
                                
                                << "\t" << std::setw(2) << (uint16)schedulingIsContinue.isContinue << ","
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2)  << schedulingParkPotPark.parkPosition[0] << ","
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << schedulingParkPotPark.parkPosition[1] << ","
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << schedulingParkPotPark.parkPosition[2] << ","

                                // << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << narrow_input_data_.trucksInfo.sub_vehicle[0].vel << ","
                                // << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << narrow_input_data_.trucksInfo.sub_vehicle[0].acc << ","
                                // << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << narrow_input_data_.trucksInfo.sub_vehicle[0].vehicle_pose.position_x << ","
                                // << "\t" << std::setw(2) << std::fixed <<std::setprecision(2) << narrow_input_data_.trucksInfo.sub_vehicle[0].vehicle_pose.position_y << ","
                                << "\t" << std::setw(2) << narrow_output_data_.carA_safety << ","
                                << "\t" << std::setw(2) << narrow_output_data_.carB_safety << ","
                                << "\t" << std::setw(2) << narrow_output_data_.CarA_eff << ","
                                << "\t" << std::setw(2) << narrow_output_data_.CarB_eff << ","
                                << "\t" << std::setw(2) << narrow_output_data_.CarA_com << ","
                                << "\t" << std::setw(2) << narrow_output_data_.CarB_com << ","
                                << "\t" << std::setw(2) << narrow_output_data_.CarA_U << ","
                                << "\t" << std::setw(2) << narrow_output_data_.CarB_U << ","
                                << "\t" << std::setw(2) << narrow_output_data_.best_CarA_accel << ","
                                << "\t" << std::setw(2) << narrow_output_data_.best_CarB_accel << ","

                                << "\t" << std::setw(2) << (uint16)roadnet_number << ","
                                << "\t" << std::setw(2) << roadnet_seq[0] << ","
                                << "\t" << std::setw(2) << roadnet_seq[1] << ","
                                << "\t" << std::setw(2) << roadnet_seq[2] << ","
                                << "\t" << std::setw(2) << roadnet_seq[3] << ","
                                << "\t" << std::setw(2) << roadnet_seq[4] << ","
                                << "\t" << std::setw(2) << roadnet_seq[5] << ","
                                << "\t" << std::setw(2) << roadnet_seq[6] << ","
                                << "\t" << std::setw(2) << roadnet_seq[7] << ","
                                << "\t" << std::setw(2) << roadnet_seq[8] << ","
                                << "\t" << std::setw(2) << roadnet_seq[9] << ","
                                << "\t" << std::setw(2) << roadnet_seq[10] << ","
                                << "\t" << std::setw(2) << roadnet_seq[11] << ","
                                << "\t" << std::setw(2) << roadnet_seq[12] << ","
                                << "\t" << std::setw(2) << roadnet_seq[13] << ","
                                << "\t" << std::setw(2) << roadnet_seq[14] << ","                                
                                << "\t" << std::setw(2) << road_vel_limit[0] << ","
                                << "\t" << std::setw(2) << road_vel_limit[1] << ","
                                << "\t" << std::setw(2) << road_vel_limit[2] << ","
                                << "\t" << std::setw(2) << road_vel_limit[3] << ","
                                << "\t" << std::setw(2) << road_vel_limit[4] << ","
                                << "\t" << std::setw(2) << road_vel_limit[5] << ","
                                << "\t" << std::setw(2) << road_vel_limit[6] << ","
                                << "\t" << std::setw(2) << road_vel_limit[7] << ","
                                << "\t" << std::setw(2) << road_vel_limit[8] << ","
                                << "\t" << std::setw(2) << road_vel_limit[9] << ","
                                << "\t" << std::setw(2) << road_vel_limit[10] << ","
                                << "\t" << std::setw(2) << road_vel_limit[11] << ","
                                << "\t" << std::setw(2) << road_vel_limit[12] << ","
                                << "\t" << std::setw(2) << road_vel_limit[13] << ","
                                << "\t" << std::setw(2) << road_vel_limit[14] << ",";

            WriteFaultLog();
            trace_file << std::endl;

            int l = trace_file.tellp(); // 当前get流指针的位置
            /*文件大于10M重新创建*/
            if (l > 10  * 1024 * 1024)
            {
                is_print_head = true;
            }
        }

    }
}