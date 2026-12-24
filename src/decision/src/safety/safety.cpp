#include <cmath>
#include <vector>
#include <sstream>
#include <unistd.h>
#include "safety.h"
#include "../gci/datastream_gci.h"
#include "../util/common.h"
#include "fault_config_loader.h"
#include <cstdio>
#include <iostream>
#include <locale>

std::unordered_map<std::string, FaultConfig> g_fault_config;
GlobalParam g_global_param;
std::mutex g_config_mutex;
int g_test_cnt = 0;

namespace zpollo
{
    namespace decider
    {
        // 局部静态单例，无内存泄漏
        Safety *Safety::GetInstance()
        {
            static Safety inst;
            return &inst;
        }

        void Safety::Action()
        {
            static uint16 m_start_delay_count = 0;
            static uint16 exceed_speed_cnt = 0;
            static bool exceed_speed_flag = false;

            // std::locale::global(std::locale(""));
            
            GetCycleTime();

            PrepareInputData();
            InitOutputData();
           
            CheckFaultState();

            ShieldFaultInStartDelay(m_start_delay_count);

            /* 将本时刻所有故障存入日志 */
            PersistFaultListToShareData();

            uploadAllFaults(); 
            

            SetAccDecLimitInAutoMode();
            DebounceVehicleStates();
            PersistOutputData();
            double run_time = GetCycleTime();
        }

        void Safety::PrepareInputData()
        {
            ShareData* pShare = ShareData::GetInstance();
            if (nullptr == pShare)
            {
                LOG(error) << "ShareData instance is null!";
                return;
            }
            pShare->SetSafetyInputData();
            pShare->GetInputData(safety_input_data_);
            Paras para;
            pShare->GetInputData(para);
        }

        void Safety::InitOutputData()
        {
            safety_output_data_.is_emerg_fault = false;
            safety_output_data_.is_general_fault = false;
            safety_output_data_.is_agreed_exception = false;
            safety_output_data_.last_ack_sent = false;
            safety_output_data_.is_traj_end = IsTrajEnd();
            safety_output_data_.is_vehicle_motionless = IsVehMotionless();
            safety_output_data_.vehicle_level1_fault_code = (uint32)VehicleLevel1Fault::NoError;
            safety_output_data_.vehicle_level2_fault_code = (uint32)VehicleLevel2Fault::NoError;
            safety_output_data_.vehicle_level3_fault_code = (uint32)VehicleLevel3Fault::NoError;
            safety_output_data_.system_level1_fault_code = (uint64)SystemLevel1Fault::NoError;
            safety_output_data_.system_level2_fault_code = (uint32)SystemLevel2Fault::NoError;
            safety_output_data_.system_level3_fault_code = (uint32)SystemLevel3Fault::NoError;
            safety_output_data_.current_fault = safety_input_data_.planInfo.primary_fault;
            safety_output_data_.need_redundant_brake = false;
        }

        void Safety::PersistOutputData()
        {
            ShareData* pShare = ShareData::GetInstance();
            if (nullptr != pShare)
            {
                pShare->SetOutputData(safety_output_data_);
            }
        }

        void Safety::CheckFaultState()
        {   
            /* 仿真模式不报故障故障*/
            // if (DriverMode::Simulate == safety_input_data_.current_drive_mode)
            // {
            //     return;
            // }
            /* 检测底盘节点故障*/
            CheckCansensorFaults();

            /* 检测控制节点故障*/
            CheckControlFaults();

            /* 检测决策节点故障*/
            CheckDecisionFaults();

            /* 检测通信节点故障*/
            CheckMqttFaults();

            /* 检测规划节点故障*/
            CheckPlanFaults();

            /* 检测感知节点故障*/
            CheckPerceptFaults();

            /* 检测整车节点故障*/
            CheckVehicleFaults();

        }

        void Safety::ShieldFaultInStartDelay(uint16& start_delay_count)
        {
            start_delay_count++;
            if (start_delay_count < safety_input_data_.StartDelayTimes)
            {
                safety_output_data_.system_level1_fault_code = 0;
                safety_output_data_.system_level2_fault_code = 0;
                safety_output_data_.system_level3_fault_code = 0;
                safety_output_data_.vehicle_level1_fault_code = 0;
                safety_output_data_.vehicle_level2_fault_code = 0;
                safety_output_data_.vehicle_level3_fault_code = 0;
                safety_output_data_.need_redundant_brake = false;
                safety_output_data_.is_emerg_fault = false;
                safety_output_data_.is_general_fault = false;
            }
            else
            {
                start_delay_count = safety_input_data_.StartDelayTimes;
            }
        }


        void Safety::SetAccDecLimitInAutoMode()
        {
            if (DriverMode::ManualWork != safety_input_data_.current_drive_mode)
            {
                safety_output_data_.dec_limit = GetDecLimit();
                safety_output_data_.acc_limit = GetAccLimit();
            }
        }

        void Safety::DebounceVehicleStates()
        {
            safety_output_data_.fliter_current_driving_state = DebounceProc1(safety_input_data_.vehicle_base_info.ADCU_Drive_Mode);
            // safety_output_data_.fliter_ehi_operation_state = DebounceProc3(safety_input_data_.vehicle_base_info.EHI_Operation_State);
        }

        // void Safety::TriggerAckAndSetFault(AckType ack_type, uint8 ack_code, uin64 fault_code)
        void Safety::TriggerAckAndSetFault(AckType ack_type, uint8 ack_code)
        {
            // safety_output_data_.is_agreed_exception = true;
            safety_output_data_.last_ack_sent = true;
            // safety_output_data_.system_level1_fault_code |= fault_code;
            auto pGci = Cdecision_GCI::GetInstance();
            auto pShare = ShareData::GetInstance();
            if (pGci && pShare)
            {
                pGci->PublishTruckAckMsg(pShare->PackTruckAckMsg(ack_type, ack_code));
            }
        }

        void Safety::CheckDecisionFaults()
        {
            Paras para = ShareData::GetParaInputData();
            /* 感知节点失联*/
            // if (!IsPerceptNodeOnline((uint32)safety_input_data_.percept_data.alive_signal))
            // {
            //     addFaultByCode("决策模块", "0x300101");
            // }
             /* 底盘节点失联*/
            if (!IsCansensorNodeOnline((uint32)safety_input_data_.cansensor_st.can_live_count))
            {
                addFaultByCode("决策模块", "0x300102");
            }
            /* 代价地图节点失联*/
            // if (!IsCostmapNodeOnline((uint32)safety_input_data_.obstacle_lifecn))
            // {
            //     addFaultByCode("决策模块", "0x300103");
            // }
            /* gui节点失联*/
            if (!IsGuiNodeOnline((uint32)safety_input_data_.gui_life_data.gui_live_count))
            {
                addFaultByCode("决策模块", "0x300104");
            }

            /* mqtt节点失联*/
            if (!IsMqttNodeOnline((uint32)safety_input_data_.mqtt_data.heart_beat))
            {
                addFaultByCode("决策模块", "0x300105");
            }

            /* 举斗异常*/
            int dump_fault = IsDumpAbnormal(safety_input_data_.vehicle_base_info.wagon_status,
                safety_input_data_.vehicle_base_info.ADCU_WagonBoxPos,
                safety_input_data_.vehicle_base_info.THCU_VehSpd,
                safety_input_data_.vehicle_base_info.ActualGear,
                safety_input_data_.is_start_dump);
            if (dump_fault == 1)
            {
                addFaultByCode("决策模块", "0x300201");
            }
            if (dump_fault == 2)
            {
                addFaultByCode("决策模块", "0x300202");
            }
            if (dump_fault == 3)
            {
                addFaultByCode("决策模块", "0x300203");
            }

            /* 制动故障*/
            int brake_fault = CheckBrakeFaultType();
            if (brake_fault == 1)
            {
                addFaultByCode("决策模块", "0x300204");
                safety_output_data_.need_redundant_brake = true;
            }
            if (brake_fault == 2)
            {
                addFaultByCode("决策模块", "0x300205");
            }
            if (brake_fault == 3)
            {
                addFaultByCode("决策模块", "0x300206");
            }
            if (brake_fault == 4)
            {
                addFaultByCode("决策模块", "0x300207");
            }

            /* 驻车不响应*/
            // int park_fault = CheckParkingFault();
            // if (park_fault == 1)
            // {
            //     addFaultByCode("决策模块", "0x300208");
            // }
            // if (park_fault == 2)
            // {
            //     addFaultByCode("决策模块", "0x300208");
            // }

            /* 档位不响应*/
            // if (CheckGearNoResponse())
            // {
            //     addFaultByCode("决策模块", "0x300209");
            // }

            /* 油门响应故障*/
            // int throttle_fault = CheckThrottleResponseFault();
            // if (throttle_fault == 1)
            // {
            //     addFaultByCode("决策模块", "0x300210");
            // }
            // if (throttle_fault == 2)
            // {
            //     addFaultByCode("决策模块", "0x300211");
            // }

            /* 控制指令超时*/
            if (!IsCtrlCmdOnline(safety_input_data_.ctrl_data.life_count))
            {
                addFaultByCode("决策模块", "0x300301");
            }

            /* 溜车故障*/
            // int rolling_fault = CheckRollingFault();
            // if (rolling_fault == 1)
            // {
            //     addFaultByCode("决策模块", "0x300302");
            // }
            // if (rolling_fault == 2)
            // {
            //     addFaultByCode("决策模块", "0x300303");
            // }
            // if (rolling_fault == 3)
            // {
            //     addFaultByCode("决策模块", "0x300304");
            // }
            // if (rolling_fault == 4)
            // {
            //     addFaultByCode("决策模块", "0x300305");
            // }

            /* 轮速异常*/
            // int wheel_fault = CheckWheelFault();
            // if (wheel_fault == 1)
            // {
            //     addFaultByCode("决策模块", "0x300306");
            // }
            // if (wheel_fault == 2)
            // {
            //     addFaultByCode("决策模块", "0x300307");
            // }
            // if (wheel_fault == 3)
            // {
            //     addFaultByCode("决策模块", "0x300308");
            // }

            /* 频繁刹车*/
            if (CheckFrequentBrakeSimple())
            {
                addFaultByCode("决策模块", "0x300309");
            }

            /* 调度任务信息有误*/
            if(safety_input_data_.is_task_info_abnormal)
            {
                addFaultByCode("决策模块", "0x300401");
            }

            /* 车辆行驶过程中收到调度任务*/
            if (safety_input_data_.is_recv_new_task_in_driving  && DriverMode::ManualWork != safety_input_data_.current_drive_mode )
            {
                addFaultByCode("决策模块", "0x300403");
            }

            /* 接收到原地掉头路网序列*/
            // if(RoadSqeChk() && DriverMode::ManualWork != safety_input_data_.current_drive_mode )
            // {
            //     addFaultByCode("决策模块", "0x300402");
            //     // TriggerAckAndSetFault(AckType::TASK,0x40,(uint32)SystemLevel2Fault::RoadSqeAbnomal);
            //     TriggerAckAndSetFault(AckType::TASK,0x40);
            // }

            /* GPS节点失联*/
            // if (!IsGpsNodeOnline((uint32)safety_input_data_.gps_info.Alive_Mode))
            // {
            //     addFaultByCode("决策模块", "0x300501");
            // }
            /*gps无法完成初始化*/
            // if (IsGpsInitSt())
            // {
            //     addFaultByCode("决策模块", "0x300502");
            // }
            /*gps无法进入组合惯导模式*/
            if (!IsGpsCombineMode())
            {
                addFaultByCode("决策模块", "0x300503");
            }
            /*gps无法获得稳定解*/
            if (!IsGpsStableSolution())
            {
                addFaultByCode("决策模块", "0x300504");
            }


            /* 车速反馈异常*/
            int speed_fault = CheckSpeedFault();
            if (speed_fault == 1)
            {
                addFaultByCode("决策模块", "0x300601");
            }
            if (speed_fault == 2)
            {
                addFaultByCode("决策模块", "0x300602");
            }

            /* 持续超速*/
            if (CheckContinuousExceedSpeedFault())
            {
                addFaultByCode("决策模块", "0x300603");
            }

            /* 挡墙安全检测*/
            if (CheckWallSafety(0, safety_input_data_.perceptwall_data.wall_height) == 1)
            {
                addFaultByCode("决策模块", "0x300701");
            }
            if (CheckWallSafety(1, safety_input_data_.perceptwall_data.wall_angle) == 2)
            {
                addFaultByCode("决策模块", "0x300703");
            }
            if (CheckWallSafety(1, safety_input_data_.perceptwall_data.wall_angle) == 3)
            {
                addFaultByCode("决策模块", "0x300704");
            }
            if (CheckWallSafety(2, safety_input_data_.perceptwall_data.gap_width) == 4)
            {
                addFaultByCode("决策模块", "0x300705");
            }

            // /* 速度是否异常（车速明显低于定位车速）*/
            // if (!IsSpeedNormal(safety_input_data_.gps_info.vel, safety_input_data_.vehicle_base_info.ActualSpeed))
            // {
            //     addFaultByCode("决策模块", "0x300601");
            // }

            /* 超速*/
            // if (1 == safety_input_data_.ctrl_data.exceeding_speed_limit && DriverMode::ManualWork != safety_input_data_.current_drive_mode)
            // {
            //     addFaultByCode("控制模块", "0x200103");
            // }
            
            /*规划器未关闭接收到新任务*/
            if (20 == safety_input_data_.planInfo.primary_fault )
            // if (20 == safety_input_data_.planInfo.primary_fault || TaskStateChk())
            {
                // LOG(info) << "规划器未关闭接收到新任务，触发ACK！！";
                addFaultByCode("决策模块", "0x300801");

                // TriggerAckAndSetFault(AckType::TASK,0x80,(uint32)SystemLevel1Fault::PlannerOnRecvNewTask);
            }

            /* 卸载倾斜警告*/
            if ((fabs(safety_input_data_.gps_info.Roll) > ROLL_ALARM_THRESHOLD) && (ActionState::DUMP_MINERAL_ING == safety_input_data_.current_action_state))
            {
                addFaultByCode("决策模块", "0x300802");
            }

            /* 智驾计算单元CPU可使用率严重不足 */
            // if (get_sysCpuUsage() > CPU_USAGE_HIGH_THRESHOLD)
            // {
            //     addFaultByCode("决策模块", "0x300803");
            // }

            /* 智驾计算单元设备温度过高 */
            {
                double cpu_temp = get_sysCpuTemp();
                if (cpu_temp > 0.0 && cpu_temp > CPU_TEMP_HIGH_THRESHOLD)
                {
                    addFaultByCode("决策模块", "0x300804");
                }
            }


            bool aeb_should_trigger = false;

            if (!para.aeb.AEB_Enable)
            {
                // AEB关闭，重置所有状态
                aeb_active_ = false;
                aeb_trigger_gear_ = 0;
                aeb_hold_counter_ = 0;
                aeb_hold_distance_ = 999.0f;
                aeb_clear_counter_ = 0;
                aeb_should_trigger = false;
                safety_output_data_.aeb_distance = 999.0f;
            }
            else if (aeb_active_) 
            {
                float current_dist = GetMinObstacleDistance(aeb_trigger_gear_);
                safety_output_data_.aeb_distance = current_dist;

                // 条件1：障碍物仍然存在且距离 < 触发距离 × 1.5
                if (current_dist < 999.0f && current_dist < aeb_hold_distance_ * 1.5f) 
                {
                    aeb_should_trigger = true;  
                    aeb_hold_counter_++;
                    aeb_clear_counter_ = 0; 
                    // LOG(info) << "AEB保持: 触发档位=" << aeb_trigger_gear_
                    //         << ", 距离=" << current_dist 
                    //         << "m, 帧数=" << aeb_hold_counter_;
                } 
                // 条件2：障碍物消失（或远离），连续确认后退出
                else 
                {
                    aeb_clear_counter_++; 
                    
                    // 连续70帧（≈1.4秒）确认障碍物已消失，退出AEB
                    if (aeb_clear_counter_ > 70)  
                    {
                        aeb_active_ = false;  
                        aeb_trigger_gear_ = 0;
                        aeb_hold_counter_ = 0;       
                        aeb_hold_distance_ = 999.0f; 
                        aeb_clear_counter_ = 0;   
                        aeb_should_trigger = false;
                        // LOG(info) << "AEB退出: 障碍物消失确认";
                    }
                    else 
                    {
                        aeb_should_trigger = true;
                        // LOG(info) << "AEB保持: 障碍物消失确认中 " 
                        //         << aeb_clear_counter_ << "/70";
                    }
                }
            } 
            else 
            {
                if (CheckAEB()) 
                {
                    int trigger_gear = safety_input_data_.vehicle_base_info.ActualGear;
                    // LOG(info) << "AEB触发！触发档位=" << trigger_gear;
                    aeb_active_ = true;
                    aeb_trigger_gear_ = trigger_gear;
                    aeb_hold_counter_ = 0;
                    aeb_hold_distance_ = GetMinObstacleDistance(trigger_gear);
                    aeb_clear_counter_ = 0; 
                    aeb_should_trigger = true;
                }
            }

            // 输出AEB状态
            safety_output_data_.aeb_triggered = aeb_should_trigger;
            safety_output_data_.aeb_hold_counter = aeb_hold_counter_;
            safety_output_data_.aeb_active = aeb_active_;
            safety_output_data_.aeb_hold_distance = aeb_hold_distance_;

            /* AEB作为决策状态(AS_AEB_STOP)输出，不再作为故障码上报 */
            /* if (aeb_should_trigger) 
            {
                // safety_output_data_.system_level3_fault_code |= (uint32)SystemLevel3Fault::AEBstate;
                addFaultByCode("决策模块", "0x300901");
            } */

            /* 智驾计算单元磁盘可使用空间严重不足 */
            // {
            //     double disk_free = get_sysDiskFreePercent();
            //     if (disk_free > 0.0 && disk_free < DISK_FREE_LOW_THRESHOLD)
            //     {
            //         addFaultByCode("决策模块", "0x300805");
            //     }
            // }          

        }

        void Safety::CheckCansensorFaults()
        {

            /* 决策节点失联*/
            if (safety_input_data_.cansensor_st.decision_live_state)
            {
                addFaultByCode("底盘模块", "0x100101");
            }

            /* 规划节点失联*/
            if (safety_input_data_.cansensor_st.plan_live_state)
            {
                addFaultByCode("底盘模块", "0x100102");
            }

            /* 控制节点失联*/
            if (safety_input_data_.cansensor_st.control_live_state)
            {
                addFaultByCode("底盘模块", "0x100103");
            }

            // if (!IsAdcuNodeOnline(safety_input_data_.vehicle_base_info.live_count))
            // {
            //     addFaultByCode("底盘模块", "0x100104");
            // }

        }

        void Safety::CheckControlFaults()
        {
            /* 车辆卡住*/
            if (safety_input_data_.ctrl_data.is_stuck  && DriverMode::ManualWork != safety_input_data_.current_drive_mode )
            {
                safety_output_data_.is_agreed_exception = true;
                // safety_output_data_.system_level1_fault_code |= (uint64)SystemLevel1Fault::VehStuck;
                addFaultByCode("控制模块", "0x200308");
                /*判断车辆是否在卸载区域内(region_id==2)*/
                bool is_in_unload_area = false;
                for (const auto& action : safety_input_data_.dispatch_task.action_data)
                {
                    if (2 == action.region_id)
                    {
                        is_in_unload_area = true;
                        break;
                    }
                }
                /*判断车辆是否在装载区域内（基于GPS位置+loadArea.txt多边形）*/
                bool is_in_load_area = IsGpsInLoadArea();
                /*执行到排土点的任务(重载)且在卸载区域内车辆卡住，ACK反馈无法到达排土点*/
                if (1 == safety_input_data_.dispatch_task.load_status && is_in_unload_area)
                {
                    // LOG(info) << "车辆卡住,在卸载区域内执行到排土点任务，无法到达排土点，触发ACK！！";
                    // Cdecision_GCI::GetInstance()->PublishTruckAckMsg(ShareData::GetInstance()->PackTruckAckMsg(AckType::TASK, 0x100));
                    // TriggerAckAndSetFault(AckType::TASK,0x100,(uint32)SystemLevel1Fault::VehStuck);
                    TriggerAckAndSetFault(AckType::TASK,0x100);
                }
                /*执行到装载点的任务(空载)且在装载区域内车辆卡住，ACK反馈无法到达装载点*/
                else if (0 == safety_input_data_.dispatch_task.load_status && is_in_load_area)
                {
                    // LOG(info) << "车辆卡住,在装载区域内执行到装载点任务，无法到达装载点，触发ACK！！";
                    TriggerAckAndSetFault(AckType::TASK,0x200);
                }
                else
                {
                    LOG(info) << "车辆卡住,车辆无法到达终点，触发ACK！！";
                    // Cdecision_GCI::GetInstance()->PublishTruckAckMsg(ShareData::GetInstance()->PackTruckAckMsg(AckType::TASK, 0x10));
                    // TriggerAckAndSetFault(AckType::TASK,0x10,(uint32)SystemLevel1Fault::VehStuck);
                    TriggerAckAndSetFault(AckType::TASK,0x10);

                }
            }

            /* 超速*/
            if (1 == safety_input_data_.ctrl_data.exceeding_speed_limit && DriverMode::ManualWork != safety_input_data_.current_drive_mode )
            {
                // safety_output_data_.system_level2_fault_code |= (uint64)SystemLevel2Fault::ExceedSpeed;
                addFaultByCode("控制模块", "0x200307");

            }
            /* 规划速度是否异常*/
            if (safety_input_data_.ctrl_data.is_plan_vel_normal && DriverMode::ManualWork != safety_input_data_.current_drive_mode )
            {
                addFaultByCode("控制模块", "0x200306");
            }

            /* 规划话题无消息*/
            if (safety_input_data_.ctrl_data.plan_message_error && DriverMode::ManualWork != safety_input_data_.current_drive_mode)
            {
                addFaultByCode("控制模块", "0x200101");
            }  

            /* 车辆启动挂挡异常*/
            if (safety_input_data_.ctrl_data.start_shift_normal  && DriverMode::ManualWork != safety_input_data_.current_drive_mode )
            {
                addFaultByCode("控制模块", "0x200309");
            }
        }

        void Safety::CheckMqttFaults()
        {
            /* 调度服务器中断*/
            // if (!safety_input_data_.mqtt_data.connection)
            // {
            //     addFaultByCode("通信模块", "0x800101");
            // }
            /* 与调度系统握手失败*/
            // if (safety_input_data_.ack_reply && DriverMode::ManualWork != safety_input_data_.current_drive_mode )
            // {
            //     addFaultByCode("通信模块", "0x800102");
            // }
        }

        void Safety::CheckPlanFaults()
        {
            /* 规划故障*/
            if (1 == safety_input_data_.planInfo.primary_fault)
            {
                LOG(info) << "规划失败-流程错误，触发ACK！！";
                addFaultByCode("规划模块", "0x700201");

                // TriggerAckAndSetFault(AckType::TASK,0x04,(uint32)SystemLevel1Fault::PlanFailOfProcessError);
                TriggerAckAndSetFault(AckType::TASK,0x04);
            }
            if (2 == safety_input_data_.planInfo.primary_fault )
            {
                LOG(info) << "规划失败-起点不在栅格区域，触发ACK！！";
                addFaultByCode("规划模块", "0x700202");

                // TriggerAckAndSetFault(AckType::TASK,0x01,(uint32)SystemLevel1Fault::PlanFailOfStartPointTransborder);
                TriggerAckAndSetFault(AckType::TASK,0x01);
            }
            if (3 == safety_input_data_.planInfo.primary_fault )
            {
                LOG(info) << "规划失败-目标点不在栅格区域，触发ACK！！";
                addFaultByCode("规划模块", "0x700203");

                TriggerAckAndSetFault(AckType::TASK,0x02);
                // TriggerAckAndSetFault(AckType::TASK,0x02,(uint32)SystemLevel1Fault::PlanFailOfEndPointTransborder);

            }
            if (4 == safety_input_data_.planInfo.primary_fault )
            {
                LOG(info) << "位置发生移动不规划，规划起始点与当前点距离超过20cm，触发ACK！！";
                addFaultByCode("规划模块", "0x700402");

                // TriggerAckAndSetFault(AckType::TASK,0x20,(uint64)SystemLevel1Fault::PlanFailOfPositionMoved);
                TriggerAckAndSetFault(AckType::TASK,0x20);
            }
            if (5 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700204");
            }
            // if (6 == safety_input_data_.planInfo.primary_fault)
            // {
            //     addFaultByCode("规划模块", "0x700109");
            // }
            /* 文件格式不匹配*/
            if (7 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700101");
            }
            /* 文件路点数太少*/
            if (8 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700102");
            }
            /* 文件不存在*/
            if (9 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700103");
            }
            /* 相邻路段衔接位置较远*/
            if (10 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700104");
            }
            /*规划起点距离路段起点太远*/
            // if (11 == safety_input_data_.planInfo.primary_fault)
            // {
            //     addFaultByCode("规划模块", "0x700114");
            // }
            /*规划器接收车辆类型未知*/
            if (12 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700401");
            }
            /*规划器平滑失败*/
            if (13 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700310");
            }
            /*规划器生成轨迹类失败*/
            if (14 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700309");
            }
            /*规划器横向无解*/
            if (15 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700301");
            }
            /*规划器纵向无解*/
            if (16 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700302");
            }
            /* 启动横向误差大*/
            if (17 == safety_input_data_.planInfo.primary_fault )
            {
                LOG(info) << "启动横向误差大，触发ACK！！";
                addFaultByCode("规划模块", "0x700304");
                // TriggerAckAndSetFault(AckType::TASK,0x08,(uint64)SystemLevel1Fault::StartLateErrorLarge);
                TriggerAckAndSetFault(AckType::TASK,0x08);
            }
            /*起始航向偏差过大*/
            if (18 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700305");
            }
            
            /*车道偏移*/
            if (21 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700306");
            }
            /*行驶中横向误差大*/
            if (22 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700307");
            }
            /*绕障路径存在碰撞*/
            if (23 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700308");
            }
            // /*绕障速度过快*/
            // if (25 == safety_input_data_.planInfo.primary_fault)
            // {
            //     addFaultByCode("规划模块", "0x700126");
            // }
            /*规划器绕障空间不足*/
            if (24 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700303");
            }

            /*规划器绕障空间不足*/
            if (27 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700311");
            }

            /*实时停止点停车*/
            if (26 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700311");
            }

            /*泊车路径无效*/
            if (30 == safety_input_data_.planInfo.primary_fault)
            {
                addFaultByCode("规划模块", "0x700311");
            }

        }

        void Safety::CheckPerceptFaults()
        {
            const auto& fault = safety_input_data_.fault_status_data;

            /* 相机检测-未接收前向长焦相机数据 */
            if (0 == fault.cam_no_forward)
            {
                addFaultByCode("感知模块", "0x500101");
            }
            /* 相机检测-前向短焦相机被遮挡 */
            if (0 == fault.cam_forward_occlude)
            {
                addFaultByCode("感知模块", "0x500102");
            }

            /* 后向激光雷达-激光雷达没数据(前进场景)*/
            if (0 == fault.lidar_back_no_data)
            {
                addFaultByCode("感知模块", "0x500201");
            }
            /* 后向激光雷达-数据接收超时2s(前进场景) */
            if (0 == fault.lidar_back_timeout)
            {
                addFaultByCode("感知模块", "0x500202");
            }
            /* 前向激光雷达-激光雷达没数据 */
            if (0 == fault.lidar_forward_no_data)
            {
                addFaultByCode("感知模块", "0x500203");
            }
            /* [左侧|右侧]激光雷达-激光雷达没数据 */
            if (0 == fault.lidar_lr_no_data)
            {
                addFaultByCode("感知模块", "0x500204");
            }
            /* [前向|后向|左侧|右侧]激光雷达外参异常 */
            if (0 == fault.lidar_ext_err)
            {
                addFaultByCode("感知模块", "0x500205");
            }
            /* [前向|后向|左侧|右侧]激光雷达灰尘遮挡 */
            if (0 == fault.lidar_dust_occlude)
            {
                addFaultByCode("感知模块", "0x500206");
            }
            /* [前向|后向|左侧|右侧]激光雷达时间差过大*/
            if (0 == fault.lidar_time_diff_large)
            {
                addFaultByCode("感知模块", "0x500207");
            }
            /* [前向|后向|左侧|右侧]激光雷达时间异常 */
            if (0 == fault.lidar_time_abnormal)
            {
                addFaultByCode("感知模块", "0x500208");
            }
            /* 激光检测节点-车辆前方出现大量激光雷达噪点 */
            if (0 == fault.lidar_noise_front)
            {
                addFaultByCode("感知模块", "0x500209");
            }
            /* 激光检测节点-车辆后方出现大量激光雷达噪点 */
            if (0 == fault.lidar_noise_back)
            {
                addFaultByCode("感知模块", "0x500210");
            }

            /* 前毫米波雷达-未接收到雷达数据 */
            if (0 == fault.mmw_forward_no_data)
            {
                addFaultByCode("感知模块", "0x500301");
            }

            /* 融合定位节点-融合定位结果标准差超过较大阈值 */
            if (0 == fault.loc_std_exceed)
            {
                addFaultByCode("感知模块", "0x500401");
            }

            /* 感知融合-未接收相机检测数据 */
            if (0 == fault.fusion_no_cam)
            {
                addFaultByCode("感知模块", "0x500501");
            }
            /* 感知融合-未接收后向毫米波数据 */
            if (0 == fault.fusion_no_mmw_back)
            {
                addFaultByCode("感知模块", "0x500502");
            }
            /* 感知融合-未接收激光检测模块数据 */
            if (0 == fault.fusion_no_lidar_det)
            {
                addFaultByCode("感知模块", "0x500503");
            }
            /* 感知融合-未接收到组合导航数据 */
            if (0 == fault.fusion_no_ins)
            {
                addFaultByCode("感知模块", "0x500504");
            }
            /* 感知融合-未接收前向毫米波数据 */
            if (0 == fault.fusion_no_mmw_forward)
            {
                addFaultByCode("感知模块", "0x500505");
            }
            /* 感知融合-前向相机与激光雷达联合标定参数异常 */
            if (0 == fault.fusion_cam_lidar_fwd_calib_err)
            {
                addFaultByCode("感知模块", "0x500506");
            }
            /* 感知融合-后向相机与激光雷达联合标定参数异常 */
            if (0 == fault.fusion_cam_lidar_bwd_calib_err)
            {
                addFaultByCode("感知模块", "0x500507");
            }
            /* 感知融合-未接收到点云3D检测模块数据 */
            if (0 == fault.fusion_no_cloud3d_det)
            {
                addFaultByCode("感知模块", "0x500508");
            }

            /* OBU节点-OBU心跳异常 */
            if (0 == fault.obu_heart_err)
            {
                addFaultByCode("感知模块", "0x500601");
            }
        }

        void Safety::CheckVehicleFaults()
        {
            /* 车辆1级故障*/
            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_TCU == 1)
            {
                addFaultByCode("整车模块", "0x400101");
            }
            
            if (safety_input_data_.vehicle_base_info.ADCU_FaultLvl_EBS == 1)
            {
                addFaultByCode("整车模块", "0x400102");
            }
            
            if (safety_input_data_.vehicle_base_info.ADCU_FaultLvl_EPB == 1)
            {
                addFaultByCode("整车模块", "0x400103");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultLvl_Rtd == 1)
            {
                addFaultByCode("整车模块", "0x400104");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultLvl_EHI == 1)
            {
                addFaultByCode("整车模块", "0x400105");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultLvl == 1)
            {
                addFaultByCode("整车模块", "0x400106");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_BMS == 1)
            {
                addFaultByCode("整车模块", "0x400107");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_IMMot == 1)
            {
                addFaultByCode("整车模块", "0x400108");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_TMMot == 1)
            {
                addFaultByCode("整车模块", "0x400109");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_HCU == 1)
            {
                addFaultByCode("整车模块", "0x400110");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_CCU == 1)
            {
                addFaultByCode("整车模块", "0x400111");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_Eng == 1)
            {
                addFaultByCode("整车模块", "0x400112");
            }

            if (safety_input_data_.vehicle_base_info.THCU_VehFaultSta == 1)
            {
                addFaultByCode("整车模块", "0x400113");
            }

            if (safety_input_data_.vehicle_base_info.TPMS_TireSensorVoltFault == 1)
            {
                addFaultByCode("整车模块", "0x400114");
            }

            if (safety_input_data_.vehicle_base_info.TPMS_TireSensorVoltFault == 2)
            {
                addFaultByCode("整车模块", "0x400115");
            }

            if (safety_input_data_.vehicle_base_info.TPMS_TireSta == 1)
            {
                addFaultByCode("整车模块", "0x400116");
            }

            if (safety_input_data_.vehicle_base_info.TPMS_TireSta == 2)
            {
                addFaultByCode("整车模块", "0x400117");
            }

            if (safety_input_data_.vehicle_base_info.TPMS_TireSensorSta == 2)
            {
                addFaultByCode("整车模块", "0x400118");
            }

            if (safety_input_data_.vehicle_base_info.TPMS_TirePressWarn == 1)
            {
                addFaultByCode("整车模块", "0x400119");
            }

            if (safety_input_data_.vehicle_base_info.TPMS_TirePressWarn == 2)
            {
                addFaultByCode("整车模块", "0x400120");
            }

            if (safety_input_data_.vehicle_base_info.TPMS_TirePressWarn == 3)
            {
                addFaultByCode("整车模块", "0x400121");
            }

            if (safety_input_data_.vehicle_base_info.TPMS_TirePressWarn == 6)
            {
                addFaultByCode("整车模块", "0x400122");
            }

            if (safety_input_data_.vehicle_base_info.TPMS_TireTempWarn == 1)
            {
                addFaultByCode("整车模块", "0x400123");
            }

            if (safety_input_data_.vehicle_base_info.TPMS_TireTempWarn == 6)
            {
                addFaultByCode("整车模块", "0x400124");
            }

            if (safety_input_data_.vehicle_base_info.TPMS_TireProofSta == 3)
            {
                addFaultByCode("整车模块", "0x400125");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 23)
            {
                addFaultByCode("整车模块", "0x400126");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 2)
            {
                addFaultByCode("整车模块", "0x400127");
            }
            
            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 35)
            {
                addFaultByCode("整车模块", "0x400128");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 10)
            {
                addFaultByCode("整车模块", "0x400129");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 24)
            {
                addFaultByCode("整车模块", "0x400130");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 25)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 51)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 52)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 53)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 54)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 57)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 58)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 59)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 61)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 62)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 32)
            {
                addFaultByCode("整车模块", "0x400101");
            }
            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 60)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 30)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 37)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 55)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 56)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 64)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 65)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 69)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            /* 车辆2级故障*/
            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_TCU == 2)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultLvl_EBS == 2)
            {
                addFaultByCode("整车模块", "0x400101");
            }
            
            if (safety_input_data_.vehicle_base_info.ADCU_FaultLvl_EPB == 2)
            {
                addFaultByCode("整车模块", "0x400101");
            }
            if (safety_input_data_.vehicle_base_info.ADCU_FaultLvl_Rtd == 2)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultLvl_EHI == 2)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultLvl == 2)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_BMS == 2)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_IMMot == 2)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_TMMot == 2)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_HCU == 2)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_CCU == 2)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_Eng == 2)
            {
                addFaultByCode("整车模块", "0x400101");
            }  
            
            if (safety_input_data_.vehicle_base_info.THCU_VehFaultSta == 2)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.IC_BrkPressLowWarn == 1)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 22)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 1)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 3)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 4)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 5)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 6)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 7)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 8)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 11)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 26)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 27)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 28)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 29)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 31)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 65)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 33)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 34)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 38)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 66)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 67)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.ADCU_FaultCode == 68)
            {
                addFaultByCode("整车模块", "0x400101");
            }
          
            /* 车辆3级故障*/
            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_TCU == 3)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_BMS == 3)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_IMMot == 3)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_TMMot == 3)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_HCU == 3)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_CCU == 3)
            {
                addFaultByCode("整车模块", "0x400101");
            }

            if (safety_input_data_.vehicle_base_info.THCU_FaultLvl_Eng == 3)
            {
                addFaultByCode("整车模块", "0x400101");
            }    

            if (safety_input_data_.vehicle_base_info.THCU_VehFaultSta == 3)
            {
                addFaultByCode("整车模块", "0x400101");
            }
           
        }

        bool Safety::CheckContinuousExceedSpeedFault()
        {
            static uint16 exceed_speed_cnt = 0;
            static bool exceed_speed_flag = false;

            const bool is_exceed_speed = ((1 == safety_input_data_.ctrl_data.exceeding_speed_limit)
                && DriverMode::ManualWork != safety_input_data_.current_drive_mode);
            if (!is_exceed_speed)
            {
                exceed_speed_cnt = 0;
                exceed_speed_flag = false;
            }
            else
            {
                exceed_speed_cnt++;
                if (exceed_speed_cnt > EXCEED_SPEED_THRESHOLD_CNT)
                {
                    exceed_speed_cnt = EXCEED_SPEED_THRESHOLD_CNT + 1;
                    exceed_speed_flag = true;
                }
            }

            return exceed_speed_flag;
        }

        // ====================== 通用心跳模板 ======================
        template<typename T>
        bool Safety::CheckNodeAliveTemplate(T curr, T& last, uint32& cnt, uint32 thresh, const std::string& nodeName)
        {
            if (curr == 0 || curr == last)
            {
                cnt++;
                if (cnt > thresh)
                {
                    cnt = static_cast<uint16>(thresh);
                    last = curr;
                    // ROS_WARN("[心跳告警]%s 节点连续丢失心跳，判定离线", nodeName.c_str());
                    return false;
                }
            }
            else
            {
                cnt = 0;
            }
            last = curr;
            return true;
        }

        bool Safety::IsGuiNodeOnline(const uint32 life_count)
        {
            static uint32 last = 0;
            static uint32 cnt = 0;
            return CheckNodeAliveTemplate(life_count, last, cnt, safety_input_data_.HeartCkcTimes, "GUI节点");
        }
        bool Safety::IsGridNodeOnline(const uint32 life_count)
        {
            static uint32 last = 0;
            static uint32 cnt = 0;
            return CheckNodeAliveTemplate(life_count, last, cnt, GRID_HEARTBEAT_MULTIPLE * safety_input_data_.HeartCkcTimes, "Grid规划节点");
        }
        bool Safety::IsMqttNodeOnline(const uint32 life_count)
        {
            static uint32 last = 0;
            static uint32 cnt = 0;
            return CheckNodeAliveTemplate(life_count, last, cnt, safety_input_data_.HeartCkcTimes, "MQTT通讯节点");
        }
        bool Safety::IsAdcuNodeOnline(const uint32 life_count)
        {
            static uint32 last = 0;
            static uint32 cnt = 0;
            return CheckNodeAliveTemplate(life_count, last, cnt, safety_input_data_.HeartCkcTimes, "ADCU车辆节点");
        }
        bool Safety::IsCansensorNodeOnline(const uint32 life_count)
        {
            static uint32 last = 0;
            static uint32 cnt = 0;
            return CheckNodeAliveTemplate(life_count, last, cnt, safety_input_data_.HeartCkcTimes, "CAN传感器节点");
        }
        bool Safety::IsCostmapNodeOnline(const uint32 life_count)
        {
            static uint32 last = 0;
            static uint32 cnt = 0;
            return CheckNodeAliveTemplate(life_count, last, cnt, safety_input_data_.HeartCkcTimes, "代价地图节点");
        }
        bool Safety::IsBehaviorNodeOnline(const uint32 life_count)
        {
            static uint32 last = 0;
            static uint32 cnt = 0;
            return CheckNodeAliveTemplate(life_count, last, cnt, safety_input_data_.HeartCkcTimes, "行为规划节点");
        }
        bool Safety::IsPerceptNodeOnline(const uint32 life_count)
        {
            static uint32 last = 0;
            static uint32 cnt = 0;
            return CheckNodeAliveTemplate(life_count, last, cnt, safety_input_data_.HeartCkcTimes, "感知节点");
        }
        bool Safety::IsSafeNodeOnline(const uint32 life_count)
        {
            static uint32 last = 0;
            static uint32 cnt = 0;
            return CheckNodeAliveTemplate(life_count, last, cnt, safety_input_data_.HeartCkcTimes, "安全检测节点");
        }
        bool Safety::IsGpsNodeOnline(const uint32 life_count)
        {
            static uint32 last = 0;
            static uint32 cnt = 0;
            return CheckNodeAliveTemplate(life_count, last, cnt, safety_input_data_.HeartCkcTimes, "GPS定位节点");
        }

        bool Safety::IsGpsInitSt()
        {
            static uint8 cnt = 0;
            if (0 == safety_input_data_.gps_info.Status)
            {
                cnt++;
                if (cnt > safety_input_data_.HeartCkcTimes)
                {
                    cnt = static_cast<uint8>(safety_input_data_.HeartCkcTimes);
                    return true;
                }
            }
            else cnt = 0;
            return false;
        }
        bool Safety::IsGpsCombineMode()
        {
            static uint8 cnt = 0;
            uint32 mod = safety_input_data_.gps_info.Status % 10;
            if (1 == mod || 3 == mod)
            {
                cnt++;
                if (cnt > safety_input_data_.HeartCkcTimes)
                {
                    cnt = static_cast<uint8>(safety_input_data_.HeartCkcTimes);
                    return false;
                }
            }
            else cnt = 0;
            return true;
        }
        bool Safety::IsGpsStableSolution()
        {
            static uint8 cnt = 0;
            uint32 stat = safety_input_data_.gps_info.Status;
            uint32 mod = stat % 10;
            if (42 != stat && 2 == mod)
            {
                cnt++;
                if (cnt > safety_input_data_.HeartCkcTimes)
                {
                    cnt = static_cast<uint8>(safety_input_data_.HeartCkcTimes);
                    return false;
                }
            }
            else cnt = 0;
            return true;
        }
        bool Safety::IsSpeedNormal(float64 gps_speed, float64 v_speed)
        {
            static uint8 cnt = 0;
            if (ActionState::AUTOMATIC_DRIVING == safety_input_data_.current_action_state)
            {
                float64 diff = fabs(3.6 * gps_speed - v_speed);
                if (diff > safety_input_data_.SpeedThreshold)
                {
                    cnt++;
                    if (cnt > safety_input_data_.HeartCkcTimes)
                    {
                        cnt = static_cast<uint8>(safety_input_data_.HeartCkcTimes);
                        return false;
                    }
                }
                else cnt = 0;
            }
            return true;
        }
        float32 Safety::GetDecLimit()
        {
            Paras para;
            ShareData::GetInstance()->GetInputData(para);
            static float32 dec = 0.0f;
            if (safety_output_data_.is_emerg_fault)
                dec = para.controller.EmergStopDec;
            else if (safety_output_data_.is_general_fault)
                dec = para.controller.SafeStopDec;
            return dec;
        }
        float32 Safety::GetAccLimit()
        {
            Paras para;
            ShareData::GetInstance()->GetInputData(para);
            static float32 acc = 0.0f;
            if (safety_output_data_.is_vehicle_motionless && safety_input_data_.ui_ctrl_cmd.trace_traj_cmd)
                acc = para.controller.StartAcc;
            return acc;
        }

        // ====================== 通用防抖模板 ======================
        template<typename T>
        T Safety::GeneralDebounce(T raw, T& stable, uint16& cnt, uint32 thresh, const std::string& tag)
        {
            if (raw != stable)
            {
                cnt++;
                if (cnt >= thresh)
                {
                    cnt = 0;
                    stable = raw;
                    ROS_DEBUG("[防抖更新]%s 状态稳定更新", tag.c_str());
                }
            }
            else
            {
                cnt = 0;
            }
            return stable;
        }

        uint16 Safety::DebounceProc1(uint16 rawData)
        {
            static uint16 stable = 0;
            static uint16 cnt = 0;
            Paras para;
            ShareData::GetInstance()->GetInputData(para);
            return GeneralDebounce(rawData, stable, cnt, para.threshold.DebounceTimes, "驱动模式");
        }
        uint16 Safety::DebounceProc2(uint16 rawData)
        {
            static uint16 stable = 0;
            static uint16 cnt = 0;
            Paras para;
            ShareData::GetInstance()->GetInputData(para);
            return GeneralDebounce(rawData, stable, cnt, para.threshold.DebounceTimes, "备用状态");
        }
        uint16 Safety::DebounceProc3(uint16 rawData)
        {
            static uint16 stable = 0;
            static uint16 cnt = 0;
            Paras para;
            ShareData::GetInstance()->GetInputData(para);
            return GeneralDebounce(rawData, stable, cnt, para.threshold.DebounceTimes, "EHI操作");
        }

        // bool Safety::RoadSqeChk()
        // {
        //     bool ret = false;
        //     int road_lane = 0;
        //     dispatch_task_mtx.lock();
        //     auto& task = safety_input_data_.dispatch_task;
        //     if ((1 == task.action_number) && (2 == task.action_data[0].type))
        //     {
        //         road_lane = GetLane(task.action_data[0].road_code[0]);
        //         for (int i = 1; i < task.action_number; i++)
        //         {
        //             if (road_lane == GetLane(task.action_data[i].road_code[i]) && -1 != road_lane)
        //             {
        //                 dispatch_task_mtx.unlock();
        //                 return true;
        //             }
        //         }
        //     }
        //     if (2 == task.action_number)
        //     {
        //         if (2 == task.action_data[0].type)
        //         {
        //             road_lane = GetLane(task.action_data[0].road_code[0]);
        //             for (int j = 1; j < task.action_data[0].road_number; j++)
        //             {
        //                 if (road_lane == GetLane(task.action_data[j].road_code[j]) && -1 != road_lane)
        //                 {
        //                     dispatch_task_mtx.unlock();
        //                     return true;
        //                 }
        //             }
        //         }
        //         if (2 == task.action_data[1].type)
        //         {
        //             road_lane = GetLane(task.action_data[1].road_code[0]);
        //             for (int k = 1; k < task.action_data[1].road_number; k++)
        //             {
        //                 if (road_lane == GetLane(task.action_data[k].road_code[k]) && -1 != road_lane)
        //                 {
        //                     dispatch_task_mtx.unlock();
        //                     return true;
        //                 }
        //             }
        //         }
        //     }
        //     dispatch_task_mtx.unlock();
        //     return ret;
        // }
        int Safety::GetLane(const std::string &str)
        {
            std::istringstream iss(str);
            int lane, dir;
            char split;
            iss >> lane >> split >> dir;
            return iss ? lane : -1;
        }
        bool Safety::TaskStateChk()
        {
            dispatch_task_mtx.lock();
            bool res = (safety_input_data_.dispatch_task.task_id != safety_input_data_.planInfo.task_id)
                && PlanTaskState::TASK_NOT_START != (PlanTaskState)safety_input_data_.planInfo.task_status
                && PlanTaskState::TASK_FINISH != (PlanTaskState)safety_input_data_.planInfo.task_status;
            dispatch_task_mtx.unlock();
            return res;
        }
        bool Safety::IsTrajEnd()
        {
            uint8 task_status = 0;
            std::string disp_task_str, plan_task_str;
            dispatch_task_mtx.lock();
            task_status = safety_input_data_.planInfo.task_status;
            disp_task_str = safety_input_data_.dispatch_task.task_id;
            plan_task_str = safety_input_data_.planInfo.task_id;
            dispatch_task_mtx.unlock();
        
            uint64 disp_taskid = SafeStrToUll(disp_task_str);
            uint64 plan_taskid = SafeStrToUll(plan_task_str);
        
            bool cond1 = (3 == task_status) && (disp_taskid == plan_taskid);
            bool cond2 = (3 == task_status) && (DriverMode::LocalAutomation == safety_input_data_.current_drive_mode);
            return cond1 || cond2;
        }
        
        
        bool Safety::IsVehMotionless() const
        {
            float spd_gps = 3.6f * safety_input_data_.gps_info.vel;
            float spd_veh = safety_input_data_.vehicle_base_info.ActualSpeed;
            return (spd_gps < maxMotionlessSpeed) && (spd_veh < maxMotionlessSpeed);
        }

        bool Safety::IsGpsInLoadArea()
        {
            static std::vector<Point2D> load_area_polygon;
            static bool load_attempted = false;
            if (!load_attempted)
            {
                load_attempted = true;
                std::string area_path = std::string(get_current_dir_name()) + "/traj_files/loadArea.txt";
                load_area_polygon = LoadPolygonFromFile(area_path);
            }

            if (load_area_polygon.size() < 3)
            {
                /* 加载失败或顶点数不足，安全降级返回 false */
                return false;
            }

            return IsPointInPolygon(safety_input_data_.gps_info.e,
                                    safety_input_data_.gps_info.n,
                                    load_area_polygon);
        }

        void Safety::memoryRecycleWorker()
        {
            ros::Rate recycleRate(1);
            while (ros::ok() && thread_running_.load())
            {
                std::vector<ModuleFaults> tempCopy;
                {
                    std::lock_guard<std::mutex> lock(cache_mutex_);
                    tempCopy = moduleFaultList;
                }
                std::vector<size_t> eraseIdx;
                for (size_t i = 0; i < tempCopy.size(); ++i)
                {
                    if (tempCopy[i].faults.empty())
                        eraseIdx.push_back(i);
                }
                if (!eraseIdx.empty())
                {
                    std::lock_guard<std::mutex> lock(cache_mutex_);
                    for (auto it = eraseIdx.rbegin(); it != eraseIdx.rend(); ++it)
                    {
                        moduleFaultList.erase(moduleFaultList.begin() + (*it));
                    }
                }
                recycleRate.sleep();
            }
        }
        void Safety::publishBatch(const std::vector<ModuleFaults>& tempList)
        {
            decision::BatchFault batch_msg;
            for (const auto& mod : tempList)
            {
                for (const auto& fault : mod.faults)
                {
                    decision::SingleFault single;
                    single.moduleName = mod.moduleName;
                    single.faultLevel = fault.faultLevel;
                    single.faultCode  = fault.faultCode;
                    single.faultName  = unicodeToUtf8(fault.faultName);
                    single.faultTime  = rosTimeToString(fault.faultTime);
                    single.faultDesc  = unicodeToUtf8(fault.faultDesc);
                    batch_msg.fault_list.push_back(single);
                }
            }
            if (!batch_msg.fault_list.empty())
            {
                batch_pub_.publish(batch_msg);
                // ROS_INFO("[周期汇总发送] 本周期故障总数：%zu，单条批量消息已发布", batch_msg.fault_list.size());
            }
            else
            {
                // ROS_INFO("[周期汇总发送] 本周期无故障，跳过发布");
            }
        }
        bool Safety::reloadConfigCb(std_srvs::Empty::Request& req, std_srvs::Empty::Response& res)
        {
            ROS_INFO("======== 收到配置热重载请求 ========");
            std::lock_guard<std::mutex> lock(g_config_mutex);
            g_fault_config.clear();
            if (!loadHierarchyConfig())
            {
                ROS_ERROR("热重载失败，沿用旧配置");
                return false;
            }
            ROS_INFO("配置热重载成功，当前故障码总数: %zu", g_fault_config.size());
            return true;
        }
        
        Safety::Safety() : nh_()
        {
            ROS_INFO("[1] 进入节点构造函数");
            batch_pub_ = nh_.advertise<decision::BatchFault>("fault_upload_topic", 100);
            ROS_INFO("[2] 汇总话题 /fault_upload_topic 注册完成");
            reload_srv_ = nh_.advertiseService("reload_fault_config", &Safety::reloadConfigCb, this);
            ROS_INFO("[3] 热重载服务注册完成");
            loadHierarchyConfig();
            ROS_INFO("==== 故障上报节点初始化完成 ====");
        }
        Safety::~Safety()
        {
            thread_running_.store(false);
            if (recycle_thread_.joinable())
                recycle_thread_.join();
            ROS_INFO("节点析构，清理线程已退出");
        }
        void Safety::addFaultByCode(const std::string& moduleName, const std::string& faultCode)
        {
            FaultLevel level;
            std::string name;
            std::string desc;
            if (!getFaultConfig(faultCode, level, name, desc))
                return;

            uint64 codeUint = SafeStrToUll(faultCode);
            switch (level)
            {
            case LE_WARN:
                safety_output_data_.system_level1_fault_code |= codeUint;
                break;
            case LE_GENERAL:
                safety_output_data_.is_general_fault = true;
                safety_output_data_.system_level2_fault_code |= (uint32)codeUint;
                break;
            case LE_ERROR:
                safety_output_data_.is_emerg_fault = true;
                safety_output_data_.system_level3_fault_code |= (uint32)codeUint;
                break;
            default:
                break;
            }

            std::lock_guard<std::mutex> lock(cache_mutex_);
            FaultInfo newFault;
            newFault.faultCode = faultCode;
            newFault.faultLevel = level;
            newFault.faultName = name;
            newFault.faultDesc = desc;
            newFault.faultTime = ros::Time::now();
            newFault.moduleName = moduleName;
            auto iter = std::find_if(this->moduleFaultList.begin(), this->moduleFaultList.end(),
                [&moduleName](const ModuleFaults& m) { return m.moduleName == moduleName; });
            if (iter != this->moduleFaultList.end())
            {
                bool exist = false;
                for (const auto& f : iter->faults)
                {
                    if (f.faultCode == faultCode)
                    {
                        exist = true;
                        break;
                    }
                }
                if (exist)
                    return;
                iter->faults.push_back(newFault);
                std::sort(iter->faults.begin(), iter->faults.end(),
                    [](const FaultInfo& a, const FaultInfo& b) {
                        return a.faultLevel < b.faultLevel;
                    });
            }
            else
            {
                ModuleFaults newModule;
                newModule.moduleName = moduleName;
                newModule.faults.push_back(newFault);
                this->moduleFaultList.push_back(newModule);
            }
            //ROS_INFO("[周期缓存] module:%s code:%s", moduleName.c_str(), faultCode.c_str());
        }

        
        void Safety::PersistFaultListToShareData()
        {
            ShareData* pShare = ShareData::GetInstance();
            if (nullptr == pShare)
            {
                return;
            }

            std::vector<ModuleFaults> tempList;
            {
                std::lock_guard<std::mutex> lock(cache_mutex_);
                tempList = this->moduleFaultList;
            }

            std::vector<LogFaultItem> logFaultList;
            for (const auto& mod : tempList)
            {
                for (const auto& fault : mod.faults)
                {
                    LogFaultItem item;
                    item.moduleName = mod.moduleName;
                    item.faultCode = fault.faultCode;
                    item.faultName = fault.faultName;
                    item.faultDesc = fault.faultDesc;
                    item.faultTime = rosTimeToString(fault.faultTime);
                    item.faultLevel = (uint8)fault.faultLevel;
                    logFaultList.push_back(item);
                }
            }
            pShare->SetCurrentFaultList(logFaultList);
        }

        void Safety::uploadAllFaults()
        {
            std::vector<ModuleFaults> tempList;
            auto t1 = ros::Time::now();
            {
                std::lock_guard<std::mutex> lock(cache_mutex_);
                tempList = this->moduleFaultList;
            }
            auto t2 = ros::Time::now();
            // ROS_INFO("释放缓存锁，等待时长：%.2f ms", (t2 - t1).toSec() * 1000);
            publishBatch(tempList);
            // ROS_INFO("准备上锁清空缓存");
            auto t3 = ros::Time::now();
            {
                std::lock_guard<std::mutex> lock(cache_mutex_);
                for (auto& module : this->moduleFaultList)
                    module.faults.clear();
            }
            auto t4 = ros::Time::now();
            // ROS_INFO("清空缓存锁释放，等待时长：%.2f ms", (t4 - t3).toSec() * 1000);
        }

        void Safety::startRecycleThread()
        {
            thread_running_.store(true);
            recycle_thread_ = std::thread(&Safety::memoryRecycleWorker, this);
        }

         bool Safety::IsCtrlCmdOnline(const uint32 life_count)
        {
            static uint32 m_currt_ctrlcmdlife_count = 0;
            static uint32 m_last_ctrlcmdlife_count = 0;
            static uint32 m_ctrlcmdstop_count = 0;

            m_currt_ctrlcmdlife_count = life_count;

            if ((m_currt_ctrlcmdlife_count == m_last_ctrlcmdlife_count) || (0 == m_currt_ctrlcmdlife_count))
            {
                m_ctrlcmdstop_count++;
                /*连续HeartCkcTimes个周期，生命信号没有变化，判定控制指令超时*/
                if (m_ctrlcmdstop_count > safety_input_data_.HeartCkcTimes)
                {
                    m_ctrlcmdstop_count = safety_input_data_.HeartCkcTimes;
                    m_last_ctrlcmdlife_count = m_currt_ctrlcmdlife_count;
                    return false;
                }
                else
                {
                    m_last_ctrlcmdlife_count = m_currt_ctrlcmdlife_count;
                    return true;
                }
            }
            else
            {
                m_ctrlcmdstop_count = 0;
                m_last_ctrlcmdlife_count = m_currt_ctrlcmdlife_count;
                return true;
            }
        }

        int Safety::CheckWallSafety(const uint8 type, const float value)
        {
            if (value <= 0.0f)
            {
                return 0;  // 无效数据，直接返回正常
            }
            /* ZTI18HEV 车型固定参数 */
            const float TIRE_DIAMETER = 1.51f;           // 轮胎直径（m），按505/95R29计算
            const float TIRE_WIDTH = 0.44f;              // 后轮宽度（m）
            const float WALL_HEIGHT_STANDARD = TIRE_DIAMETER * 0.4f;  // 0.68m（胎径的2/5）
            const float GAP_WIDTH_STANDARD = TIRE_WIDTH * 0.5f;       // 0.2525m（0.5后轮宽度）
            const float SLOPE_MIN = 3.0f;                 // 反坡最小坡度（%）
            const float SLOPE_MAX = 5.0f;                 // 反坡最大坡度（%）
            
            switch (type)
            {
                case 0:  
                {
                    if (value < WALL_HEIGHT_STANDARD)
                    {
                        return 1;  
                    }
                    break;
                }
                
                case 1:  
                {
                    if (value < SLOPE_MIN)
                    {
                        return 2;  
                    }
                    else if (value > SLOPE_MAX)
                    {
                        return 3; 
                    }
                    break;
                }
                
                case 2:  
                {
                    if (value > GAP_WIDTH_STANDARD)
                    {
                        return 4;  
                    }
                    break;
                }
                default:
                    break;
            }
            
            return 0; 
        }



        int Safety::CheckBrakeFaultType()
        {
            int8 xbr_system_sta = safety_input_data_.vehicle_base_info.ADCU_EBS_XBRSystemSta;
            int8 ebs_fault_lvl = safety_input_data_.vehicle_base_info.ADCU_FaultLvl_EBS;
            float64 ebs_front_axle_left_brk_press = safety_input_data_.vehicle_base_info.EBS_FrontAxleLeft_BrkPress;
            float64 ebs_front_axle_right_brk_press = safety_input_data_.vehicle_base_info.EBS_FrontAxleRight_BrkPress;
            float64 ebs_rear_axle1_left_brk_press = safety_input_data_.vehicle_base_info.EBS_RearAxle1Left_BrkPress;
            float64 ebs_rear_axle1_right_brk_press = safety_input_data_.vehicle_base_info.EBS_RearAxle1Right_BrkPress;
            float64 ebs_rear_axle2_left_brk_press = safety_input_data_.vehicle_base_info.EBS_RearAxle2Left_BrkPress;
            float64 ebs_rear_axle2_right_brk_press = safety_input_data_.vehicle_base_info.EBS_RearAxle2Right_BrkPress;
            int8 abs_actv = safety_input_data_.vehicle_base_info.ADCU_EBS_ABS_Actv;
            int8 lcc_brk_lamp_sta = safety_input_data_.vehicle_base_info.LCC_BrkLampSta;
            int8 lcc_redun_brk_sta = safety_input_data_.vehicle_base_info.LCC_RedunBrkSta;
            float64 brake_decel_cmd = safety_input_data_.tracking_ctrl.Dec;
            float64 vehicle_speed = safety_input_data_.tracking_ctrl.cur_vel;
            static uint8 m_brake_fail_count = 0;       // 制动失效计数器
            static uint8 m_brake_severe_count = 0;     // 严重衰退计数器
            static uint8 m_brake_mild_count = 0;       // 轻微弱化计数器
            static uint8 m_brake_limited_count = 0;    // 限速行驶计数器
            const float32 PRESSURE_NORMAL = 500.0f;    // 正常制动压力（kPa）
            const float32 PRESSURE_LOW = 200.0f;       // 压力过低阈值（kPa）
            const float32 PRESSURE_WEAK = 350.0f;      // 压力不足阈值（kPa）
            float32 actual_decel = static_cast<float32>(fabs(safety_input_data_.vehicle_base_info.ACC_AccsrAxisX));
            // 1.2 计算各桥制动压力
            float max_brake_press = std::max({ebs_front_axle_left_brk_press, ebs_front_axle_right_brk_press,
                ebs_rear_axle1_left_brk_press, ebs_rear_axle1_right_brk_press,
                ebs_rear_axle2_left_brk_press, ebs_rear_axle2_right_brk_press});
            bool is_brake_request = (brake_decel_cmd > 0.1f);          // 是否有制动请求
            bool is_moving = (vehicle_speed > 0.5f);                   // 是否在行驶
            bool is_pressure_built = (max_brake_press > PRESSURE_LOW); // 压力是否建立
            bool is_pressure_normal = (max_brake_press > PRESSURE_NORMAL);
            bool is_brake_responding = (actual_decel > 0.1f);          // 是否有实际减速度
            bool is_abs_actv = (abs_actv == 1);                        // ABS是否激活
            bool is_brk_lamp_on = (lcc_brk_lamp_sta == 1);             // 制动灯是否亮
            bool is_redun_brk_on = (lcc_redun_brk_sta == 1);           // 冗余制动是否开启

            float dec_error_ratio = 0.0f;
            if (brake_decel_cmd > 0.1f)
            {
                dec_error_ratio = actual_decel / brake_decel_cmd;  // 实际/期望
            }

            /* ================================================================
            * 检测1：行车制动失效（二级故障）
            * 条件：有制动请求 + 行驶中 + （XBR不接受请求 或 EBS二级故障 
            *       或 冗余制动已开启 或 压力无法建立 或 制动灯不亮且无减速度）
            * ================================================================ */
            bool is_brake_failure = false;

            if (is_brake_request && is_moving)
            {
                // XBR系统不接受外部制动请求
                if (xbr_system_sta == 2)
                {
                    is_brake_failure = true;
                }
                // EBS二级故障（严重）
                else if (ebs_fault_lvl == 2)
                {
                    is_brake_failure = true;
                }
                // 冗余制动已开启（说明主制动已失效）
                else if (is_redun_brk_on)
                {
                    is_brake_failure = true;
                }
                // 制动灯不亮 + 无实际减速度（制动系统未响应）
                else if (!is_brk_lamp_on && !is_brake_responding)
                {
                    is_brake_failure = true;
                }
                // 压力无法建立 + 无实际减速度
                else if (!is_pressure_built && !is_brake_responding)
                {
                    is_brake_failure = true;
                }
                // ABS未激活 + 无实际减速度（明显失效）
                else if (!is_abs_actv && !is_brake_responding && actual_decel < 0.05f)
                {
                    is_brake_failure = true;
                }
            }

            if (is_brake_failure)
            {
                m_brake_fail_count++;
                if (m_brake_fail_count > safety_input_data_.HeartCkcTimes)
                {
                    m_brake_fail_count = safety_input_data_.HeartCkcTimes;
                    return 1;  // 行车制动失效
                }
            }
            else
            {
                if (m_brake_fail_count < safety_input_data_.HeartCkcTimes)
                {
                    m_brake_fail_count = 0;
                }
            }

            /* ================================================================
            * 检测2：制动性能衰退（严重）（二级故障）
            * 条件：有制动请求 + 压力不足 + 实际减速度严重低于期望（< 30%）
            * ================================================================ */
            bool is_brake_severe = false;

            if (is_brake_request && is_moving && !is_brake_failure)
            {
                // 压力已建立但不足（<500kPa）
                bool is_pressure_insufficient = (max_brake_press > PRESSURE_LOW &&  max_brake_press < PRESSURE_NORMAL);

                
                // 实际减速度 < 期望减速度 × 30%（严重偏差）
                bool is_decel_severe = (dec_error_ratio < 0.3f && actual_decel > 0.05f);

                // EBS一级故障也可能导致性能严重下降
                bool is_ebs_level1 = (ebs_fault_lvl == 1);

                if ((is_pressure_insufficient && is_decel_severe) || is_ebs_level1)
                {
                    is_brake_severe = true;
                }
            }

            if (is_brake_severe)
            {
                m_brake_severe_count++;
                if (m_brake_severe_count > safety_input_data_.HeartCkcTimes)
                {
                    m_brake_severe_count = safety_input_data_.HeartCkcTimes;
                    return 2;  // 制动性能衰退（严重）
                }
            }
            else
            {
                if (m_brake_severe_count < safety_input_data_.HeartCkcTimes)
                {
                    m_brake_severe_count = 0;
                }
            }

            /* ================================================================
            * 检测3：行车制动性能弱化（轻微）（一级故障）
            * 条件：有制动请求 + 压力偏低 + 实际减速度轻度低于期望（30%-60%）
            * ================================================================ */
            bool is_brake_mild = false;

            if (is_brake_request && is_moving && !is_brake_failure && !is_brake_severe)
            {
                // 压力偏低（介于200-350kPa之间）
                bool is_pressure_weak = (max_brake_press > PRESSURE_LOW && max_brake_press < PRESSURE_WEAK);
                
                // 实际减速度 < 期望减速度 × 60%，但 ≥ 期望 × 30%（轻微偏差）
                bool is_decel_mild = (dec_error_ratio < 0.6f && dec_error_ratio >= 0.3f);

                if (is_pressure_weak || is_decel_mild)
                {
                    is_brake_mild = true;
                }
            }

            if (is_brake_mild)
            {
                m_brake_mild_count++;
                if (m_brake_mild_count > safety_input_data_.HeartCkcTimes)
                {
                    m_brake_mild_count = safety_input_data_.HeartCkcTimes;
                    return 3;  // 行车制动性能弱化（轻微）
                }
            }
            else
            {
                m_brake_mild_count = 0;
            }

            /* ================================================================
            * 检测4：制动性能不足 限速行驶（一级故障）
            * 条件：制动能力无法支撑当前车速，系统主动限速
            * ================================================================ */
            bool is_brake_limited = false;

            if (is_brake_request && is_moving && !is_brake_failure)
            {
                // 计算当前制动能力对应的安全车速
                float32 safe_speed = CalculateSafeSpeedFromDecel(actual_decel);
                
                // 当前车速超过安全车速（需限速）
                bool is_speed_exceed = (vehicle_speed > safe_speed * 0.8f);

                // 压力不足且实际减速度偏低
                bool is_pressure_insufficient = (max_brake_press > PRESSURE_LOW && 
                                                max_brake_press < PRESSURE_WEAK);
                bool is_decel_low = (dec_error_ratio < 0.6f);

                if (is_speed_exceed && (is_pressure_insufficient || is_decel_low))
                {
                    is_brake_limited = true;
                }

                // EBS三级故障也可能触发限速
                if (ebs_fault_lvl == 3)
                {
                    is_brake_limited = true;
                }
            }

            if (is_brake_limited)
            {
                m_brake_limited_count++;
                if (m_brake_limited_count > safety_input_data_.HeartCkcTimes)
                {
                    m_brake_limited_count = safety_input_data_.HeartCkcTimes;
                    float32 safe_speed = CalculateSafeSpeedFromDecel(actual_decel);
                    // SetSpeedLimit(safe_speed);
                    return 4;  // 制动性能不足 限速行驶
                }
            }
            else
            {
                m_brake_limited_count = 0;
            }

            return 0;  // 正常
        }

        float32 Safety::CalculateSafeSpeedFromDecel(const float32 actual_decel)
        {
            const float32 SAFE_DISTANCE = 30.0f;  // 安全制动距离（m）
            float32 actual_dec_abs = fabs(actual_decel);
            if (actual_dec_abs < 0.01f)
            {
                actual_dec_abs = 0.5f;  // 最小安全减速度
            }
            float32 speed_mps = sqrtf(2.0f * actual_dec_abs * SAFE_DISTANCE);
            return speed_mps * 3.6f;  // m/s → km/h
        }

        float Safety::CalculateDecelFromWheelSpeed(float64 ebs_front_left_wheel_speed,
                                                float64 ebs_front_right_wheel_speed, 
                                                float64  ebs_rear_left_wheel_speed, 
                                                float64 ebs_rear_right_wheel_speed)
        {
            static float last_vehicle_speed = 0.0f;
            static uint32 last_timestamp_ms = 0;
            
            // 使用四个轮速的平均值作为车速
            float current_speed = (ebs_front_left_wheel_speed + ebs_front_right_wheel_speed + ebs_rear_left_wheel_speed + ebs_rear_right_wheel_speed) / 4.0f;
            
            // 轮速单位：km/h，转换为m/s
            current_speed = current_speed * 1000.0f / 3600.0f;
            
            // 计算时间差
            uint32 current_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::system_clock::now().time_since_epoch()
            ).count();
            float delta_time_s = (current_time_ms - last_timestamp_ms) / 1000.0f;
            last_timestamp_ms = current_time_ms;
            
            // 计算减速度
            float decel = 0.0f;
            if (delta_time_s > 0.001f)  // 防止除零
            {
                decel = (last_vehicle_speed - current_speed) / delta_time_s;
            }
            
            last_vehicle_speed = current_speed;
            
            // 限幅：仅当减速时（decel > 0）有效
            if (decel < 0.0f)
            {
                decel = 0.0f;
            }
            
            return decel;
        }

        int Safety::IsDumpAbnormal(int8 wagon_status,int8 wagon_position,float64 vehicle_speed,int32 actual_gear,bool is_dump_request)
        {

            static uint8 m_dump_up_timeout_count = 0;     // 举斗超时计数器
            static uint8 m_dump_down_timeout_count = 0;   // 降斗超时计数器
            static uint8 m_dump_not_reset_count = 0;      // 降斗未复位计数器

            static int8 last_wagon_status = -1;
            static uint32 state_start_time = 0;

            uint32 current_time = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now().time_since_epoch()
            ).count();

            if (safety_input_data_.current_action_state != ActionState::AUTOMATIC_DRIVING
                && safety_input_data_.current_action_state != ActionState::DRIVING_EMPTY
                && safety_input_data_.current_action_state != ActionState::DRIVING_LOADED)
            {
                m_dump_up_timeout_count = 0;
                m_dump_down_timeout_count = 0;
                m_dump_not_reset_count = 0;
                last_wagon_status = -1;
                return 0;
            }

            if (last_wagon_status != wagon_status)
            {
                state_start_time = current_time;
                last_wagon_status = wagon_status;
            }


            bool is_moving = (vehicle_speed > safety_input_data_.DumpSpeedThreshold);
            bool is_driving_gear = (actual_gear == 1 || actual_gear == 2);  // D或R档
            bool is_dump_raised = (wagon_position == 1 || wagon_position == 2);  // 货箱处于举升位
            bool is_dump_up_operating = (wagon_status == 1);   // 举升中
            bool is_dump_down_operating = (wagon_status == 2); // 下降中

            /* ================================================================
            * 检测1：举斗超时故障
            * ================================================================ */
            if (is_dump_up_operating)
            {
                uint32 elapsed_time = current_time - state_start_time;
                if (elapsed_time > safety_input_data_.DumpSpeedThreshold)
                {
                    m_dump_up_timeout_count++;
                    if (m_dump_up_timeout_count > safety_input_data_.DumpCkcTimes)
                    {
                        m_dump_up_timeout_count = safety_input_data_.DumpCkcTimes;
                        return 1;
                    }
                }
                else
                {
                    m_dump_up_timeout_count = 0; 
                }
            }
            else
            {
                m_dump_up_timeout_count = 0;
            }

            /* ================================================================
            * 检测2：降斗超时故障
            * ================================================================ */
            if (is_dump_down_operating)
            {
                uint32 elapsed_time = current_time - state_start_time;
                if (elapsed_time > safety_input_data_.DumpSpeedThreshold)
                    {
                        m_dump_down_timeout_count++;
                        if (m_dump_down_timeout_count > safety_input_data_.DumpCkcTimes)
                        {
                            m_dump_down_timeout_count = safety_input_data_.DumpCkcTimes;
                            return 2;  // 降斗超时故障 -> 黄色告警
                        }
                }
                else
                {
                    m_dump_down_timeout_count = 0;
                }
            }
            else
            {
                m_dump_down_timeout_count = 0;
            }

            /* ================================================================
            * 检测3：降斗未复位故障
            * 条件：挂D/R档 + 车速>0 + 货箱处于举升位 + 无举升请求
            * ================================================================ */
            if (is_driving_gear && is_moving && is_dump_raised && !is_dump_request)
            {
                m_dump_not_reset_count++;
                if (m_dump_not_reset_count > safety_input_data_.DumpCkcTimes)
                {
                    m_dump_not_reset_count = safety_input_data_.DumpCkcTimes;
                    return 3; 
                }
            }
            else
            {
                m_dump_not_reset_count = 0;
            }

            return 0;  // 正常
        }

        int Safety::CheckGearNoResponse()
        {
            int32 ctr_Gear = safety_input_data_.tracking_ctrl.ctr_Gear;
            int32 actual_gear = safety_input_data_.vehicle_base_info.ActualGear;
            float64 current_gear = safety_input_data_.vehicle_base_info.ADCU_THCU_CurrentGear;

            static uint8 m_gear_fail_cnt = 0;

            if (ctr_Gear != 0 && ctr_Gear != 1 && ctr_Gear != 2)
            {
                m_gear_fail_cnt = 0;
                return 0;
            }

            int32 current_gear_int = static_cast<int32>(current_gear + 0.5);

            bool is_current_match = false;
            if (ctr_Gear == 1)
            {
                is_current_match = (current_gear_int > 0);
            }
            else if (ctr_Gear == 2)
            {
                is_current_match = (current_gear_int < 0);
            }
            else if (ctr_Gear == 0)
            {
                is_current_match = (current_gear_int == 0);
            }
            else
            {
                is_current_match = false;
            }

            if (actual_gear != ctr_Gear || !is_current_match)
            {
                if (++m_gear_fail_cnt > safety_input_data_.HeartCkcTimes)
                {
                    m_gear_fail_cnt = safety_input_data_.HeartCkcTimes;
                    return 1;
                }
            }
            else
            {
                m_gear_fail_cnt = 0;
            }

            return 0;
        }

        int Safety::CheckFrequentBrakeSimple()
        {

            float64 Dec = safety_input_data_.tracking_ctrl.Dec;
            float64 cur_vel = safety_input_data_.vehicle_base_info.ActualSpeed;
            static uint8 m_frequent_brake_count = 0;
            static uint32 m_brake_start_time = 0;
            static uint32 m_brake_count_in_window = 0;
            static uint64 last_brake_time = 0;
            static bool last_brake_state = false;

            uint32 current_time = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now().time_since_epoch()
            ).count();

            // 判断是否在刹车
            bool is_braking = (Dec > 0.2f && cur_vel > 0.5f);

            // 刹车开始（上升沿）
            bool brake_start_edge = (is_braking && !last_brake_state);
            last_brake_state = is_braking;

            if (brake_start_edge)
            {
                // 清理超过60秒的记录
                if (current_time - m_brake_start_time > 60000)
                {
                    m_brake_start_time = current_time;
                    m_brake_count_in_window = 0;
                }

                m_brake_count_in_window++;
                last_brake_time = current_time;

                // 60秒内超过6次 → 频繁刹车
                if (m_brake_count_in_window > 6)
                {
                    m_frequent_brake_count++;
                    if (m_frequent_brake_count > safety_input_data_.HeartCkcTimes)
                    {
                        m_frequent_brake_count = safety_input_data_.HeartCkcTimes;
                        return 1;
                    }
                }
            }
            else
            {
                // 超过60秒无刹车，重置
                if (current_time - last_brake_time > 60000)
                {
                    m_brake_count_in_window = 0;
                    m_brake_start_time = current_time;
                }
                m_frequent_brake_count = 0;
            }

            return 0;
        }

        // int Safety::CheckParkingFault()
        // {
        //     int32 park_cmd = safety_input_data_.vehicle_control_base_info.Parkcmd;
        //     int8 epb_park_brk_sta = safety_input_data_.vehicle_base_info.EPB_ParkBrkSta;
        //     int8 epb_park_bt_switch = safety_input_data_.vehicle_base_info.EPB_ParkBtSwitch;

        //     static uint8 m_release_fail_cnt = 0;
        //     static uint8 m_apply_fail_cnt = 0;

        //     if (epb_park_brk_sta == 0x02)
        //     {
        //         if (park_cmd == 0)
        //         {
        //             m_release_fail_cnt++;
        //             if (m_release_fail_cnt > safety_input_data_.HeartCkcTimes)
        //             {
        //                 m_release_fail_cnt = safety_input_data_.HeartCkcTimes;
        //                 return 1;
        //             }
        //         }
        //         else if (park_cmd == 1)
        //         {
        //             m_apply_fail_cnt++;
        //             if (m_apply_fail_cnt > safety_input_data_.HeartCkcTimes)
        //             {
        //                 m_apply_fail_cnt = safety_input_data_.HeartCkcTimes;
        //                 return 2;
        //             }
        //         }
        //         return 0;
        //     }

        //     if (park_cmd == 0)
        //     {
        //         if (epb_park_brk_sta != 0x00 || epb_park_bt_switch != 0x00)
        //         {
        //             m_release_fail_cnt++;
        //             if (m_release_fail_cnt > safety_input_data_.HeartCkcTimes)
        //             {
        //                 m_release_fail_cnt = safety_input_data_.HeartCkcTimes;
        //                 return 1;
        //             }
        //         }
        //         else
        //         {
        //             m_release_fail_cnt = 0;
        //         }
        //     }
        //     else if (park_cmd == 1)
        //     {
        //         if (epb_park_brk_sta != 0x01 || epb_park_bt_switch != 0x01)
        //         {
        //             m_apply_fail_cnt++;
        //             if (m_apply_fail_cnt > safety_input_data_.HeartCkcTimes)
        //             {
        //                 m_apply_fail_cnt = safety_input_data_.HeartCkcTimes;
        //                 return 2;
        //             }
        //         }
        //         else
        //         {
        //             m_apply_fail_cnt = 0;
        //         }
        //     }

        //     return 0;
        // }

        int Safety::CheckSpeedFault()
        {

            float64 cur_vel = safety_input_data_.vehicle_base_info.ActualSpeed;
            float64 rtk_vel = safety_input_data_.gps_info.vel;
            float64 Dec = safety_input_data_.tracking_ctrl.Dec;
            float64 ctr_vel = safety_input_data_.tracking_ctrl.cur_vel;

            static uint8 m_speed_low_count = 0;        // 车速偏低计数器
            static uint8 m_speed_jump_count = 0;       // 车速跳变计数器

            static float64 last_cur_vel = 0.0f;
            static float64 last_rtk_vel = 0.0f;
            static uint32 last_update_time = 0;

            uint32 current_time = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now().time_since_epoch()
            ).count();

            bool is_moving = (rtk_vel > 1.0f);
            bool is_rtk_valid = (rtk_vel > 0.0f);
            bool is_cur_valid = (cur_vel > 0.0f);

            float64 time_diff = (current_time - last_update_time) / 1000.0f;
            if (time_diff > 0.1f) time_diff = 0.1f;

            /* ================================================================
            * 2. 检测1：底盘车速明显低于RTK车速
            * 条件：底盘车速 < RTK车速 × 50% 且 差值 > 3km/h
            * ================================================================ */
            bool is_speed_low = false;

            if (is_moving && is_cur_valid && is_rtk_valid)
            {
                float64 speed_ratio = cur_vel / rtk_vel;
                float64 speed_diff = rtk_vel - cur_vel;

                // 底盘车速明显低于RTK车速（< 50% 且 差值 > 3km/h）
                if (speed_ratio < 0.5f && speed_diff > 3.0f)
                {
                    is_speed_low = true;
                }

                // 特殊情况：RTK车速持续增加，但底盘车速几乎不变
                if (rtk_vel > last_rtk_vel + 2.0f &&
                    cur_vel < last_cur_vel + 0.5f &&
                    cur_vel < rtk_vel * 0.4f)
                {
                    is_speed_low = true;
                }
            }

            // 更新历史值
            last_cur_vel = cur_vel;
            last_rtk_vel = rtk_vel;

            if (is_speed_low)
            {
                m_speed_low_count++;
                if (m_speed_low_count > safety_input_data_.SpeedCkcTimes)
                {
                    m_speed_low_count = safety_input_data_.SpeedCkcTimes;
                    return 1;  
                }
            }
            else
            {
                m_speed_low_count = 0;
            }

            /* ================================================================
            * 3. 检测2：底盘车速异常跳变
            * 条件：相邻周期车速变化率超过阈值
            * ================================================================ */

            bool is_speed_jump = false;

            if (is_moving && is_cur_valid && is_rtk_valid)
            {
                if (last_update_time > 0 && time_diff > 0.01f)
                {
                    float64 speed_change = cur_vel - last_cur_vel;
                    float64 change_rate = fabs(speed_change) / time_diff; 

                    // 跳变阈值：> 15 km/h/s 或 单次跳变 > 5km/h
                    if (change_rate > 15.0f || fabs(speed_change) > 5.0f)
                    {
                        // 用RTK速度交叉验证：如果RTK速度稳定，说明是底盘传感器跳变
                        float64 rtk_change = rtk_vel - last_rtk_vel;
                        if (fabs(rtk_change) < 0.5f || fabs(rtk_change) < fabs(speed_change) * 0.3f)
                        {
                            is_speed_jump = true;
                        }
                    }
                }

                if (is_speed_jump && fabs(Dec) < 0.3f)
                {
                    is_speed_jump = true;
                }
                else if (is_speed_jump && fabs(Dec) >= 0.3f)
                {
                    if (fabs(rtk_vel - last_rtk_vel) < 0.5f)
                    {
                        is_speed_jump = true;  // RTK稳定但底盘跳变 → 传感器问题
                    }
                    else
                    {
                        is_speed_jump = false; // RTK也变化 → 真实加减速
                    }
                }
            }

            last_update_time = current_time;

            if (is_speed_jump)
            {
                m_speed_jump_count++;
                if (m_speed_jump_count > safety_input_data_.SpeedCkcTimes)
                {
                    m_speed_jump_count = safety_input_data_.SpeedCkcTimes;
                    return 2;  
                }
            }
            else
            {
                m_speed_jump_count = 0;
            }

            return 0;  
        }

        // int Safety::CheckRollingFault()
        // {
        //     float64 cur_vel = safety_input_data_.vehicle_base_info.ActualSpeed;
        //     float64 ctr_vel = safety_input_data_.tracking_ctrl.cur_vel;
        //     int32 ctr_Gear =safety_input_data_.tracking_ctrl.ctr_Gear;
        //     int32 cur_gear = safety_input_data_.vehicle_base_info.ActualGear;
        //     int32 park_cmd = safety_input_data_.vehicle_control_base_info.Parkcmd;
        //     int8 epb_park_brk_sta = safety_input_data_.vehicle_base_info.EPB_ParkBrkSta;
        //     float64 Dec = safety_input_data_.tracking_ctrl.Dec;
        //     // int32 drive_mode = safety_input_data_.current_drive_mode;
        //     auto drive_mode = safety_input_data_.current_drive_mode;
        //     static uint8 m_brake_rolling_count = 0;
        //     static uint8 m_park_rolling_count = 0;
        //     static uint8 m_active_anti_rolling_count = 0;
        //     static uint8 m_non_auto_anti_rolling_count = 0;

        //     static uint32 rolling_start_time = 0;
        //     static bool is_rolling_detected = false;
        //     static float64 last_cur_vel = 0.0f;
        //     static uint32 last_update_time = 0;

        //     uint32 current_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        //         std::chrono::steady_clock::now().time_since_epoch()
        //     ).count();

        //     // 1.1 驻车状态
        //     bool is_park_applied = (park_cmd == 1) && (epb_park_brk_sta == 0x01);
        //     bool is_park_released = (park_cmd == 0) && (epb_park_brk_sta == 0x00);

        //     // 1.2 档位判定
        //     bool is_forward_gear = (ctr_Gear == 1);   // D档
        //     bool is_reverse_gear = (ctr_Gear == 2);   // R档
        //     bool is_neutral_gear = (ctr_Gear == 0);   // N档
        //     bool is_drive_gear = is_forward_gear || is_reverse_gear;

        //     // 1.3 是否自动驾驶
        //     bool is_auto_mode = (DriverMode::ManualWork != drive_mode);

        //     // 1.4 车辆运动状态
        //     bool is_moving = (fabs(cur_vel) > 0.5f);
        //     bool is_moving_forward = (cur_vel > 0.5f);
        //     bool is_moving_backward = (cur_vel < -0.5f);

        //     // 1.5 是否有油门请求
        //     bool has_throttle_request = (ctr_vel > cur_vel + 0.5f) && (ctr_vel > 0.5f);

        //     // 1.6 计算实际加速度
        //     float64 time_diff = (current_time - last_update_time) / 1000.0f;
        //     if (time_diff > 0.1f) time_diff = 0.1f;
        //     float64 actual_acc = 0.0f;
        //     if (last_update_time > 0 && time_diff > 0.01f)
        //     {
        //         actual_acc = (cur_vel - last_cur_vel) / 3.6f / time_diff;
        //     }
        //     last_cur_vel = cur_vel;
        //     last_update_time = current_time;
        //     bool is_vehicle_accelerating = (actual_acc > 0.05f);


        //     // 2. 判断是否溜车（方向与档位不匹配）

        //     // D档却向后运动 → 向后溜车
        //     bool is_rolling_backward = is_forward_gear && is_moving_backward;
        //     // R档却向前运动 → 向前溜车
        //     bool is_rolling_forward = is_reverse_gear && is_moving_forward;
        //     // N档或P档却有速度 → 溜车
        //     bool is_rolling_neutral = (is_neutral_gear || park_cmd == 1) && is_moving;

        //     // 综合溜车判断
        //     bool is_rolling = is_rolling_backward || is_rolling_forward || is_rolling_neutral;

        //     // 3. 车制动失效导致溜车
        //     // 条件：有制动请求但无制动效果 + 车辆在溜车
        //     // return 1: 车制动失效导致溜车

        //     bool is_brake_rolling = false;

        //     if (is_rolling && is_drive_gear)
        //     {
        //         bool has_brake_request = (Dec > 0.3f);
        //         bool is_brake_ineffective = (Dec < 0.1f);

        //         // 有制动请求但无效
        //         if (has_brake_request && is_brake_ineffective)
        //         {
        //             is_brake_rolling = true;
        //         }

        //         // 持续溜车超过1秒且无加速迹象
        //         if (!is_rolling_detected)
        //         {
        //             rolling_start_time = current_time;
        //             is_rolling_detected = true;
        //         }

        //         if (current_time - rolling_start_time > 1000 && !is_vehicle_accelerating)
        //         {
        //             is_brake_rolling = true;
        //         }
        //     }
        //     else
        //     {
        //         is_rolling_detected = false;
        //     }

        //     if (is_brake_rolling)
        //     {
        //         m_brake_rolling_count++;
        //         if (m_brake_rolling_count > safety_input_data_.RollbackCkcTimes)
        //         {
        //             m_brake_rolling_count = safety_input_data_.RollbackCkcTimes;
        //             return 1;
        //         }
        //     }
        //     else
        //     {
        //         m_brake_rolling_count = 0;
        //     }

        //     // 4.驻车制动失效导致溜车
        //     // 条件：驻车已拉起（或P档）但车辆仍在运动
        //     // return 2: 驻车制动失效导致溜车

        //     bool is_park_rolling = false;

        //     if (is_park_applied && is_moving)
        //     {
        //         is_park_rolling = true;
        //     }

        //     if (epb_park_brk_sta == 0x02 && is_moving)
        //     {
        //         is_park_rolling = true;
        //     }

        //     if (is_park_rolling)
        //     {
        //         m_park_rolling_count++;
        //         if (m_park_rolling_count > safety_input_data_.RollbackCkcTimes)
        //         {
        //             m_park_rolling_count = safety_input_data_.RollbackCkcTimes;
        //             return 2;
        //         }
        //     }
        //     else
        //     {
        //         m_park_rolling_count = 0;
        //     }

        //     // 5. 主动防溜车触发（自动驾驶模式）
        //     // 条件：检测到溜车 + 系统主动下发驻车
        //     // return 3: 主动防溜车触发（自动驾驶模式）

        //     bool is_active_anti_rolling = false;

        //     if (is_auto_mode && is_drive_gear && is_rolling)
        //     {
        //         // 溜车持续超过500ms
        //         static uint32 anti_rolling_start = 0;
        //         if (is_rolling)
        //         {
        //             if (!is_rolling_detected)
        //             {
        //                 anti_rolling_start = current_time;
        //                 is_rolling_detected = true;
        //             }
        //             if (current_time - anti_rolling_start > 500)
        //             {
        //                 is_active_anti_rolling = true;
        //             }
        //         }
        //     }

        //     if (is_active_anti_rolling)
        //     {
        //         m_active_anti_rolling_count++;
        //         if (m_active_anti_rolling_count > safety_input_data_.RollbackCkcTimes)
        //         {
        //             m_active_anti_rolling_count = safety_input_data_.RollbackCkcTimes;
        //             // safety_input_data_.Parkcmd = 1;
        //             return 3;
        //         }
        //     }
        //     else
        //     {
        //         m_active_anti_rolling_count = 0;
        //     }

            
        //     // 6. 非自动驾驶模式防溜车触发
        //     // return 4: 非自动驾驶模式防溜车触发

        //     bool is_non_auto_anti_rolling = false;

        //     if (!is_auto_mode && is_drive_gear && is_rolling)
        //     {
        //         is_non_auto_anti_rolling = true;
        //     }

        //     if (is_non_auto_anti_rolling)
        //     {
        //         m_non_auto_anti_rolling_count++;
        //         if (m_non_auto_anti_rolling_count > safety_input_data_.RollbackCkcTimes)
        //         {
        //             m_non_auto_anti_rolling_count = safety_input_data_.RollbackCkcTimes;
        //             // SetRollingFlag(true);
        //             return 4;
        //         }
        //     }
        //     else
        //     {
        //         m_non_auto_anti_rolling_count = 0;
        //         // SetRollingFlag(false);
        //     }

        //     return 0;
        // }

        // int Safety::CheckWheelFault()
        // {
        
        //     float64 cur_vel =safety_input_data_.vehicle_base_info.ActualSpeed;
        //     float64 rtk_vel = safety_input_data_.gps_info.vel;
        //     float64 fl_wheel_speed = safety_input_data_.vehicle_base_info.EBS_FrontLeftWheelSpeed;
        //     float64 fr_wheel_speed = safety_input_data_.vehicle_base_info.EBS_FrontRightWheelSpeed;
        //     float64 rl_wheel_speed = safety_input_data_.vehicle_base_info.EBS_RearLeftWheelSpeed;
        //     float64 rr_wheel_speed = safety_input_data_.vehicle_base_info.EBS_RearRightWheelSpeed;
        //     float64 Dec = safety_input_data_.tracking_ctrl.Dec;
        //     int8 abs_actv = safety_input_data_.vehicle_base_info.ADCU_EBS_ABS_Actv;
        //     static uint8 m_abs_trigger_count = 0;         // ABS触发计数器
        //     static uint8 m_speed_abnormal_count = 0;      // 车速异常/打滑计数器
        //     static uint8 m_wheel_slip_count = 0;          // 车轮打滑计数器

        
        //     static float64 last_rtk_vel = 0.0f;
        //     static uint32 last_update_time = 0;
        //     static float64 last_fl = 0.0f;
        //     static float64 last_fr = 0.0f;
        //     static float64 last_rl = 0.0f;
        //     static float64 last_rr = 0.0f;

        //     uint32 current_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        //         std::chrono::steady_clock::now().time_since_epoch()
        //     ).count();

            
        //     // 1.1 车辆是否在行驶（RTK > 1km/h）
        //     bool is_moving = (rtk_vel > 1.0f);

        //     // 1.2 四个轮速是否有效
        //     bool is_fl_valid = (fl_wheel_speed > 0.0f);
        //     bool is_fr_valid = (fr_wheel_speed > 0.0f);
        //     bool is_rl_valid = (rl_wheel_speed > 0.0f);
        //     bool is_rr_valid = (rr_wheel_speed > 0.0f);

        //     // 1.3 计算各轮速与RTK车速的偏差率
        //     float64 fl_ratio = is_fl_valid ? (fl_wheel_speed / rtk_vel) : 1.0f;
        //     float64 fr_ratio = is_fr_valid ? (fr_wheel_speed / rtk_vel) : 1.0f;
        //     float64 rl_ratio = is_rl_valid ? (rl_wheel_speed / rtk_vel) : 1.0f;
        //     float64 rr_ratio = is_rr_valid ? (rr_wheel_speed / rtk_vel) : 1.0f;

        //     // 1.4 计算轮速差（同轴左右轮速差）
        //     float64 front_diff = fabs(fl_wheel_speed - fr_wheel_speed);
        //     float64 rear_diff = fabs(rl_wheel_speed - rr_wheel_speed);

        //     // 1.5 计算时间差（用于跳变检测）
        //     float64 time_diff = (current_time - last_update_time) / 1000.0f;
        //     if (time_diff > 0.1f) time_diff = 0.1f;

        //     // 检测1：车轮防抱死功能已触发
        //     // 条件：ABS激活 或 紧急制动时轮速异常下降

        //     bool is_abs_triggered = false;

        //     // 2.1 ABS系统主动激活
        //     if (abs_actv == 1)
        //     {
        //         is_abs_triggered = true;
        //     }

        //     // 2.2 紧急制动时（Dec > 3.0 m/s²）轮速快速下降
        //     if (Dec > 3.0f && is_moving)
        //     {
        //         // 任一车轮轮速突然下降（变化率 > 30 km/h/s）
        //         float64 fl_change = 0.0f, fr_change = 0.0f;
        //         float64 rl_change = 0.0f, rr_change = 0.0f;

        //         if (last_update_time > 0 && time_diff > 0.01f)
        //         {
        //             fl_change = (fl_wheel_speed - last_fl) / time_diff;
        //             fr_change = (fr_wheel_speed - last_fr) / time_diff;
        //             rl_change = (rl_wheel_speed - last_rl) / time_diff;
        //             rr_change = (rr_wheel_speed - last_rr) / time_diff;
        //             last_fl = fl_wheel_speed;
        //             last_fr = fr_wheel_speed;
        //             last_rl = rl_wheel_speed;
        //             last_rr = rr_wheel_speed;
        //         }

        //         // 任一车轮快速减速
        //         if (fl_change < -8.0f || fr_change < -8.0f ||
        //         rl_change < -8.0f || rr_change < -8.0f)
        //         {
        //             is_abs_triggered = true;
        //         }
        //     }

        //     if (is_abs_triggered)
        //     {
        //         m_abs_trigger_count++;
        //         if (m_abs_trigger_count > safety_input_data_.SpeedCkcTimes)
        //         {
        //             m_abs_trigger_count = safety_input_data_.SpeedCkcTimes;
        //             return 1;  // 车轮防抱死功能已触发
        //         }
        //     }
        //     else
        //     {
        //         m_abs_trigger_count = 0;
        //     }

        //     // 检测2：车速反馈异常或车轮打滑
        //     // 条件：轮速与RTK车速偏差过大 或 轮速信号跳变

        //     bool is_speed_abnormal = false;

        //     if (is_moving && rtk_vel > 0.0f)
        //     {
        //         // 3.1 轮速与RTK偏差过大（> 30%）
        //         if (fl_ratio < 0.7f || fl_ratio > 1.3f ||
        //         fr_ratio < 0.7f || fr_ratio > 1.3f ||
        //         rl_ratio < 0.7f || rl_ratio > 1.3f ||
        //         rr_ratio < 0.7f || rr_ratio > 1.3f)
        //         {
        //             is_speed_abnormal = true;
        //         }

        //         // 3.2 同轴轮速差过大（> 5km/h）
        //         if (front_diff > 5.0f || rear_diff > 5.0f)
        //         {
        //             is_speed_abnormal = true;
        //         }

        //         // 3.3 轮速信号跳变（变化率 > 20 km/h/s）
        //         if (last_update_time > 0 && time_diff > 0.01f)
        //         {
        //             float64 fl_jump = fabs(fl_wheel_speed - last_fl) / time_diff;
        //             float64 fr_jump = fabs(fr_wheel_speed - last_fr) / time_diff;
        //             float64 rl_jump = fabs(rl_wheel_speed - last_rl) / time_diff;
        //             float64 rr_jump = fabs(rr_wheel_speed - last_rr) / time_diff;

        //             if (fl_jump > 20.0f || fr_jump > 20.0f ||
        //             rl_jump > 20.0f || rr_jump > 20.0f)
        //             {
        //                 is_speed_abnormal = true;
        //             }
        //         }

        //         // 3.4 RTK稳定但轮速异常波动
        //         if (fabs(rtk_vel - last_rtk_vel) < 0.5f)
        //         {
        //             // 任一车轮轮速波动超过5km/h
        //             float64 fl_variance = fabs(fl_wheel_speed - rtk_vel);
        //             float64 fr_variance = fabs(fr_wheel_speed - rtk_vel);
        //             float64 rl_variance = fabs(rl_wheel_speed - rtk_vel);
        //             float64 rr_variance = fabs(rr_wheel_speed - rtk_vel);

        //             if (fl_variance > 5.0f || fr_variance > 5.0f ||
        //             rl_variance > 5.0f || rr_variance > 5.0f)
        //             {
        //                 is_speed_abnormal = true;
        //             }
        //         }
        //     }

        //     last_rtk_vel = rtk_vel;
        //     last_update_time = current_time;

        //     if (is_speed_abnormal)
        //     {
        //         m_speed_abnormal_count++;
        //         if (m_speed_abnormal_count > safety_input_data_.SpeedCkcTimes)
        //         {
        //             m_speed_abnormal_count = safety_input_data_.SpeedCkcTimes;
        //             return 2;  // 车速反馈异常或车轮打滑
        //         }
        //     }
        //     else
        //     {
        //         m_speed_abnormal_count = 0;
        //     }

            
        //     // 检测3：车轮打滑
        //     // 轮速远高于车速（驱动打滑）或 轮速远低于车速（制动抱死）

        //     bool is_wheel_slip = false;

        //     if (is_moving && rtk_vel > 0.0f)
        //     {
        //         // 4.1 任一车轮轮速 > RTK × 1.5（加速打滑/空转）
        //         if (fl_ratio > 1.5f || fr_ratio > 1.5f ||
        //         rl_ratio > 1.5f || rr_ratio > 1.5f)
        //         {
        //             is_wheel_slip = true;
        //         }

        //         // 4.2 任一车轮轮速 < RTK × 0.3（制动抱死）
        //         if ((fl_ratio < 0.3f && fl_wheel_speed > 0.5f) ||
        //         (fr_ratio < 0.3f && fr_wheel_speed > 0.5f) ||
        //         (rl_ratio < 0.3f && rl_wheel_speed > 0.5f) ||
        //         (rr_ratio < 0.3f && rr_wheel_speed > 0.5f))
        //         {
        //             is_wheel_slip = true;
        //         }

        //         // 4.3 同轴轮速差过大（一侧打滑一侧正常）
        //         if (front_diff > 10.0f || rear_diff > 10.0f)
        //         {
        //             is_wheel_slip = true;
        //         }
        //     }

        //     if (is_wheel_slip)
        //     {
        //         m_wheel_slip_count++;
        //         if (m_wheel_slip_count > safety_input_data_.SpeedCkcTimes)
        //         {
        //             m_wheel_slip_count = safety_input_data_.SpeedCkcTimes;
        //             return 3;  // 车轮打滑
        //         }
        //     }
        //     else
        //     {
        //         m_wheel_slip_count = 0;
        //     }

        //     return 0;  // 正常
        // }

        

        int Safety::CheckThrottleResponseFault()
        {
            // 油门响应故障检测 (两个独立检测)
            float64 target_acc = safety_input_data_.tracking_ctrl.Acc;
            int32 ctr_Gear = safety_input_data_.tracking_ctrl.ctr_Gear;
            float64 vehicle_speed = safety_input_data_.vehicle_base_info.ActualSpeed;
            float64 actual_throttle = safety_input_data_.vehicle_base_info.ADCU_AccPedPos;
            int8 drv_mode = safety_input_data_.vehicle_base_info.THCU_WireCtrlDrvMode;
            float64 target_throttle = safety_input_data_.vehicle_control_base_info.TargetThrottle;
            float64 acc_x = safety_input_data_.vehicle_base_info.ACC_AccsrAxisX;
            float64 dec = safety_input_data_.tracking_ctrl.Dec;


            const float32 ACC_THRESHOLD = 0.5f;
            const float32 SPEED_THRESHOLD = 0.5f;
            const float32 THROTTLE_DEVIATION = 20.0f;
            const float32 THROTTLE_CMD_THRESHOLD = 5.0f;   // 油门请求有效阈值(%)

            bool is_acc_cmd = (target_acc > ACC_THRESHOLD);
            bool is_drive_gear = (ctr_Gear == 1 || ctr_Gear == 2);
            bool is_moving = (vehicle_speed > SPEED_THRESHOLD);
            bool is_drv_mode_active = (drv_mode == 2);
            
            float32 throttle_diff = static_cast<float32>(fabs(target_throttle - actual_throttle));
            bool is_throttle_deviation = (throttle_diff > THROTTLE_DEVIATION);
            bool is_throttle_cmd = (target_throttle > THROTTLE_CMD_THRESHOLD);     // 有油门请求
            static uint16 m_throttle_abnormal_count = 0;
            static uint16 m_throttle_no_move_count = 0;

            // 检测1: 油门响应失效车辆不动 → return 1
            // 条件: 有加速度请求(Acc>0.5) + D/R档 + 车辆静止(速度<0.5)

            if (is_throttle_cmd && is_drive_gear && !is_moving)
            {
                m_throttle_no_move_count++;
                if (m_throttle_no_move_count >= safety_input_data_.HeartCkcTimes)
                {
                    return 1;
                }
            }
            else
            {
                m_throttle_no_move_count = 0;
            }

            // 检测2: 油门响应异常(溜车) 
            static uint8 m_rolling_cnt = 0;
            bool is_rolling = false;

            // ① D档倒溜: 目标前进档，但车速为负(向后溜)
            bool is_reverse_rolling = (ctr_Gear == 1 && vehicle_speed < -0.5f);
            // ② R档前溜: 目标倒档，但车速为正(向前溜)
            bool is_forward_rolling = (ctr_Gear == 2 && vehicle_speed > 0.5f);
            // ③ 有油门请求+D/R档，但车辆在减速方向(acc_x>0表示加速度朝车尾)
            bool is_throttle_no_effect = (is_throttle_cmd && is_drive_gear && acc_x > 0.1f);
            // ④ 实际在减速(acc_x>0.5)，但无减速请求，且车速接近0(非主动刹车)
            bool is_brake_without_request = (acc_x > 0.5f && dec < 0.3f && fabs(vehicle_speed) < 0.5f);

            is_rolling = is_reverse_rolling || is_forward_rolling ||
                        is_throttle_no_effect || is_brake_without_request;

            if (is_rolling)
            {
                if (++m_rolling_cnt >= safety_input_data_.HeartCkcTimes)
                    return 2;  // 油门响应异常溜车 → 下发驻车
            }
            else
            {
                m_rolling_cnt = 0;
            }

            return 0;
        }

        /*************************************************
         * Function: CheckAEB
         * Description: 基于角点的静止障碍物AEB决策
         * Param: safety_input_data_.arsBoxData  障碍物数据 (TargetBoxInfoList)
         *        velocity       自车速度 (m/s)
         * Return: true=触发制动, false=安全
        *************************************************/
       bool Safety::CheckAEB()
       {
           Paras para = ShareData::GetParaInputData();
           
           if (!para.aeb.AEB_Enable) {
               return false;
           }
           
           int sensor_source = para.aeb.AEB_SensorSource;
        //    if (sensor_source == 0 && safety_input_data_.arsBoxData.targets.empty()) {
        //        return false;
        //    }
           if (sensor_source == 1 && safety_input_data_.vehicleObstaclesData.objects.empty()) {
               return false;
           } 
           
           int gear = safety_input_data_.vehicle_base_info.ActualGear;
           float velocity = safety_input_data_.vehicle_base_info.ActualSpeed / 3.6f;
           float min_collision_dist = GetMinObstacleDistance(gear);
           
           if (gear != 1 && gear != 2) {
            //    LOG(debug) << "AEB: 非前进/后退档位(" << gear << ")，不触发";
               return false;
           }
           
           // if (velocity < para.aeb.AEB_MinSpeed) {
           //     LOG(debug) << "AEB: 车速过低(" << velocity << "m/s)，不触发";
           //     return false;
           // }
           
           
           
           if (min_collision_dist >= 999.0f) {
               return false;
           }
           
           float ttc = velocity > 0.1f ? min_collision_dist / velocity : 999.0f;
           if (ttc > 30.0f) return false;
       
           // 7. 计算安全距离
           // 安全距离 = (反应距离 + 制动距离) × 安全系数
           // 反应距离 = 速度 × 反应时间
           // 制动距离 = 速度² / (2 × 减速度)
           float safety_distance = velocity * para.aeb.AEB_ReactionTime + 
                                   (velocity * velocity) / (2 * para.aeb.AEB_MaxDeceleration);
           safety_distance *= para.aeb.AEB_SafetyMargin;
       
           const char* gear_str = (gear == 1) ? "F" : (gear == 2 ? "R" : "N");
        //    LOG(debug) << "AEB检查: 档位=" << gear_str 
        //                << "(" << gear << ")"
        //                << ", 距离=" << min_collision_dist 
        //                << "m, 速度=" << velocity << "m/s"
        //                << ", TTC=" << ttc << "s"
        //                << ", 安全距离=" << safety_distance << "m"
        //                << ", TTC阈值=" << para.aeb.AEB_TTC_Emergency << "s";
           
           bool ttc_trigger = (ttc < para.aeb.AEB_TTC_Emergency && ttc > 0);
           bool dist_trigger = (min_collision_dist < safety_distance);
           bool final_trigger = (ttc_trigger || dist_trigger || (min_collision_dist < para.aeb.AEB_safety_distance));
       
           safety_output_data_.aeb_ttc = ttc;
           safety_output_data_.aeb_safety_distance = safety_distance;
           safety_output_data_.aeb_velocity = velocity;
           
           return final_trigger;
       }

       /*************************************************
        * Function: GetMinObstacleDistance
        * Description: 获取当前最近障碍物距离
        * Return: 最小距离 (m)
       *************************************************/
       float Safety::GetMinObstacleDistance(int gear)
       {
           Paras para = ShareData::GetParaInputData();
           
           const float VEHICLE_LENGTH = para.vehicle.length;
           const float VEHICLE_WIDTH = para.vehicle.width;
           const float REAR_OVERHANG = para.vehicle.rear_overhang;
           const float FRONT_BUMPER_OFFSET = VEHICLE_LENGTH - REAR_OVERHANG;
           const float HALF_EGO_WIDTH = VEHICLE_WIDTH * 0.5f;
           const float LATERAL_MARGIN = para.aeb.AEB_LateralMargin;
           const bool is_reverse = (gear == 2);
           
           int total_obs = 0;
           int total_points = 0;
           int all_obstacles = 0;
           int all_points = 0;
           float min_dist = 999.0f;
           float min_signed_x = 999.0f;
           float min_y = 0.0f;
           float sum_x = 0.0f;
           std::vector<float> x_values;
           const float lateral_threshold = HALF_EGO_WIDTH + LATERAL_MARGIN;

           // 初始化有效障碍物与有效边界点数组
           for (int i = 0; i < SafetyOutputData::MAX_VALID_OBSTACLES; ++i)
           {
               safety_output_data_.valid_obstacle_x[i] = 999.0f;
               safety_output_data_.valid_obstacle_y[i] = 0.0f;
               safety_output_data_.valid_point_x[i] = 999.0f;
               safety_output_data_.valid_point_y[i] = 0.0f;
           }

           const auto& objects = safety_input_data_.vehicleObstaclesData.objects;

               for (const auto& obj : objects)
               {
                   const auto& footprint = obj.shape.footprint.points;
                   if (footprint.empty()) continue;

                   all_obstacles++;  // 所有障碍物计数(含阈值外)

                   bool has_valid_point = false;
                   float min_obs_dist = 999.0f;
                   float min_obs_signed_x = 999.0f;
                   float min_obs_y = 0.0f;

                   // 遍历该障碍物的所有边界点，横向过滤后全部保留
                   for (const auto& pt : footprint)
                   {
                       all_points++;

                       float point_dist;
                       bool in_direction;
                       if (is_reverse)
                       {
                           in_direction = (pt.x < -REAR_OVERHANG);
                           point_dist = -pt.x - REAR_OVERHANG;
                       }
                       else
                       {
                           in_direction = (pt.x > FRONT_BUMPER_OFFSET);
                           point_dist = pt.x - FRONT_BUMPER_OFFSET;
                       }

                       if (in_direction && std::abs(pt.y) <= lateral_threshold)
                       {
                           if (total_points < SafetyOutputData::MAX_VALID_OBSTACLES)
                           {
                               safety_output_data_.valid_point_x[total_points] = pt.x;
                               safety_output_data_.valid_point_y[total_points] = pt.y;
                           }

                           total_points++;
                           sum_x += pt.x;
                           x_values.push_back(pt.x);

                           if (point_dist < min_obs_dist)
                           {
                               min_obs_dist = point_dist;
                               min_obs_signed_x = pt.x;
                               min_obs_y = pt.y;
                           }

                           if (point_dist < min_dist)
                           {
                               min_dist = point_dist;
                               min_signed_x = pt.x;
                               min_y = pt.y;
                           }

                           has_valid_point = true;
                       }
                   }

                   // 该障碍物有满足阈值的边界点，存入 valid_obstacle 数组并计数
                   if (has_valid_point)
                   {
                       if (total_obs < SafetyOutputData::MAX_VALID_OBSTACLES)
                       {
                           safety_output_data_.valid_obstacle_x[total_obs] = min_obs_signed_x;
                           safety_output_data_.valid_obstacle_y[total_obs] = min_obs_y;
                       }
                       total_obs++;
                   }
               }

           

        //    if (para.aeb.AEB_SensorSource == 0)
        //    {
        //        const auto& targets = safety_input_data_.arsBoxData.targets;

        //        for (const auto& target : targets)
        //        {
        //            const auto& corners = target.corners;
        //            if (corners.empty()) continue;

        //            all_obstacles++;  // 所有障碍物计数(含阈值外)

        //            bool has_valid_point = false;
        //            float min_obs_dist = 999.0f;
        //            float min_obs_signed_x = 999.0f;
        //            float min_obs_y = 0.0f;

        //            // 遍历该障碍物的所有边界点，横向过滤后全部保留
        //            for (const auto& corner : corners)
        //            {
        //                all_points++;  // 所有边界点计数(含阈值外)

        //                float point_dist;
        //                bool in_direction;
        //                if (is_reverse)
        //                {
        //                    in_direction = (corner.x < -REAR_OVERHANG);
        //                    point_dist = -corner.x - REAR_OVERHANG;
        //                }
        //                else
        //                {
        //                    in_direction = (corner.x > FRONT_BUMPER_OFFSET);
        //                    point_dist = corner.x - FRONT_BUMPER_OFFSET;
        //                }

        //                if (in_direction && std::abs(corner.y) <= lateral_threshold)
        //                {
        //                    if (total_points < SafetyOutputData::MAX_VALID_OBSTACLES)
        //                    {
        //                        safety_output_data_.valid_point_x[total_points] = corner.x;
        //                        safety_output_data_.valid_point_y[total_points] = corner.y;
        //                    }

        //                    total_points++;
        //                    sum_x += corner.x;
        //                    x_values.push_back(corner.x);

        //                    if (point_dist < min_obs_dist)
        //                    {
        //                        min_obs_dist = point_dist;
        //                        min_obs_signed_x = corner.x;
        //                        min_obs_y = corner.y;
        //                    }

        //                    if (point_dist < min_dist)
        //                    {
        //                        min_dist = point_dist;
        //                        min_signed_x = corner.x;
        //                        min_y = corner.y;
        //                    }

        //                    has_valid_point = true;
        //                }
        //            }

        //            // 该障碍物有满足阈值的边界点，存入 valid_obstacle 数组并计数
        //            if (has_valid_point)
        //            {
        //                if (total_obs < SafetyOutputData::MAX_VALID_OBSTACLES)
        //                {
        //                    safety_output_data_.valid_obstacle_x[total_obs] = min_obs_signed_x;
        //                    safety_output_data_.valid_obstacle_y[total_obs] = min_obs_y;
        //                }
        //                total_obs++;
        //            }
        //        }
        //    }
        //    else
        //    {
        //        const auto& objects = safety_input_data_.vehicleObstaclesData.objects;

        //        for (const auto& obj : objects)
        //        {
        //            const auto& footprint = obj.shape.footprint.points;
        //            if (footprint.empty()) continue;

        //            all_obstacles++;  // 所有障碍物计数(含阈值外)

        //            bool has_valid_point = false;
        //            float min_obs_dist = 999.0f;
        //            float min_obs_signed_x = 999.0f;
        //            float min_obs_y = 0.0f;

        //            // 遍历该障碍物的所有边界点，横向过滤后全部保留
        //            for (const auto& pt : footprint)
        //            {
        //                all_points++;

        //                float point_dist;
        //                bool in_direction;
        //                if (is_reverse)
        //                {
        //                    in_direction = (pt.x < -REAR_OVERHANG);
        //                    point_dist = -pt.x - REAR_OVERHANG;
        //                }
        //                else
        //                {
        //                    in_direction = (pt.x > FRONT_BUMPER_OFFSET);
        //                    point_dist = pt.x - FRONT_BUMPER_OFFSET;
        //                }

        //                if (in_direction && std::abs(pt.y) <= lateral_threshold)
        //                {
        //                    if (total_points < SafetyOutputData::MAX_VALID_OBSTACLES)
        //                    {
        //                        safety_output_data_.valid_point_x[total_points] = pt.x;
        //                        safety_output_data_.valid_point_y[total_points] = pt.y;
        //                    }

        //                    total_points++;
        //                    sum_x += pt.x;
        //                    x_values.push_back(pt.x);

        //                    if (point_dist < min_obs_dist)
        //                    {
        //                        min_obs_dist = point_dist;
        //                        min_obs_signed_x = pt.x;
        //                        min_obs_y = pt.y;
        //                    }

        //                    if (point_dist < min_dist)
        //                    {
        //                        min_dist = point_dist;
        //                        min_signed_x = pt.x;
        //                        min_y = pt.y;
        //                    }

        //                    has_valid_point = true;
        //                }
        //            }

        //            // 该障碍物有满足阈值的边界点，存入 valid_obstacle 数组并计数
        //            if (has_valid_point)
        //            {
        //                if (total_obs < SafetyOutputData::MAX_VALID_OBSTACLES)
        //                {
        //                    safety_output_data_.valid_obstacle_x[total_obs] = min_obs_signed_x;
        //                    safety_output_data_.valid_obstacle_y[total_obs] = min_obs_y;
        //                }
        //                total_obs++;
        //            }
        //        }
        //    }

           float avg_x = 0.0f;
           float std_x = 0.0f;
           if (total_points > 0) {
               avg_x = sum_x / total_points;
               float sq_sum = 0.0f;
               for (float x : x_values) {
                   sq_sum += (x - avg_x) * (x - avg_x);
               }
               std_x = std::sqrt(sq_sum / total_points);
           }
           
           safety_output_data_.obstacle_count = total_obs;
           safety_output_data_.valid_point_count = total_points;
           safety_output_data_.total_obstacle_count = all_obstacles;
           safety_output_data_.total_point_count = all_points;
           safety_output_data_.min_obstacle_x = min_signed_x;
           safety_output_data_.min_obstacle_y = min_y;
           safety_output_data_.min_obstacle_collision_dist = min_dist;
           safety_output_data_.avg_obstacle_x = avg_x;
           safety_output_data_.std_obstacle_x = std_x;
           safety_output_data_.obstacle_data_valid = (total_obs > 0) ? 1 : 0;
           
           return min_dist;
       }


       /*************************************************
        * Function: UpdateAEBState
        * Description: 更新AEB状态（检查障碍物是否持续存在）
        * Return: true=保持AEB, false=退出AEB
       *************************************************/
       bool Safety::UpdateAEBState()
       {
           // 如果AEB未激活，直接返回false
           if (!aeb_active_) {
               return false;
           }
           
           // 1. 获取当前最小障碍物距离
           int gear = safety_input_data_.vehicle_base_info.ActualGear;
           float current_dist = GetMinObstacleDistance(gear);
           bool has_obstacle = (current_dist < 999.0f);
           
           // 2. 增加保持计数器
           // aeb_hold_counter_++;
           
           // // 3. 检查是否超过最大保持帧数
           // if (aeb_hold_counter_ > aeb_hold_frames_) {
           //     LOG(info) << "AEB退出: 超过最大保持帧数 " << aeb_hold_frames_;
           //     aeb_active_ = false;
           //     aeb_hold_counter_ = 0;
           //     aeb_hold_distance_ = 999.0f;
           //     aeb_clear_counter_ = 0;
           //     return false;
           // }
           
           // 4. 检查障碍物是否仍然存在
           if (has_obstacle) {
               // 障碍物仍然存在，重置清除计数器
               aeb_clear_counter_ = 0;
               
               // 检查障碍物是否远离（距离超过触发时的150%）
               bool is_far_away = (current_dist > aeb_hold_distance_ * aeb_distance_margin_);
               
               if (is_far_away) {
                //    LOG(info) << "AEB退出: 障碍物已远离 (当前=" << current_dist 
                //            << "m, 触发时=" << aeb_hold_distance_ << "m)";
                   aeb_active_ = false;
                   aeb_hold_counter_ = 0;
                   aeb_hold_distance_ = 999.0f;
                   aeb_clear_counter_ = 0;
                   return false;
               }
               
               // 障碍物仍然存在且未远离，保持AEB
            //    LOG(info) << "AEB保持中: 帧数=" << aeb_hold_counter_ 
            //            << ", 当前距离=" << current_dist 
            //            << ", 触发距离=" << aeb_hold_distance_;
               return true;
               
           } else {
               // 没有检测到障碍物，开始计数确认
               aeb_clear_counter_++;
               
               // 需要连续N帧确认障碍物消失
               if (aeb_clear_counter_ >= aeb_clear_confirm_frames_) {
                //    LOG(info) << "AEB退出: 障碍物已消失 (连续" 
                //            << aeb_clear_counter_ << "帧)";
                   aeb_active_ = false;
                   aeb_hold_counter_ = 0;
                   aeb_hold_distance_ = 999.0f;
                   aeb_clear_counter_ = 0;
                   return false;
               }
               
               // 还在确认中，保持AEB
               LOG(info) << "AEB保持: 等待障碍物消失确认 " 
                       << aeb_clear_counter_ << "/" << aeb_clear_confirm_frames_;
               return true;
           }
       }


    }
}