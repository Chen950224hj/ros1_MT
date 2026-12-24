#include "dispatch_task.h"
#include "../gci/datastream_gci.h"

#define PLAN_OBSTACLE_STOP  19

namespace zpollo
{
    namespace decider
    {

        DispatchTask::DispatchTask()
        : m_cur_plan_cmd{ PlanCommand::CLOSE_TASK }
        , m_cur{ ParentState::NONE, NT_MANUAL_DRIVE}   /*上电初始：无任务-人工*/
        , m_saved{ ParentState::NONE, NT_MANUAL_DRIVE}
        {
        }
        

        int DispatchTask::getTaskType()
        {
            return DeciderConstant::DISPATCH_TASK;
        }

        /*循环体 */
        void DispatchTask::SwitchTaskState()
        {            
            ShareData::GetInstance()->SetStateInputData();        
            ShareData::GetInstance()->GetInputData(stateInputData);

            ShareData::GetInstance()->GetOutputData(state_output_data_);

            /*切人工优先：无论当前处于异常/行为/任务任何状态，一律发 CLOSE_TASK(9) 并结束任务*/
            // if (DriverMode::ManualWork == stateInputData.current_drive_mode)
            // {
            //     LOG(info) << "切人工驾驶，退出调度任务，下发关闭任务指令！";
            //     taskOverResume();
            //     setActionState(ActionState::NOT_AUTO_CONTROL);
            //     ShareData::GetInstance()->SetOutputData(state_output_data_);
            //     return;
            // }

            int task_num = stateInputData.dispatch_task.action_number;

            if(IsAutoDriveMode())
            {
                if (stateInputData.dispatch_task.action_data.empty())
                {
                    return;
                }

                if (m_sub_task_seq >= (int)stateInputData.dispatch_task.action_data.size())
                {
                    m_sub_task_seq = 0;
                }
                
                m_cur.parent = (ParentState)stateInputData.dispatch_task.state_type;
                m_cur.sub = (UINT32)stateInputData.dispatch_task.action_data[m_sub_task_seq].sub_state_type;
                detect(m_cur);

                /*当前子任务完成后*/
                if(stateInputData.planInfo.current_sub_task_index == stateInputData.planInfo.finished_sub_task_index
                    && stateInputData.planInfo.current_sub_task_index != -1)
                {
                    if(DS_ENTRY_GO == m_cur.sub)
                    {
                        m_cur.sub = DS_ENTRY_ARRIVE;
                    }

                    if(DS_QUEUE_GO == m_cur.sub)
                    {
                        m_cur.sub = DS_QUEUE_ARRIVE;
                    }

                    if(DS_NEXT_QUEUE_GO == m_cur.sub)
                    {
                        m_cur.sub = DS_NEXT_QUEUE_ARR;
                    }

                    if(DS_POINT_GO == m_cur.sub)
                    {
                        m_cur.sub = DS_POINT_ARRIVE;
                    }

                    if(DS_EXIT_GO == m_cur.sub)
                    {
                        m_cur.sub = DS_EXIT_ARRIVE;
                    }
                    /*子任务计数值递+*/  
                    m_sub_task_seq++;
                }

                if (m_sub_task_seq >= (int)stateInputData.dispatch_task.action_data.size())
                {
                    m_sub_task_seq = stateInputData.dispatch_task.action_data.size() - 1;
                }

                currentOutput();
            }
            else
            {
                LOG(info) << "人工接管，结束调度任务！";
                taskOverResume();                
                return;
            }  
        }

        bool DispatchTask::IsAutoDriveMode()
        {
            return (DriverMode::RemoteAutomation == stateInputData.current_drive_mode)
                || (DriverMode::Simulate == stateInputData.current_drive_mode);
        }

        // 检测入口：核心判定
        bool DispatchTask::detect(const TruckState& target)
        {
            /*1. 卸料任务：卸载过程不响应调度任务、调度指令、异常指令*/
            if(checkDumpOpState()) 
            {
                currentOutput();
                return true; 
            } 
            
            /*2. 安全类异常：无条件抢占，保存上下文*/
            if(checkSafetyAbnormal())
            {
                // LOG(info) << "安全类异常：无条件抢占，保存上下文";
                currentOutput();
                return true;
            }

            /*3. 调度类指令(任务废止/任务暂停/紧急停车)，任务暂停/紧急停车保存上下文*/
            if(checkDispatchCommand())
            {
                // if(TaskCmd::RESEVER == stateInputData.schedulingCmd)
                // {
                //     currentOutput();
                //     return true;
                // }
                // LOG(info) << "调度类指令：保存上下文";
                currentOutput();
                return true;
            }

            /*4. 指令解除、异常消除后，状态复位*/
            if(stateResume())
            {
                currentOutput();
                return true;
            }

            /*5. 行驶任务执行*/
            if(checkDriveTaskState()) 
            {
                // if(m_has_sent_true || m_has_sent_false)
                // {
                //     m_has_sent_true = false;
                //     m_has_sent_false = false;
                // }
                // LOG(info) << "行驶任务执行";
                currentOutput();
                return true;
            }

            /*6. 装载任务执行*/
            if(checkLoadTaskState()) 
            {
                currentOutput();
                return true;
            }

            return false;
        }
        
        /*是否处于卸载作业(卸料任务)*/
        bool DispatchTask::checkDumpOpState()
        {
            // if (ParentState::DUMP_OP != m_cur.parent)
            // {
            //     is_start_dump = false;
            //     return false;
            // }

            if( 11 != stateInputData.dispatch_task.action_data[0].sub_state_type)
            {
                is_start_dump = false;
                return false;

            }
            else
            {
                is_start_dump = true;
            }

            uint16 wagon_status = stateInputData.vehicle_base_info.wagon_status;
            switch (wagon_status)
            {
                case 1:
                    m_cur.sub = OS_LIFT_START;    /*车斗正在上升*/
                    break;
                case 2:
                    m_cur.sub = OS_LIFTING;       /*车斗到达最高位置*/
                    break;
                case 3:
                    m_cur.sub = OS_LIFT_MAX;      /*带斗行驶中*/
                    break;
                case 4:
                    m_cur.sub = OS_DESCENDING;    /*车斗正在下降*/
                    break;
                default:
                    ROS_WARN("wagon_status = %d", static_cast<int>(wagon_status));
                    break;
            }

            /*卸料完成*/
            if (stateInputData.is_finish_dump)
            {
                m_cur.sub = OS_DUMP_DONE;
                is_start_dump = false;
                 Cdecision_GCI::GetInstance()->PublishTruckAckMsg(ShareData::GetInstance()->PackTruckAckMsg(AckType::TASK, 0));
                
            }

            return true;
        }


        // 安全类异常：可无条件抢占
        bool DispatchTask::checkSafetyAbnormal() 
        {
            /*严重故障停车*/
            if(stateInputData.is_emerg_fault)
            {                
                if(m_severe_fault_stop_flag)
                {
                    m_saved = m_cur;/*保存异常前的状态*/
                    m_severe_fault_stop_flag = false; 
                }
                m_in_abnormal = true;
                m_cur.parent = ParentState::ABNORMAL;
                m_cur.sub = AS_FAULT_SEVERE;
                m_cur_plan_cmd = PlanCommand::EMERG_PARK;
                state_output_data_.current_action_state = ActionState::FAULT_STOP;
                
                return true;
            }

            /*一般故障停车*/

            if(stateInputData.is_general_fault)
            {
                if(m_general_fault_stop_flag)
                {
                    m_saved = m_cur;/*保存异常前的状态*/
                    m_general_fault_stop_flag = false; 
                }
                m_in_abnormal = true;
                m_cur.parent = ParentState::ABNORMAL;
                m_cur.sub = AS_FAULT_GENERAL;
                m_cur_plan_cmd = PlanCommand::SAFE_PARK;
                state_output_data_.current_action_state = ActionState::FAULT_STOP;

                return true;
            }

            return false;
        }

        // 调度类指令
        bool DispatchTask::checkDispatchCommand() 
        {
            /*调度任务废止*/
            if(TaskCmd::TASK_ABOLISH == stateInputData.schedulingCmd)
            {
                m_cur.parent = ParentState::COMMAND;
                m_cur.sub = CS_TASK_ABORT;

                if(stateInputData.is_vehicle_motionless)
                {
                    LOG(info) << "调度任务已废止！";

                    taskOverResume();

                    Cdecision_GCI::GetInstance()->PublishTruckAckMsg(ShareData::GetInstance()->PackTruckAckMsg(AckType::CMD, 0));
                }                

                return true;
            }

            /*调度任务暂停*/
            if(TaskCmd::TASK_PAUSE == stateInputData.schedulingCmd)
            {
                if(m_task_pause_flag)
                {
                    m_saved = m_cur;/*保存异常前的状态*/
                    m_task_pause_flag = false; // 关闭标记
                }
                m_cur.parent = ParentState::COMMAND;
                m_cur.sub = CS_TASK_PAUSE;
                m_cur_plan_cmd = PlanCommand::SAFE_PARK;
                m_in_abnormal = true;

                if(stateInputData.is_vehicle_motionless)
                {
                    LOG(info) << "调度任务已暂停！";
                    if(is_reply_ack)
                    {
                        Cdecision_GCI::GetInstance()->PublishTruckAckMsg(ShareData::GetInstance()->PackTruckAckMsg(AckType::CMD, 0));
                        is_reply_ack = false; // 关闭标记
                    }
                    
                }   

                return true;
            }

            /*调度紧急停车*/

            if(TaskCmd::EMERG_STOP == stateInputData.schedulingCmd)
            {
                if(m_emerg_stop_flag)
                {
                    m_saved = m_cur;/*保存异常前的状态*/
                    m_emerg_stop_flag = false; // 关闭标记
                }
                m_cur.parent = ParentState::COMMAND;
                m_cur.sub = CS_EMERGENCY_STOP;
                m_cur_plan_cmd = PlanCommand::EMERG_PARK;
                m_in_abnormal = true;

                if(stateInputData.is_vehicle_motionless)
                {
                    LOG(info) << "已调度紧急停车！";
                    if(is_reply_ack)
                    {
                        Cdecision_GCI::GetInstance()->PublishTruckAckMsg(ShareData::GetInstance()->PackTruckAckMsg(AckType::CMD, 0));
                        is_reply_ack = false; // 关闭标记
                    }
                }  
                
                return true;
            }

            return false;
        }

        /*行为类(超车/绕障/跟车/避让)*/
        bool DispatchTask::checkMultiVehicleBehavior() 
        {

            if(stateInputData.is_temp_over_taking)
            {
                m_pending_overtake = true;
            }

            /*调度绕障：brain_detour 触发进入，规划 detour_flag=false 触发退出*/
            if(stateInputData.is_temp_detour)
            {
                if(!m_is_detouring)
                {
                    LOG(info) << "进入绕障模式";
                    m_detour_confirm = false;
                }
                m_is_detouring = true;
            }

            if(m_is_detouring)
            {
                /*规划已反馈正在执行绕障*/
                if(stateInputData.planInfo.plan_status.detour_flag)
                {
                    m_detour_confirm = true;
                }
                /*规划已确认执行过绕障，且不再上报绕障；或调度已撤销绕障且规划未在执行，则绕障结束*/
                else if(m_detour_confirm || !stateInputData.is_temp_detour)
                {
                    LOG(info) << "绕障结束，恢复任务执行";
                    m_is_detouring = false;
                    m_detour_confirm = false;
                    m_cur.parent = ParentState::LOAD;
                    m_cur.sub = DS_ENTRY_GO;
                    m_cur_plan_cmd = PlanCommand::START_TASK;
                    state_output_data_.current_action_state = ActionState::AUTOMATIC_DRIVING;
                    return true;
                }

                if(m_is_detouring)
                {
                    m_cur.parent = ParentState::COOP;
                    m_cur.sub = CO_AVOID_ROUTE;
                    m_cur_plan_cmd = PlanCommand::PARK_AVOID_OBSTACLE;
                    state_output_data_.current_action_state = ActionState::DETOUR_OBST;
                    return true;
                }
            }

            /*避让停车*/
            if(stateInputData.planInfo.plan_status.meet_flag)
            {
                m_cur.parent = ParentState::COOP;
                m_cur.sub = CO_YIELD_STOP;   
                return true;
            }

            /*跟车停车*/
            if(stateInputData.planInfo.plan_status.car_following_model)
            {
                m_cur.parent = ParentState::COOP;
                m_cur.sub = CO_FOLLOW_STOP;
                return true;
            }

            /*跟车行驶 待定义*/
            // if(stateInputData.planInfo.plan_status.car_following_model)
            // {
            //     m_cur.parent = ParentState::COOP;
            //     m_cur.sub = CO_FOLLOW_DRIVE;
            //     return true;
            // }   

            /*强行超车*/
            if(m_pending_overtake)
            {
                if(stateInputData.planInfo.plan_status.overtaking_flag)
                {
                    m_cur.parent = ParentState::COOP;
                    m_cur.sub = CO_OVERTAKE;
                    m_pending_overtake = false;
                    return true;
                }
            }

            /*障碍物停车：无绕障/避让/跟车/超车行为时保持停障，等待调度绕障指令*/
            if(PLAN_OBSTACLE_STOP == stateInputData.planInfo.primary_fault)
            {
                m_cur.parent = ParentState::ABNORMAL;
                m_cur.sub = AS_OBSTACLE_STOP;
                state_output_data_.current_action_state = ActionState::OBSTACLE_STOP;
                return true;
            }

            return false;
        }

        // 指令解除、行为类结束、异常消除后状态复位
        bool DispatchTask::stateResume() 
        {
        
            if (stateInputData.is_aeb_triggered)
            {
		return false;
            } 
            /*仅真正的安全异常(严重故障/一般故障)才恢复；障碍物停车/AEB停车由行为分支自行管理*/
            if(!m_in_abnormal)
            {
                return false;
            }
            m_in_abnormal = false;
            { 
                safetyAbnormalResume();
                m_cur = m_saved;
                m_cur_plan_cmd = PlanCommand::CONTINUE_TASK;
                return true;
            }

            return false;
        }
        

        bool DispatchTask::checkDriveTaskState() 
        {
            /*AEB停车(行为类)：独立于规划任务状态判定，保证任何阶段触发AEB都能被上报并保持停车*/
            if(stateInputData.is_aeb_triggered)
            {
            	if(m_aeb_stop_flag)
            	{
            	   m_saved = m_cur;
            	   m_aeb_stop_flag =false;
            	}
            	m_in_abnormal = true;
                m_cur.parent = ParentState::ABNORMAL;
                m_cur.sub = AS_AEB_STOP;
                m_cur_plan_cmd = PlanCommand::EMERG_PARK;
                state_output_data_.current_action_state = ActionState::AEB_STOP;
                return true;
            }

            bool in_drive_parent = (m_cur.parent >= ParentState::LOAD && m_cur.parent <= ParentState::AVOID_BLAST);

            /*绕障进行中：本任务内 parent 会切到 COOP，需单独放行以便持续触发/退出判断*/
            if(m_is_detouring || in_drive_parent)
            {
                if((PlanTaskState::DRIVING_PROCESS ==  (PlanTaskState)stateInputData.planInfo.task_status)
                    || (PlanTaskState::DRIVING_PAUSE ==  (PlanTaskState)stateInputData.planInfo.task_status))
                {
                    if(checkMultiVehicleBehavior())
                    {
                        return true;
                    }
                    
                }
                if(!m_is_detouring
                    && (PlanTaskState::TASK_NOT_START == (PlanTaskState)stateInputData.planInfo.task_status 
                    || PlanTaskState::TASK_FINISH == (PlanTaskState)stateInputData.planInfo.task_status))
                {
                    
                    if(m_send_task_flag)
                    {
                        if(0 == m_seq_cnt)
                        {
                            LOG(info) << "清零规划命令";
                            m_cur_plan_cmd = PlanCommand::SEND_TASK;   /* 必须走 m_cur_plan_cmd，否则被 currentOutput 覆盖 */
                        }
                        m_seq_cnt++;
                        if(2 == m_seq_cnt)
                        {
                            LOG(info) << "下发规划任务";
                            Cdecision_GCI::GetInstance()->PublishDecision2PlanTaskTriggerMsg(
                                ShareData::GetInstance()->PackDecision2PlanTaskTriggerMsg());
                        }
                        if(3 == m_seq_cnt)
                        {
                            m_seq_cnt = 0;
                            m_send_task_flag = false;
                        }
                    }
                    else
                    {
                        m_seq_cnt = 0;
                    }

                    if((stateInputData.dispatch_task.task_id == stateInputData.planInfo.task_id) 
                        && !stateInputData.planInfo.task_id.empty())
                    {
                        m_cur_plan_cmd = PlanCommand::START_TASK;

                        if(stateInputData.is_traj_end)
                        {
                            LOG(info) << "完成调度任务！";      
                            
                            taskOverResume();
                             
                            Cdecision_GCI::GetInstance()->PublishTruckAckMsg(ShareData::GetInstance()->PackTruckAckMsg(AckType::TASK, 0));
                        }
                    } 
 
                }

                /*挡墙检测模块不涉及状态变更，挪到sharedata文件中*/
                if(PlanTaskState::DRIVING_PROCESS == (PlanTaskState)stateInputData.planInfo.task_status)
                {
                    int action_number = stateInputData.dispatch_task.action_number;
                    bool should_send_true = false;
                    bool should_send_false = false;
                    bool should_send_false_1 = false;
                    bool should_send_true_3 = false;
                    bool should_send_false_3 = false;
                    int actual_gear = stateInputData.vehicle_base_info.ActualGear;
                    Paras para = ShareData::GetParaInputData();
                    float64 wall_detect_start_dis = para.threshold.WallDetectStartDist;
                    float64 wall_detect_stop_dis = para.threshold.WallDetectStopDist;

                    for (int i = 0; i < action_number; i++)
                    {
                        const auto& action_data = stateInputData.dispatch_task.action_data[i];
                        if (action_data.extra_commands.empty())
                        {
                            ROS_WARN("Action[%d] has no extra_commands", i);
                            continue;
                        }
                        // const auto& unload_spaces = action_data.unload_spaces;

                        // if (unload_spaces.empty())
                        // {
                        //     ROS_DEBUG("Action[%d] has no unload spaces", i);
                        //     continue;
                        // }
                        // if (unload_spaces.size() < 4)
                        // {
                        //     ROS_WARN("Action[%d] has only %zu unload spaces, need at least 4",
                        //             i, unload_spaces.size());
                        //     continue;
                        // }
                        // if (action_data.extra_commands.empty())
                        // {
                        //     ROS_WARN("Action[%d] has no extra_commands", i);
                        //     continue;
                        // }

                        // double x1 = unload_spaces[0].x;
                        // double y1 = unload_spaces[0].y;
                        // double x2 = unload_spaces[1].x;
                        // double y2 = unload_spaces[1].y;
                        // double x3 = unload_spaces[2].x;
                        // double y3 = unload_spaces[2].y;
                        // double x4 = unload_spaces[3].x;
                        // double y4 = unload_spaces[3].y;                        
                        
                        // bool condition1 = (((int)action_data.extra_commands[0] == 1) && (stateInputData.planInfo.plan_status.goal_dis < 11.0f) && (stateInputData.planInfo.plan_status.goal_dis >= 2.0f) && (actual_gear == 2));
                        bool condition1 = (((int)action_data.extra_commands[0] == 1) && (stateInputData.planInfo.plan_status.goal_dis < wall_detect_start_dis) && (stateInputData.planInfo.plan_status.goal_dis >= wall_detect_stop_dis) && (actual_gear == 2));
                        bool condition2 = (((int)action_data.extra_commands[0] == 2) && (stateInputData.planInfo.plan_status.travelled_distance > 6.0f));

                        // bool condition3 = (((int)action_data.extra_commands[0] == 1) && (stateInputData.planInfo.plan_status.goal_dis < 2.0f) && (actual_gear == 2));
                        bool condition3 = (((int)action_data.extra_commands[0] == 1) && (stateInputData.planInfo.plan_status.goal_dis < wall_detect_stop_dis) && (actual_gear == 2));

                        /*额外操作指令3：进入触发条件(距离区间内触发一次)，及关闭条件(越过停车距离后关闭一次)*/
                        bool condition3_true  = (((int)action_data.extra_commands[0] == 3) && (stateInputData.planInfo.plan_status.goal_dis < wall_detect_start_dis) && (stateInputData.planInfo.plan_status.goal_dis >= wall_detect_stop_dis) && (actual_gear == 2));
                        bool condition3_false = (((int)action_data.extra_commands[0] == 3) && (stateInputData.planInfo.plan_status.goal_dis < wall_detect_stop_dis) && (actual_gear == 2));

                        if(condition1)
                        {
                            should_send_true = true;
                            break;
                        }
                        
                        if(condition2)
                        {
                            should_send_false = true;
                            break;
                        }

                        if(condition3)
                        {
                            should_send_false_1 = true;
                            break;
                        }

                        if(condition3_true)
                        {
                            should_send_true_3 = true;
                            break;
                        }

                        if(condition3_false)
                        {
                            should_send_false_3 = true;
                            break;
                        }
                    } 
                    
                    if (should_send_true && !m_has_sent_true)
                    {
                        Cdecision_GCI::GetInstance()->PublishDecision2PerceptMsg(ShareData::GetInstance()->PackDecision2PerceptMsg(1));
                        m_has_sent_true = true;
                        m_has_sent_false = false;
                        m_has_sent_false_1 = false;
                    }

                    if (should_send_false_1 && !m_has_sent_false_1)
                    {
                        Cdecision_GCI::GetInstance()->PublishDecision2PerceptMsg(ShareData::GetInstance()->PackDecision2PerceptMsg(0));
                        m_has_sent_false_1 = true;
                        m_has_sent_true = false;
                        m_has_sent_false = false;
                    }

                    if (should_send_false && !m_has_sent_false)
                    {
                        Cdecision_GCI::GetInstance()->PublishDecision2PerceptMsg(ShareData::GetInstance()->PackDecision2PerceptMsg(0));
                        m_has_sent_false = true;
                        m_has_sent_true = false;
                        m_has_sent_false_1 = false;
                    }

                    /*额外操作指令3：进入触发一次、关闭触发一次(独立成对，不受其它指令复位影响)*/
                    if (should_send_true_3 && !m_has_sent_true_3)
                    {
                        Cdecision_GCI::GetInstance()->PublishDecision2PerceptMsg(ShareData::GetInstance()->PackDecision2PerceptMsg(1));
                        m_has_sent_true_3 = true;
                        m_has_sent_false_3 = false;
                    }

                    if (should_send_false_3 && !m_has_sent_false_3)
                    {
                        Cdecision_GCI::GetInstance()->PublishDecision2PerceptMsg(ShareData::GetInstance()->PackDecision2PerceptMsg(0));
                        m_has_sent_false_3 = true;
                        m_has_sent_true_3 = false;
                    }
 
                }

                return true;
            }

            return false;
        }


        bool DispatchTask::checkLoadTaskState() 
        {   
            /*装载任务*/
            if(ParentState::LOAD == (ParentState)stateInputData.dispatch_task.state_type)
            {
                if(OS_LOAD_START == stateInputData.dispatch_task.action_data[m_sub_task_seq].sub_state_type)
                {
                    m_cur.sub = OpSub::OS_LOAD_START;
                }

                if(OS_LOAD_DONE == stateInputData.dispatch_task.action_data[m_sub_task_seq].sub_state_type)
                {
                    m_cur.sub = OpSub::OS_LOAD_DONE;
                }

                return true;
            }

            return false;
        }
        
        void DispatchTask::currentOutput() 
        {
            m_cur.sub = (uint32_t)m_cur.sub;
            state_output_data_.current_state_code.code       = encodeState(m_cur.parent, m_cur.sub);
            state_output_data_.current_state_code.parentCode = UINT32(m_cur.parent);
            state_output_data_.current_state_code.subCode    = m_cur.sub;

            state_output_data_.current_plan_command = m_cur_plan_cmd;
            state_output_data_.is_start_dump = is_start_dump;
            ShareData::GetInstance()->SetOutputData(state_output_data_);
        }


        void DispatchTask::safetyAbnormalResume() 
        {
            /*异常标志位恢复*/
            m_severe_fault_stop_flag = true;
            m_general_fault_stop_flag = true;
            m_obstacle_stop_flag = true;
            m_aeb_stop_flag = true;

            /*调度指令标志位恢复*/
            m_task_pause_flag = true;
            m_emerg_stop_flag = true;
            
            /*ack标志位恢复*/
            is_reply_ack = true;

        }

        void DispatchTask::taskOverResume() 
        {
            m_cur.parent = ParentState::NONE;
            m_cur.sub = NT_STANDBY;
            m_cur_plan_cmd = PlanCommand::CLOSE_TASK;
                    
            is_finish_task = true;
            m_send_task_flag = true;
            m_sub_task_seq = 0;
            m_pending_detour = false;
            m_pending_overtake = false;
            m_is_detouring = false;
            m_detour_confirm = false;
            is_start_dump = false;
            m_has_sent_true_3 = false;
            m_has_sent_false_3 = false;

            
            currentOutput();
        }

        bool DispatchTask::IsFinishTask()
        {
            return is_finish_task;
        }

    }
}
