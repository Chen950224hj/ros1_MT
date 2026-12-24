#include "ui_track_task.h"
#include "../decider_constant/decider_constant.h"
#include "../gci/datastream_gci.h"

#define PLAN_OBSTACLE_STOP  19


namespace zpollo
{
    namespace decider
    {

        UITrackTask::UITrackTask()
        {
        }

        int UITrackTask::getTaskType()
        {
            return DeciderConstant::UI_TRACK_TASK;
        }


        void UITrackTask::SwitchTaskState()
        {
            static uint16 m_UItask_delay_cnt = 0;

            ShareData::GetInstance()->SetStateInputData();
            ShareData::GetInstance()->GetInputData(stateInputData);

            ShareData::GetInstance()->GetOutputData(state_output_data_);

            /*启动UI任务*/
            if (is_UIstart_task)
            {   
                m_UItask_delay_cnt++;
                is_finish_task = false; 
                state_output_data_.current_action_state = ActionState::WAITTING;
                state_output_data_.current_state_code.parentCode = (UINT32)ParentState::NONE;
                state_output_data_.current_state_code.subCode = NT_STANDBY;

                if(m_UItask_delay_cnt > 4)
                {
                    is_UIstart_task = false;
                    m_UItask_delay_cnt = 0;    
                }
                else
                {
                    if(1 == m_UItask_delay_cnt )
                    {
                        // LOG(info) << "启动UI轨迹跟踪任务"; 
                        state_output_data_.current_plan_command = PlanCommand::SEND_TASK;
                        
                    }
                    if (2 == m_UItask_delay_cnt)
                    {
                        LOG(info) << "发送UI轨迹跟踪任务"; 
                        Cdecision_GCI::GetInstance()->PublishDecision2PlanTaskTriggerMsg(ShareData::GetInstance()->PackDecision2PlanTaskTriggerMsg());
                    }
                    if (3 == m_UItask_delay_cnt)
                    {
                        LOG(info) << "开启UI轨迹跟踪任务"; 
                        state_output_data_.current_plan_command = PlanCommand::START_TASK;
                        state_output_data_.current_action_state = ActionState::AUTOMATIC_DRIVING;
                        state_output_data_.current_state_code.parentCode = (UINT32)ParentState::LOAD;
                        state_output_data_.current_state_code.subCode = DS_ENTRY_GO;
                        ShareData::GetInstance()->SetOutputData(state_output_data_);                        
                    }
                    return;
                }                  
            }

            if(stateInputData.is_agreed_exception)
            {
                is_UIstart_task = true;
                is_finish_task = true;
                LOG(info) << "规划失败，退出UI轨迹跟踪任务！！";
                state_output_data_.current_state_code.parentCode = (UINT32)ParentState::NONE;
                state_output_data_.current_plan_command = PlanCommand::CLOSE_TASK; 
                return;
            }

            if ((DriverMode::LocalAutomation == stateInputData.current_drive_mode) || (DriverMode::Simulate == stateInputData.current_drive_mode))
            {
                /*严重故障停车*/
                if (stateInputData.is_emerg_fault)
                {
                    // LOG(info) << "严重故障停车";
                    state_output_data_.current_action_state = ActionState::FAULT_STOP;
                    state_output_data_.current_state_code.parentCode = (UINT32)ParentState::ABNORMAL;
                    state_output_data_.current_state_code.subCode    = AbnSub::AS_FAULT_SEVERE;
                    state_output_data_.current_plan_command = PlanCommand::EMERG_PARK;
                }
                /*一般故障停车*/
                else if (stateInputData.is_general_fault)
                {
                    // LOG(info) << "一般故障停车";
                    state_output_data_.current_action_state = ActionState::FAULT_STOP;
                    state_output_data_.current_state_code.parentCode = (UINT32)ParentState::ABNORMAL;
                    state_output_data_.current_state_code.subCode    = AbnSub::AS_FAULT_GENERAL;
                    state_output_data_.current_plan_command = PlanCommand::SAFE_PARK;
                }
                /*障碍物停车*/
                else if (PLAN_OBSTACLE_STOP == stateInputData.planInfo.primary_fault)
                {
                    // LOG(info) << "障碍物停车";
                    state_output_data_.current_action_state = ActionState::OBSTACLE_STOP;
                    state_output_data_.current_state_code.parentCode = (UINT32)ParentState::ABNORMAL;
                    state_output_data_.current_state_code.subCode    = AbnSub::AS_OBSTACLE_STOP;
                }
                /*AEB停车*/
                else if (stateInputData.is_aeb_triggered)
                {
                    state_output_data_.current_action_state = ActionState::AEB_STOP;
                    state_output_data_.current_state_code.parentCode = (UINT32)ParentState::ABNORMAL;
                    state_output_data_.current_state_code.subCode    = AbnSub::AS_AEB_STOP;
                    state_output_data_.current_plan_command = PlanCommand::EMERG_PARK;
                }
                /*绕障行驶*/
                else if (stateInputData.planInfo.plan_status.detour_flag
                    || (stateInputData.is_temp_detour
                        && PlanTaskState::DRIVING_PAUSE == (PlanTaskState)stateInputData.planInfo.task_status))
                {
                    if (!is_detouring)
                    {
                        LOG(info) << "进入绕障模式";
                        is_detouring = true;
                    }

                    state_output_data_.current_action_state = ActionState::DETOUR_OBST;
                    state_output_data_.current_state_code.parentCode = (UINT32)ParentState::COOP;
                    state_output_data_.current_state_code.subCode    = CoopSub::CO_AVOID_ROUTE;
                    state_output_data_.current_plan_command = PlanCommand::PARK_AVOID_OBSTACLE;
                }
                // else if (0x04 == stateInputData.brake_measure)
                // {
                //     state_output_data_.current_action_state = ActionState::AEB_BRAKE_SAFE;
                //     state_output_data_.current_state_code.parentCode = (UINT32)ParentState::NONE;
                //     state_output_data_.current_state_code.subCode    = NT_STANDBY;
                // }    
                // else if (0x08 == stateInputData.brake_measure)
                // {
                //     state_output_data_.current_action_state = ActionState::AEB_BRAKE_EMERG;
                //     state_output_data_.current_state_code.parentCode = (UINT32)ParentState::NONE;
                //     state_output_data_.current_state_code.subCode    = NT_STANDBY;
                // }
                else
                {
                    if (is_detouring)
                    {
                        LOG(info) << "退出绕障模式，恢复任务执行";
                        is_detouring = false;
                        state_output_data_.current_plan_command = PlanCommand::START_TASK;
                    }

                    state_output_data_.current_action_state = ActionState::AUTOMATIC_DRIVING;
                    state_output_data_.current_state_code.parentCode = (UINT32)ParentState::LOAD;
                    state_output_data_.current_state_code.subCode    = DS_ENTRY_GO;

                    if (stateInputData.is_traj_end && (state_output_data_.current_plan_command != PlanCommand::SEND_TASK))
                    {
                        state_output_data_.current_action_state = ActionState::ARRIVE_DESTINATION;
                        state_output_data_.current_plan_command = PlanCommand::CLOSE_TASK;  
                        is_UIstart_task = true;
                        is_finish_task = true;
                        LOG(info) << "UI轨迹跟踪任务完成！！";
                    }
                }
            }
            else
            {
                state_output_data_.current_action_state = ActionState::NOT_AUTO_CONTROL;
                state_output_data_.current_state_code.parentCode = (UINT32)ParentState::NONE;
                state_output_data_.current_state_code.subCode    = NT_MANUAL_DRIVE;
                state_output_data_.current_plan_command = PlanCommand::CLOSE_TASK;  
                is_UIstart_task = true;
                is_finish_task = true;
                LOG(info) << "退出UI轨迹跟踪任务！！";
            }
            
            state_output_data_.current_state_code.code = encodeState(
                (ParentState)state_output_data_.current_state_code.parentCode,
                state_output_data_.current_state_code.subCode);

            setActionState(state_output_data_.current_action_state);
            ShareData::GetInstance()->SetOutputData(state_output_data_);
        }

        bool UITrackTask::IsFinishTask()
        {
            return is_finish_task;
        }

    }
}