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

            /*是否绕障中*/
            if((PlanTaskState::DRIVING_PROCESS ==  (PlanTaskState)stateInputData.planInfo.task_status)
            || (PlanTaskState::DRIVING_PAUSE ==  (PlanTaskState)stateInputData.planInfo.task_status))
            {
                if(PLAN_OBSTACLE_STOP == stateInputData.planInfo.primary_fault)
                {
                    state_output_data_.current_action_state = ActionState::OBSTACLE_STOP;
                }

                if (stateInputData.planInfo.plan_status.detour_flag || (stateInputData.is_temp_detour && PlanTaskState::DRIVING_PAUSE == (PlanTaskState)stateInputData.planInfo.task_status)){
                    // 进入绕障状态
                    if (!is_detouring) {
                        LOG(info) << "进入绕障模式";
                        is_detouring = true;
                        state_output_data_.current_plan_command = PlanCommand::PARK_AVOID_OBSTACLE;
                        state_output_data_.current_action_state = ActionState::DETOUR_OBST;
                    }
                } else {
                    // 退出绕障状态
                    state_output_data_.current_action_state = ActionState::AUTOMATIC_DRIVING;
                    if (is_detouring) {
                        LOG(info) << "退出绕障模式，恢复任务执行";
                        state_output_data_.current_plan_command = PlanCommand::START_TASK;
                        is_detouring = false;
                    }
                }
            }

            /*启动UI任务*/
            if (is_UIstart_task)
            {   
                m_UItask_delay_cnt++;
                is_finish_task = false; 
                state_output_data_.current_action_state = ActionState::WAITTING;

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
                        ShareData::GetInstance()->SetOutputData(state_output_data_);                        
                    }
                    return;
                }                  
            }
            // {   
            //     // m_UItask_delay_cnt++;
            //     is_finish_task = false; 
            //     state_output_data_.current_action_state = ActionState::WAITTING;
              
            //     is_UIstart_task = false;
                   
            //     LOG(info) << "启动UI轨迹跟踪任务"; 
            //     state_output_data_.current_plan_command = PlanCommand::START_TASK; 
            //     state_output_data_.current_action_state = ActionState::AUTOMATIC_DRIVING;
            //     ShareData::GetInstance()->SetOutputData(state_output_data_);
            //     // state_output_data_.current_plan_command = PlanCommand::RESEVER;
            //     Cdecision_GCI::GetInstance()->PublishDecision2PlanTaskTriggerMsg(ShareData::GetInstance()->PackDecision2PlanTaskTriggerMsg());
                   
                                
            // }

            // if(stateInputData.planInfo.primary_fault == 1 
            //     ||  stateInputData.planInfo.primary_fault == 2
            //     ||  stateInputData.planInfo.primary_fault == 3
            //     ||  stateInputData.planInfo.primary_fault == 4 )
            if(stateInputData.is_agreed_exception)
            {
                is_UIstart_task = true;
                is_finish_task = true;
                LOG(info) << "规划失败，退出UI轨迹跟踪任务！！";
                return;
            }


            if ((DriverMode::LocalAutomation == stateInputData.current_drive_mode) || (DriverMode::Simulate == stateInputData.current_drive_mode))
            {
                if (stateInputData.is_emerg_fault || stateInputData.is_general_fault)
                {
                    state_output_data_.current_action_state = ActionState::FAULT_STOP;
                }
                else if (19 == stateInputData.planInfo.primary_fault)
                {
                    state_output_data_.current_action_state = ActionState::OBSTACLE_STOP;
                }
                else if (0x04 == stateInputData.brake_measure)
                {
                    state_output_data_.current_action_state = ActionState::AEB_BRAKE_SAFE;
                }    
                else if (0x08 == stateInputData.brake_measure)
                {
                    state_output_data_.current_action_state = ActionState::AEB_STOP;
                } 
                else
                {
                    state_output_data_.current_action_state = ActionState::AUTOMATIC_DRIVING;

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
                state_output_data_.current_plan_command = PlanCommand::CLOSE_TASK;  
                is_UIstart_task = true;
                is_finish_task = true;
                LOG(info) << "退出UI轨迹跟踪任务！！";
            }
            
            setActionState(state_output_data_.current_action_state);
            ShareData::GetInstance()->SetOutputData(state_output_data_);
        }

        bool UITrackTask::IsFinishTask()
        {
            return is_finish_task;
        }

    }
}