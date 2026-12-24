#include "ui_track_task.h"
#include "../decider_constant/decider_constant.h"
#include "../gci/datastream_gci.h"

#define PLAN_OBSTACLE_STOP  19


namespace zpollo
{
    namespace decider
    {

        UITrackTask::UITrackTask()
            : m_cur_plan_cmd{ PlanCommand::CLOSE_TASK }
            , m_cur{ ParentState::NONE, NT_MANUAL_DRIVE }
            , m_saved{ ParentState::NONE, NT_MANUAL_DRIVE }
        {
        }

        int UITrackTask::getTaskType()
        {
            return DeciderConstant::UI_TRACK_TASK;
        }

        /*启动UI任务：清任务->下发任务->开启任务的固定时序*/
        bool UITrackTask::startUITask()
        {
            static uint16 m_UItask_delay_cnt = 0;

            m_UItask_delay_cnt++;
            is_finish_task = false;
            state_output_data_.current_action_state = ActionState::WAITTING;
            m_cur.parent = ParentState::NONE;
            m_cur.sub = NT_STANDBY;

            if(m_UItask_delay_cnt > 4)
            {
                is_UIstart_task = false;
                m_UItask_delay_cnt = 0;
            }
            else
            {
                if(1 == m_UItask_delay_cnt)
                {
                    // LOG(info) << "启动UI轨迹跟踪任务";
                    m_cur_plan_cmd = PlanCommand::SEND_TASK;
                }
                if(2 == m_UItask_delay_cnt)
                {
                    LOG(info) << "发送UI轨迹跟踪任务";
                    Cdecision_GCI::GetInstance()->PublishDecision2PlanTaskTriggerMsg(ShareData::GetInstance()->PackDecision2PlanTaskTriggerMsg());
                }
                if(3 == m_UItask_delay_cnt)
                {
                    LOG(info) << "开启UI轨迹跟踪任务";
                    m_cur_plan_cmd = PlanCommand::START_TASK;
                    m_cur.parent = ParentState::LOAD;
                    m_cur.sub = DS_ENTRY_GO;
                    state_output_data_.current_action_state = ActionState::AUTOMATIC_DRIVING;
                }
                return true;
            }

            return false;
        }

        /*安全类异常：可无条件抢占，保存上下文*/
        bool UITrackTask::checkSafetyAbnormal()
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

        /*异常消除后状态复位：回到异常前的状态，并通知规划继续任务*/
        bool UITrackTask::stateResume()
        {
        
           if (stateInputData.is_aeb_triggered)
            {
		return false;
            }    
            
            if(!m_in_abnormal)
            {
                return false;
            }

            m_in_abnormal = false;
            safetyAbnormalResume();
            m_cur = m_saved;
            m_cur_plan_cmd = PlanCommand::CONTINUE_TASK;
            state_output_data_.current_action_state = ActionState::AUTOMATIC_DRIVING;
            return true;
        }

        void UITrackTask::safetyAbnormalResume()
        {
            /*异常标志位恢复*/
            m_severe_fault_stop_flag = true;
            m_general_fault_stop_flag = true;
            m_obstacle_stop_flag = true;
            m_aeb_stop_flag = true;
        }

        void UITrackTask::taskOverResume()
        {
            m_cur.parent = ParentState::NONE;
            m_cur.sub = NT_STANDBY;
            m_cur_plan_cmd = PlanCommand::CLOSE_TASK;
            is_UIstart_task = true;
            is_detouring = false;
            m_detour_confirm = false;
            is_finish_task = true;
        }

        void UITrackTask::currentOutput()
        {
            m_cur.sub = (uint32_t)m_cur.sub;
            state_output_data_.current_state_code.code       = encodeState(m_cur.parent, m_cur.sub);
            state_output_data_.current_state_code.parentCode = UINT32(m_cur.parent);
            state_output_data_.current_state_code.subCode    = m_cur.sub;

            state_output_data_.current_plan_command = m_cur_plan_cmd;
        }


        void UITrackTask::SwitchTaskState()
        {
            ShareData::GetInstance()->SetStateInputData();
            ShareData::GetInstance()->GetInputData(stateInputData);

            ShareData::GetInstance()->GetOutputData(state_output_data_);

            // /*切人工优先：无论当前处于异常/行为/任务任何状态，一律发 CLOSE_TASK(9) 并结束任务*/
            // if (DriverMode::ManualWork == stateInputData.current_drive_mode)
            // {
            //     LOG(info) << "切人工驾驶，退出UI轨迹跟踪任务，下发关闭任务指令！";
            //     taskOverResume();
            //     currentOutput();
            //     setActionState(ActionState::NOT_AUTO_CONTROL);
            //     ShareData::GetInstance()->SetOutputData(state_output_data_);
            //     return;
            // }

            /*启动UI任务*/
            if (is_UIstart_task)
            {
                if(!startUITask())
                {
                    state_output_data_.current_action_state = ActionState::WAITTING;
                }

                currentOutput();
                setActionState(state_output_data_.current_action_state);
                ShareData::GetInstance()->SetOutputData(state_output_data_);
                return;
            }

            if(stateInputData.is_agreed_exception)
            {
                LOG(info) << "规划失败，退出UI轨迹跟踪任务！！";
                taskOverResume();
                currentOutput();
                setActionState(ActionState::WAITTING);
                ShareData::GetInstance()->SetOutputData(state_output_data_);
                return;
            }

            /*1. 安全类异常：无条件抢占，保存上下文*/
            if(checkSafetyAbnormal())
            {
                currentOutput();
                setActionState(state_output_data_.current_action_state);
                ShareData::GetInstance()->SetOutputData(state_output_data_);
                return;
            }

            /*2. 异常消除后，状态复位*/
            if(stateResume())
            {
                currentOutput();
                setActionState(state_output_data_.current_action_state);
                ShareData::GetInstance()->SetOutputData(state_output_data_);
                return;
            }

            if ((DriverMode::LocalAutomation == stateInputData.current_drive_mode)
                || (DriverMode::RemoteAutomation == stateInputData.current_drive_mode)
                || (DriverMode::Simulate == stateInputData.current_drive_mode))
            {
                /*AEB停车(行为类)：最高优先的行为停车，抢占绕障/跟车等行为，但不再阻断任务推进*/
                if (stateInputData.is_aeb_triggered)
                {
		    if(m_aeb_stop_flag)
		    {
		    	   m_saved = m_cur;
		    	   m_aeb_stop_flag =false;
		    }
		    m_in_abnormal = true;
                    m_cur.parent = ParentState::ABNORMAL;
                    m_cur.sub    = AS_AEB_STOP;
                    m_cur_plan_cmd = PlanCommand::EMERG_PARK;
                    state_output_data_.current_action_state = ActionState::AEB_STOP;

                    currentOutput();
                    setActionState(state_output_data_.current_action_state);
                    ShareData::GetInstance()->SetOutputData(state_output_data_);
                    return;
                }

                /*调度绕障：brain_detour 触发进入，规划 detour_flag=false 触发退出*/
                if (stateInputData.is_temp_detour)
                {
                    if (!is_detouring)
                    {
                        LOG(info) << "进入绕障模式";
                        m_detour_confirm = false;
                    }
                    is_detouring = true;
                }

                if (is_detouring)
                {
                    if (stateInputData.planInfo.plan_status.detour_flag)
                    {
                        m_detour_confirm = true;
                    }
                    else if (m_detour_confirm || !stateInputData.is_temp_detour)
                    {
                        LOG(info) << "退出绕障模式，恢复任务执行";
                        is_detouring = false;
                        m_detour_confirm = false;
                    }
                }

                if (is_detouring)
                {
                    m_cur.parent = ParentState::COOP;
                    m_cur.sub    = CoopSub::CO_AVOID_ROUTE;
                    m_cur_plan_cmd = PlanCommand::PARK_AVOID_OBSTACLE;
                    state_output_data_.current_action_state = ActionState::DETOUR_OBST;
                }
                else if (PLAN_OBSTACLE_STOP == stateInputData.planInfo.primary_fault)
                {
                    /*障碍物停车：无绕障请求时保持停障，等待调度绕障指令*/
                    m_cur.parent = ParentState::ABNORMAL;
                    m_cur.sub    = AS_OBSTACLE_STOP;
                    state_output_data_.current_action_state = ActionState::OBSTACLE_STOP;
                }
                else
                {
                    if (m_cur_plan_cmd == PlanCommand::PARK_AVOID_OBSTACLE)
                    {
                        m_cur_plan_cmd = PlanCommand::START_TASK;
                    }

                    m_cur.parent = ParentState::LOAD;
                    m_cur.sub    = DS_ENTRY_GO;
                    state_output_data_.current_action_state = ActionState::AUTOMATIC_DRIVING;

                    if (stateInputData.is_traj_end && (m_cur_plan_cmd != PlanCommand::SEND_TASK))
                    {
                        LOG(info) << "UI轨迹跟踪任务完成！！";
                        taskOverResume();
                        state_output_data_.current_action_state = ActionState::ARRIVE_DESTINATION;
                    }
                }
            }
            else
            {
                LOG(info) << "退出UI轨迹跟踪任务！！";
                taskOverResume();
                m_cur.parent = ParentState::NONE;
                m_cur.sub    = NT_MANUAL_DRIVE;
                state_output_data_.current_action_state = ActionState::NOT_AUTO_CONTROL;
            }

            currentOutput();
            setActionState(state_output_data_.current_action_state);
            ShareData::GetInstance()->SetOutputData(state_output_data_);
        }

        bool UITrackTask::IsFinishTask()
        {
            return is_finish_task;
        }

    }
}
