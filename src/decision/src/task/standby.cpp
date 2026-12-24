#include "standby.h"
#include "../decider_constant/decider_constant.h"
#include "../gci/datastream_gci.h"

namespace zpollo
{
    namespace decider
    {

        Standby::Standby()
        {
        }

        int Standby::getTaskType()
        {
            return DeciderConstant::STANDBY;
        }


        void Standby::SwitchTaskState()
        {
            ShareData::GetInstance()->SetStateInputData();
            ShareData::GetInstance()->GetInputData(stateInputData);

            ShareData::GetInstance()->GetOutputData(state_output_data_);
           
            if (DriverMode::LocalAutomation == stateInputData.current_drive_mode
                || DriverMode::RemoteAutomation == stateInputData.current_drive_mode
                || DriverMode::Simulate == stateInputData.current_drive_mode
                || DriverMode::RemoteControl == stateInputData.current_drive_mode)
            {
                if (stateInputData.is_emerg_fault)
                {
                    state_output_data_.current_state_code.parentCode = (UINT32)ParentState::ABNORMAL;
                    state_output_data_.current_state_code.subCode = AbnSub::AS_FAULT_SEVERE;
                }
                else if (stateInputData.is_general_fault)
                {
                    state_output_data_.current_state_code.parentCode = (UINT32)ParentState::ABNORMAL;
                    state_output_data_.current_state_code.subCode = AbnSub::AS_FAULT_GENERAL;
                }
                else if (stateInputData.is_aeb_triggered)
                {
                    state_output_data_.current_state_code.parentCode = (UINT32)ParentState::ABNORMAL;
                    state_output_data_.current_state_code.subCode = AbnSub::AS_AEB_STOP;
                }
                else
                {
                    state_output_data_.current_state_code.parentCode = (UINT32)ParentState::NONE;
                    state_output_data_.current_state_code.subCode = NT_STANDBY;
                }
            }
            else
            {
                state_output_data_.current_state_code.parentCode = (UINT32)ParentState::NONE;
                state_output_data_.current_state_code.subCode = NT_MANUAL_DRIVE;
            }
	       
                     state_output_data_.current_state_code.code = 1000*state_output_data_.current_state_code.parentCode + state_output_data_.current_state_code.subCode;
            setActionState(state_output_data_.current_action_state);
            ShareData::GetInstance()->SetOutputData(state_output_data_);
        }

        bool Standby::IsFinishTask()
        {
            return is_finish_task;
        }

    }
}