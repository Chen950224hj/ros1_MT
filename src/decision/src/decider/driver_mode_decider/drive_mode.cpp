#include "drive_mode.h"
#include "drivemodebase.h"
#include "localmanualdrive.h"
#include "localautomaticdrive.h"
#include "remotemanualdrive.h"

namespace zpollo
{
    namespace decider
    {

        DriveModeCls *DriveModeCls::m_pInstance = new DriveModeCls();

        DriveModeCls *DriveModeCls::GetInstance()
        {
            if (nullptr == m_pInstance)
            {
                if (nullptr == m_pInstance)
                {
                    m_pInstance = new DriveModeCls();
                }
            }
            return m_pInstance;
        }

        void DriveModeCls::DeleteInstance()
        {
            if (m_pInstance)
            {
                delete m_pInstance;
                m_pInstance = nullptr;
            }
        }

        DriveModeCls::DriveModeCls() : pCurrentMode(LocalManualDrive::GetInstance())
        {
        }

        DriveModeCls::~DriveModeCls()
        {
        }

        void DriveModeCls::Action()
        {
            ShareData::GetInstance()->SetDriveModeInputData();
            DriveModeInputData dm_input_data;
            ShareData::GetInstance()->GetInputData(dm_input_data);
            if (nullptr != pCurrentMode)
            {
                ChangeDriveMode(pCurrentMode->DriveModeHandle(dm_input_data));
            }
            else
            {
                LOG(info) << "驾驶模式异常！！！";
            }

            DriveModeOutputData dm_output_data_;
            dm_output_data_.current_drive_mode = pCurrentMode ? pCurrentMode->GetEnumDriveMode() : (DriverMode)0;
            dm_output_data_.is_man_intervent = dm_input_data.IsExistIntervention();
            ShareData::GetInstance()->SetOutputData(dm_output_data_);
        }

        void DriveModeCls::ChangeDriveMode(DriveModeBase *pCurrentMode)
        {
            this->pCurrentMode = pCurrentMode;
        }

    }
}
