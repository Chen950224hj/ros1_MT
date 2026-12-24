#include "remoteautomaticdrive.h"
#include "localmanualdrive.h"

namespace zpollo
{
    namespace decider
    {

        RemoteAutomaticDrive *RemoteAutomaticDrive::m_pInstance = new RemoteAutomaticDrive();

        RemoteAutomaticDrive::RemoteAutomaticDrive()
        {
        }

        RemoteAutomaticDrive::~RemoteAutomaticDrive()
        {
        }

        DriverMode RemoteAutomaticDrive::GetEnumDriveMode()
        {
            return DriverMode::RemoteAutomation;
        }

        DriveModeBase *RemoteAutomaticDrive::DriveModeHandle(const DriveModeInputData &dm_input_data)
        {
            // 申请人工驾驶，或存在人工干预，或底盘退出自动驾驶
            if (dm_input_data.IsRequestManualWork() || dm_input_data.IsExistIntervention() || (1 != dm_input_data.fliter_current_driving_state))
            {
                return LocalManualDrive::GetInstance();
            }

            return RemoteAutomaticDrive::GetInstance();
        }

        RemoteAutomaticDrive *RemoteAutomaticDrive::GetInstance()
        {
            if (nullptr == m_pInstance)
            {
                m_pInstance = new RemoteAutomaticDrive();
            }
            return m_pInstance;
        }

        void RemoteAutomaticDrive::DeleteInstance()
        {
            if (m_pInstance)
            {
                delete m_pInstance;
                m_pInstance = nullptr;
            }
        }

    }
}
