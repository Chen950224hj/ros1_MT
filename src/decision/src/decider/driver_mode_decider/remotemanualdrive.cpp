#include "remotemanualdrive.h"
#include "localmanualdrive.h"
#include "drive_mode.h"

namespace zpollo
{
    namespace decider
    {

        RemoteManualDrive *RemoteManualDrive::m_pInstance = new RemoteManualDrive();

        RemoteManualDrive::RemoteManualDrive()
        {
        }

        RemoteManualDrive::~RemoteManualDrive()
        {
        }

        DriverMode RemoteManualDrive::GetEnumDriveMode()
        {
            return DriverMode::RemoteControl;
        }

        DriveModeBase *RemoteManualDrive::DriveModeHandle(const DriveModeInputData &dm_input_data)
        {
            // 底盘不在远程驾驶
            if (4 != dm_input_data.fliter_current_driving_state)
            {
                return LocalManualDrive::GetInstance();
            }

            return RemoteManualDrive::GetInstance();
        }

        RemoteManualDrive *RemoteManualDrive::GetInstance()
        {
            if (nullptr == m_pInstance)
            {
                m_pInstance = new RemoteManualDrive();
            }
            return m_pInstance;
        }

        void RemoteManualDrive::DeleteInstance()
        {
            if (m_pInstance)
            {
                delete m_pInstance;
                m_pInstance = nullptr;
            }
        }

    }
}
