#include "localmanualdrive.h"
#include "localautomaticdrive.h"
#include "remotemanualdrive.h"
#include "remoteautomaticdrive.h"
#include "simulationdrive.h"
#include "drive_mode.h"

namespace zpollo
{
    namespace decider
    {

        LocalManualDrive *LocalManualDrive::m_pInstance = new LocalManualDrive();

        LocalManualDrive::LocalManualDrive()
        {
        }

        LocalManualDrive::~LocalManualDrive()
        {
        }

        DriverMode LocalManualDrive::GetEnumDriveMode()
        {
            return DriverMode::ManualWork;
        }

        DriveModeBase *LocalManualDrive::DriveModeHandle(const DriveModeInputData &dm_input_data)
        {
            if (dm_input_data.IsRequestSimulate()) // 申请仿真模式
            {
                return SimulateDrive::GetInstance();
            }

            // if ((dm_input_data.is_vehicle_motionless) && (1 == dm_input_data.vehicle_base_info.ADCU_Z_RmtDrvReady))
            // {
            //     if (dm_input_data.IsRequestRemoteControl()) // 申请远程驾驶
            //     {
            //         return RemoteManualDrive::GetInstance();
            //     }
            // }

            if (((1 == dm_input_data.fliter_current_driving_state)) && (dm_input_data.vehicle_base_info.remote_cabine_feedback))
            {
                return RemoteManualDrive::GetInstance();
            }

            if ((!dm_input_data.is_exist_fault) && (dm_input_data.is_vehicle_motionless) && (1 == dm_input_data.vehicle_base_info.Auto_Drive_Ready))
            {
                if (dm_input_data.IsRequestLocalAutomation()) // 申请UI自动驾驶
                {
                    if (1 == dm_input_data.fliter_current_driving_state)
                        return LocalAutoMaticDrive::GetInstance();
                }
                else if (dm_input_data.IsRequestRemoteAutomation()) // 申请自动驾驶
                {
                    if (1 == dm_input_data.fliter_current_driving_state)
                        return RemoteAutomaticDrive::GetInstance();
                }
                else
                {
                    return LocalManualDrive::GetInstance();
                }
            }

            return LocalManualDrive::GetInstance();
        }

        LocalManualDrive *LocalManualDrive::GetInstance()
        {
            if (nullptr == m_pInstance)
            {
                m_pInstance = new LocalManualDrive();
            }
            return m_pInstance;
        }

        void LocalManualDrive::DeleteInstance()
        {
            if (m_pInstance)
            {
                delete m_pInstance;
                m_pInstance = nullptr;
            }
        }

    }
}
