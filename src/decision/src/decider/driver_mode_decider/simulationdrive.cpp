#include "drive_mode.h"
#include "localmanualdrive.h"
#include "simulationdrive.h"

namespace zpollo
{
    namespace decider
    {

        SimulateDrive *SimulateDrive::m_pInstance = new SimulateDrive();

        SimulateDrive::SimulateDrive()
        {
        }

        SimulateDrive::~SimulateDrive()
        {
        }

        DriverMode SimulateDrive::GetEnumDriveMode()
        {
            return DriverMode::Simulate;
        }

        DriveModeBase *SimulateDrive::DriveModeHandle(const DriveModeInputData &dm_input_data)
        {
            if (dm_input_data.IsRequestManualWork())
            {
                return LocalManualDrive::GetInstance();
            }
            else
            {
                return SimulateDrive::GetInstance();
            }
        }

        SimulateDrive *SimulateDrive::GetInstance()
        {
            if (nullptr == m_pInstance)
            {
                m_pInstance = new SimulateDrive();
            }
            return m_pInstance;
        }

        void SimulateDrive::DeleteInstance()
        {
            if (m_pInstance)
            {
                delete m_pInstance;
                m_pInstance = nullptr;
            }
        }

    }
}
