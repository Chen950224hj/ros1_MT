#include "drive_mode.h"
#include "localautomaticdrive.h"
#include "localmanualdrive.h"
#include "remotemanualdrive.h"

namespace zpollo
{
	namespace decider
	{

		LocalAutoMaticDrive *LocalAutoMaticDrive::m_pInstance = new LocalAutoMaticDrive();

		LocalAutoMaticDrive::LocalAutoMaticDrive()
		{
		}

		LocalAutoMaticDrive::~LocalAutoMaticDrive()
		{
		}

		DriverMode LocalAutoMaticDrive::GetEnumDriveMode()
		{
			return DriverMode::LocalAutomation;
		}

		DriveModeBase *LocalAutoMaticDrive::DriveModeHandle(const DriveModeInputData &dm_input_data)
		{
			// 申请人工驾驶，或存在人工干预，或底盘退出自动驾驶
			if (dm_input_data.IsRequestManualWork() || dm_input_data.IsExistIntervention() || (1 != dm_input_data.fliter_current_driving_state))
			{
				return LocalManualDrive::GetInstance();
			}

			return LocalAutoMaticDrive::GetInstance();
		}

		LocalAutoMaticDrive *LocalAutoMaticDrive::GetInstance()
		{
			if (nullptr == m_pInstance)
			{
				m_pInstance = new LocalAutoMaticDrive();
			}
			return m_pInstance;
		}

		void LocalAutoMaticDrive::DeleteInstance()
		{
			if (m_pInstance)
			{
				delete m_pInstance;
				m_pInstance = nullptr;
			}
		}

	}
}
