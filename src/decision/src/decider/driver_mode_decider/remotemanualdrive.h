#ifndef REMOTEMANUALDRIVE_H
#define REMOTEMANUALDRIVE_H
#include "drivemodebase.h"

namespace zpollo
{
    namespace decider
    {

        class DriveModeCls;
        class RemoteManualDrive : public DriveModeBase
        {
            static RemoteManualDrive *m_pInstance;
            //    static std::mutex m_Mutex;
            RemoteManualDrive();
            ~RemoteManualDrive();
            // 将其拷贝构造和赋值构造成为私有函数, 禁止外部拷贝和赋值
            RemoteManualDrive(const RemoteManualDrive &rRemoteManualDrive) = delete;
            const RemoteManualDrive &operator=(const RemoteManualDrive &rRemoteManualDrive) = delete;

        public:
            DriveModeBase *DriveModeHandle(const DriveModeInputData &dm_input_data);
            DriverMode GetEnumDriveMode();
            static RemoteManualDrive *GetInstance();
            static void DeleteInstance();
        };

    }
}

#endif // REMOTEMANUALDRIVE_H
