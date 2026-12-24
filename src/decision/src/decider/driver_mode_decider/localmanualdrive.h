#ifndef MANUALWORKSTATE_H
#define MANUALWORKSTATE_H
#include "drivemodebase.h"

namespace zpollo
{
    namespace decider
    {

        class DriveModeCls;
        class LocalManualDrive : public DriveModeBase
        {
            static LocalManualDrive *m_pInstance;
            //    static std::mutex m_Mutex;
            LocalManualDrive();
            ~LocalManualDrive();
            // 将其拷贝构造和赋值构造成为私有函数, 禁止外部拷贝和赋值
            LocalManualDrive(const LocalManualDrive &rLocalManualDrive) = delete;
            const LocalManualDrive &operator=(const LocalManualDrive &rLocalManualDrive) = delete;

        public:
            DriveModeBase *DriveModeHandle(const DriveModeInputData &dm_input_data);
            DriverMode GetEnumDriveMode();
            static LocalManualDrive *GetInstance();
            static void DeleteInstance();
        };

    }
}

#endif // MANUALWORKSTATE_H
