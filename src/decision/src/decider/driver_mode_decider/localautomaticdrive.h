#ifndef AUTOMATICDRIVESTATE_H
#define AUTOMATICDRIVESTATE_H
#include "drivemodebase.h"
// #include <mutex>
// #include <memory>

namespace zpollo
{
    namespace decider
    {

        class DriveModeCls;
        class LocalAutoMaticDrive : public DriveModeBase
        {
            static LocalAutoMaticDrive *m_pInstance;
            //    static std::mutex m_Mutex;
            LocalAutoMaticDrive();
            ~LocalAutoMaticDrive();
            // 将其拷贝构造和赋值构造成为私有函数, 禁止外部拷贝和赋值
            LocalAutoMaticDrive(const LocalAutoMaticDrive &rLocalAutoMaticDrive) = delete;
            const LocalAutoMaticDrive &operator=(const LocalAutoMaticDrive &rLocalAutoMaticDrive) = delete;

        public:
            DriveModeBase *DriveModeHandle(const DriveModeInputData &dm_input_data);
            DriverMode GetEnumDriveMode();
            static LocalAutoMaticDrive *GetInstance();
            static void DeleteInstance();
        };

    }
}

#endif // AUTOMATICDRIVESTATE_H
