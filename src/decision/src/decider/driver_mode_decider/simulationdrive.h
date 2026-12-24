#ifndef SIMULATEDRIVE_H
#define SIMULATEDRIVE_H
#include "drivemodebase.h"
// #include <mutex>
// #include <memory>

namespace zpollo
{
    namespace decider
    {

        class DriveModeCls;
        class SimulateDrive : public DriveModeBase
        {
            static SimulateDrive *m_pInstance;
            //    static std::mutex m_Mutex;
            SimulateDrive();
            ~SimulateDrive();
            // 将其拷贝构造和赋值构造成为私有函数, 禁止外部拷贝和赋值
            SimulateDrive(const SimulateDrive &rSimulateDrive) = delete;
            const SimulateDrive &operator=(const SimulateDrive &rSimulateDrive) = delete;

        public:
            DriveModeBase *DriveModeHandle(const DriveModeInputData &dm_input_data);
            DriverMode GetEnumDriveMode();
            static SimulateDrive *GetInstance();
            static void DeleteInstance();
        };

    }
}

#endif // SIMULATEDRIVE_H
