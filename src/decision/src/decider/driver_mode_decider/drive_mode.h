#ifndef MODE_OPTANT_H
#define MODE_OPTANT_H

#include "../../share_data/share_data.h"

namespace zpollo
{
    namespace decider
    {

        class DriveModeBase;
        class DriveModeCls
        {
            DriveModeCls();
            ~DriveModeCls();
            // 将其拷贝构造和赋值构造成为私有函数, 禁止外部拷贝和赋值
            DriveModeCls(const DriveModeCls &rDriveModeCls) = delete;
            const DriveModeCls &operator=(const DriveModeCls &rDriveModeCls) = delete;

        public:
            static DriveModeCls *GetInstance();
            static void DeleteInstance();
            static DriveModeCls *m_pInstance;

            void Action();

        private:
            void ChangeDriveMode(DriveModeBase *pCurrentMode);
            // DriverMode current_mode_{DriverMode::ManualWork};
            DriveModeBase *pCurrentMode{nullptr};
        };

    }
}

#endif // MODE_OPTANT_H
