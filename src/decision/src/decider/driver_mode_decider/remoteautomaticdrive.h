#ifndef REMOTEAUTOMATICDRIVE_H
#define REMOTEAUTOMATICDRIVE_H
#include "drivemodebase.h"

namespace zpollo
{
    namespace decider
    {

        class RemoteAutomaticDrive : public DriveModeBase
        {
            static RemoteAutomaticDrive *m_pInstance;
            //    static std::mutex m_Mutex;
            RemoteAutomaticDrive();
            ~RemoteAutomaticDrive();
            // 将其拷贝构造和赋值构造成为私有函数, 禁止外部拷贝和赋值
            RemoteAutomaticDrive(const RemoteAutomaticDrive &rRemoteAutomaticDrive) = delete;
            const RemoteAutomaticDrive &operator=(const RemoteAutomaticDrive &rRemoteAutomaticDrive) = delete;

        public:
            DriveModeBase *DriveModeHandle(const DriveModeInputData &dm_input_data);
            DriverMode GetEnumDriveMode();
            static RemoteAutomaticDrive *GetInstance();
            static void DeleteInstance();
        };

    }
}

#endif // REMOTEAUTOMATICDRIVE_H
