#ifndef DRIVESTATE_H
#define DRIVESTATE_H

#include "../../share_data/share_data.h"

namespace zpollo
{
    namespace decider
    {

        class DriveModeCls;
        class DriveModeBase
        {
        public:
            DriveModeBase();
            virtual ~DriveModeBase();
            virtual DriveModeBase *DriveModeHandle(const DriveModeInputData &dm_input_data) = 0;
            virtual DriverMode GetEnumDriveMode() = 0;

        protected:
            void ChangeDriveState(DriveModeCls *pDriveModeCls, DriveModeBase *pDriveMode);
        };

    }
}

#endif // DRIVESTATE_H
