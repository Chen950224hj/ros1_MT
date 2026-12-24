#include "decider_constant.h"

namespace zpollo
{
    namespace decider
    {

        int DeciderConstant::BRAKING = 1;
        int DeciderConstant::MANUALTAKEOVER = 17;
        int DeciderConstant::AUTOMATEDDRIVING = 1;

        // 接口值 由协议定制者修改
        int DeciderConstant::UI_LOCAL_MANUAL_DRIVING;
        int DeciderConstant::UI_LOCAL_AUTO_DRING;
        int DeciderConstant::UI_REMOTE_MANUAL_DRIVING;
        int DeciderConstant::UI_REMOTE_AUTO_DRIVING;
        int DeciderConstant::UI_SIMULATION_DRIVING;

        int DeciderConstant::STANDBY = 0;
        int DeciderConstant::DISPATCH_TASK = 1;
        int DeciderConstant::UI_TRACK_TASK = 2;

        int DeciderConstant::TASKSTATEGUARD = 0;

        DeciderConstant::DeciderConstant()
        {
        }

    }
}
