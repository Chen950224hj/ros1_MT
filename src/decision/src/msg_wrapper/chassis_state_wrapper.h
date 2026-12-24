#ifndef CHASSIS_STATE_WRAPPER_H
#define CHASSIS_STATE_WRAPPER_H
#include <cansensor/chassis_state.h>
#include "../decider_constant/decider_constant.h"

namespace zpollo
{
    namespace decider
    {
        // 车辆底层状态包裹类
        class ChassisStateWrapper
        {
        public:
            ChassisStateWrapper();
            ChassisStateWrapper(const cansensor::chassis_state &_vehicleBaseInfo);
            void SimulateModeUpdate(bool isRestore = false);
            // 车辆是否存在人为干涉
            inline bool IsVehicleExistIntervention() const
            {
                return (IsAutomatedDriving() && IsSafetyOfficerIntervention());
            }

            cansensor::chassis_state getVehicleBaseInfo() const;
            void setVehicleBaseInfo(const cansensor::chassis_state &value);

            // private:
            // 是否车辆为自动驾驶
            inline bool IsAutomatedDriving() const
            {
                return (DeciderConstant::AUTOMATEDDRIVING == vehicleBaseInfo.ADCU_Drive_Mode);
            }

            // 是否安全员干涉 安全员踩踏制动踏板或转动方向盘
            inline bool IsSafetyOfficerIntervention() const
            {
                // return ((DeciderConstant::BRAKING == vehicleBaseInfo.Brake_Pedel_State) || (DeciderConstant::MANUALTAKEOVER == vehicleBaseInfo.EHI_Operation_State));
                // return (vehicleBaseInfo.ADCU_BrkPedPos > 10  || (DeciderConstant::MANUALTAKEOVER == vehicleBaseInfo.EHI_Operation_State));
                return (vehicleBaseInfo.ADCU_BrkPedPos > 10 );
            }

        private:
            cansensor::chassis_state vehicleBaseInfo;
        };
    }
}

#endif // CHASSIS_STATE_WRAPPER_H
