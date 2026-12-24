#include "chassis_state_wrapper.h"

namespace zpollo
{
    namespace decider
    {

        ChassisStateWrapper::ChassisStateWrapper()
        {
        }

        ChassisStateWrapper::ChassisStateWrapper(const cansensor::chassis_state &_vehicleBaseInfo) : vehicleBaseInfo(_vehicleBaseInfo)
        {
        }

        cansensor::chassis_state ChassisStateWrapper::getVehicleBaseInfo() const
        {
            return vehicleBaseInfo;
        }

        void ChassisStateWrapper::setVehicleBaseInfo(const cansensor::chassis_state &value)
        {
            vehicleBaseInfo = value;
        }

        void ChassisStateWrapper::SimulateModeUpdate(bool isRestore)
        {
            if (!isRestore)
            {
                vehicleBaseInfo.Auto_Drive_Ready = 1;
                // vehicleBaseInfo.Brake_Pedel_State = 0;
                vehicleBaseInfo.ADCU_BrkPedPos = 0;
                // vehicleBaseInfo.EHI_Operation_State = 64;
                // vehicleBaseInfo.current_driving_state = 1;
                vehicleBaseInfo.ADCU_Drive_Mode = 1;
            }
            else
            {
                vehicleBaseInfo.Auto_Drive_Ready = 0;
                // vehicleBaseInfo.Brake_Pedel_State = 0;
                vehicleBaseInfo.ADCU_BrkPedPos = 0;
                // vehicleBaseInfo.EHI_Operation_State = 0;
                // vehicleBaseInfo.current_driving_state = 0;
                vehicleBaseInfo.ADCU_Drive_Mode = 0;
            }
        }

    }
}
