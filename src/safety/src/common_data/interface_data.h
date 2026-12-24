#ifndef INTERFACE_DATA_H
#define INTERFACE_DATA_H

#include "std_msgs/Int8.h"

#include "../util/my_typedef.h"
#include "../config_header/configuration_list.h"
#include "../record/vas_log.h"
#include "../util/common.h"


#include <safety/msg_Safe2Decision.h>
#include <vehicle_plan/obs_pre.h>
#include <vehicle_plan/obstacle_pos.h>
#include <decision/TruckState.h>




namespace zpollo
{
    namespace safe
    {

        /*驾驶模式*/
        enum struct DriverMode
        {
            ManualWork = 0,       /*人工驾驶*/
            LocalAutomation = 1,  /*本地自动驾驶*/
            RemoteControl = 2,    /*远程手动*/
            RemoteAutomation = 3, /*远程自动驾驶*/
            Simulate = 4          /*仿真模式*/
        };


        /*车辆参数*/
        struct Paras
        {
            parameters::Vehicle vehicle;
            parameters::Controller controller;
            parameters::Threshold threshold;
            parameters::Version version;
        };


        /*********************与安全接口*/
        struct BusinessInputData
        {
            vehicle_plan::obs_pre preInfo;                 /*预测消息*/

            decision::TruckState truckSt;                    /*车辆状态消息*/

            BusinessInputData() {}
        };

        struct BusinessOutputData
        {
            uint16      brake_measures;            /*0-无制动 0x01-制动措施1 0x02-制动措施2 0x04-制动措施3 0x10-制动措施4*/

            BusinessOutputData() {}
        };
        /**********************/

    }
}
#endif // INTERFACE_DATA_H
