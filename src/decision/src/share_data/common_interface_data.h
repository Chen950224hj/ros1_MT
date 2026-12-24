#ifndef COMMONINTERFACEDATA_H
#define COMMONINTERFACEDATA_H

#include "std_msgs/Int8.h"
#include "std_msgs/Float32.h"
#include "std_msgs/Float32MultiArray.h"
#include <chrono>
#include "../util/my_typedef.h"
#include "../config_header/configuration_list.h"
#include "../record/vas_log.h"
#include "../util/common.h"
#include <chrono>

#include <cansensor/live_state.h>
#include <mqtt/Comm.h>
#include <mqtt/BackendReply.h>
#include <mqtt/BrainCommand.h>
#include <mqtt/BrainTask.h>
#include <mqtt/BrainSwitch.h>
#include <mqtt/ActionData.h>
#include <mqtt/Detour.h>
#include <mqtt/BrainTempVel.h>
#include <mqtt/BrainLight.h>
#include <mqtt/BrainHorn.h>
#include <mqtt/IsContinue.h>
#include <mqtt/ParkPotPark.h>
#include <mqtt/OverTaking.h>
#include <mqtt/FollowDistance.h>
#include <behavior/BehaviorInfo.h>
#include <behavior/Comm.h>
#include <behavior/ObjectInfo.h>

#include <global_plan/grid_plan.h>

#include <decision/TruckAck.h>
#include <decision/TruckState.h>
#include <decision/TruckAvoid.h>

#include <decision/msg_Decision2UI.h>
#include <decision/msg_UI2Decision.h>
#include <decision/msg_Decision2Narrow.h>

#include <common/TriggerDes2PlanTask.h>
#include <common/TriggerDes2PlanCommand.h>
#include <common/TriggerDes2PlanNarrow.h>
#include <common/TriggerDes2PlanParam.h>
#include <common/Planning2Decision.h>
#include <common/Mqtt2Planning.h>
#include <common/TaskType.h>
#include <common/TrajInfo.h>


#include <vehicle_plan/obstacle_pos.h>

#include <object_msgs/DynamicObjectArray.h>

#include <decision/msg_Ctrl2Decision.h>
#include <decision/msg_Decision2Ctrl.h>
#include <decision/msg_Decision2Percept.h>

#include <obstacle_msg/perception_status.h>

#include <obstacle_msg/wall_status.h>
#include <obstacle_msg/mapping_status.h>
#include <obstacle_msg/fault_status.h>

#include <cansensor/can_state.h>
#include <cansensor/chassis_state.h>
#include <cansensor/chassis_control.h>
#include <cansensor/gateway.h>
#include <gpscom/Gpscom.h>

#include <safety/msg_Safe2Decision.h>
#include <model_predictive_control/tracking_control.h>

#include "../msg_wrapper/chassis_state_wrapper.h"
#include "../msg_wrapper/scheduling_task_wrapper.h"
#include "../msg_wrapper/ui_2_decision_msg_wrapper.h"

namespace zpollo
{
    namespace decider
    {

        /*车辆反馈状态*/
        enum struct ActionState
        {
            RESEVER = 0,
            AUTOMATIC_DRIVING = 1,  /*自动行驶中*/
            ARRIVE_DESTINATION = 2, /*到达任务终点*/
            OBSTACLE_STOP = 3,      /*障碍物停车*/
            FAULT_STOP = 4,         /*故障停车*/
            DUMP_MINERAL_ING = 5,   /*卸载中*/

            WAITTING = 6,         /*等候状态*/
            NOT_AUTO_CONTROL = 7, /*人工驾驶状态(任务未完成时触发)*/
            EMERG_STOP = 8,        /*紧急停车*/
            DETOUR_OBST = 9,        /*绕障中*/
            DIS_STOP = 10,        /*调度停车*/
            FOLLOW_STOP = 11,        /*跟车停车*/
            AEB_BRAKE_SAFE = 12,        /*AEB舒适制动*/
            AEB_STOP = 13,         /*AEB停车*/
            REMOTE_DRIVE = 14,   /*远程驾驶状态*/

            MEETING_STOP = 15,         /*会车停车*/
            DRIVING_EMPTY = 16,        /*空载行驶中(前往装载区)*/
            DRIVING_LOADED = 17,       /*重载行驶中(前往卸载区)*/
            DUMP_START = 18,           /*开始举斗*/
            DUMP_LIFTING = 19,         /*正在举升*/
            DUMP_MAX_HEIGHT = 20,      /*到达最高位置*/
            DUMP_HOLDING = 21,         /*保持车斗状态*/
            DUMP_LOWERING = 22,        /*正在下降*/
            DUMP_MIN_HEIGHT = 23,      /*到达最低位置*/
            FORCE_OVERTAKE = 24        /*强行超车中*/
        };


        /*规划命令*/
        enum struct PlanCommand
        {
            SEND_TASK = 0,
            START_TASK = 1,  /*开启任务*/
            CONTINUE_TASK= 2, /*继续任务*/
            PARK_AVOID_OBSTACLE = 3,      /*停障后绕障行驶*/
            PARK_POT_PARK = 4,         /*停止点停车*/
            SAFE_PARK = 5,   /*安全停车*/

            EMERG_PARK = 6,         /*紧急停车*/
            CONNECT_TASK = 7, /*衔接任务*/
            TEMP_SPEED_LIMIT = 8,        /*临时限速*/
            CLOSE_TASK = 9        /*关闭任务*/

        };

        /*规划任务状态*/
        enum struct PlanTaskState
        {
            TASK_NOT_START = 0,
            DRIVING_PROCESS = 1,     /*行驶中*/
            DRIVING_PAUSE = 2,     /*行驶暂停*/
            TASK_FINISH = 3     /*任务完成*/

        };
        

        /*规划模式*/
        enum struct PlanMode
        {
            RESEVER = 0,
            GRID_MAP_PLAN = 1,     /*栅格地图规划*/
            ROAD_NET_PLAN = 2,     /*路网路段规划*/
            TRAJ_PLAN = 3,      /*轨迹文件规划*/
            DUMP = 4, /*卸载*/
            CONNECT_TASK = 5 /*拼接任务*/
        };

        /*驾驶模式*/
        enum struct DriverMode
        {
            ManualWork = 0,       /*人工驾驶*/
            LocalAutomation = 1,  /*UI自动驾驶*/
            RemoteControl = 2,    /*远程驾驶*/
            RemoteAutomation = 3, /*自动驾驶*/
            Simulate = 4          /*仿真模式*/
        };

        /*调度任务命令类型*/
        enum struct TaskCmd
        {
            RESEVER = 0,/*命令清零*/
            TASK_ABOLISH = 1, /*任务废止*/
            TASK_PAUSE = 2, /*任务暂停*/            
            EMERG_STOP = 3,     /*紧急停车（任务挂起)*/
            OVERTAKE = 4,     /*强行超车中*/
            AVOID_ROUTE = 5     /*绕障行驶中)*/
        };


       /*ACK类型*/
        enum struct AckType
        {
            RESEVER = 0,
            TASK = 1, 
            CMD= 2, 
            SWITCH = 3, 
            DETOUR = 4,
            TEMPVEL = 5, 
            LIGHT = 6,
            HORN = 7,
            OVERTAKING = 10,
            FOLLOW_DISTANCE = 11
        };

        /*车辆1级故障 报警处理*/
        enum struct VehicleLevel1Fault : uint64
        {
            NoError = 0,
            THCU_FaultLvl_TCUErr = 0x01,
            ADCU_FaultLvl_EBSErr = 0x02,
            ADCU_FaultLvl_EPBErr = 0x04,
            RtdFailErr = 0x08,
            ADCU_FaultLvl_EHIErr = 0x10,
            ADCU_FaultLvlErr = 0x20,
            THCU_FaultLvl_BMSErr = 0x040,
            THCU_FaultLvl_IMMotErr  = 0x80,
            THCU_FaultLvl_TMMotErr = 0x100,
            THCU_FaultLvl_HCUErr = 0x200,
            THCU_FaultLvl_CCUErr = 0x400,
            THCU_FaultLvl_EngErr = 0x800,
            TPMS_TireSensorVoltErr = 0x1000,
            TPMS_TireSensorVoltLowErr = 0x2000,
            TPMS_TireStaErr = 0x4000,
            TPMS_TireStaMis = 0x8000,
            TPMS_TireSensorStaErr = 0x10000,
            TPMS_TirePressWarn = 0x20000,
            TPMS_TirePressLowErr = 0x40000,
            TPMS_TirePressHighErr = 0x80000,
            TPMS_TirePressErr = 0x100000,
            TPMS_TireTempWarn = 0x200000,
            TPMS_TireTempErr = 0x400000,
            TPMS_TireProofStaErr = 0x800000,
            THCU_VehFaultErr = 0x1000000,
            THCU_FaultErr = 0x2000000,
            Rtd_TransFaultErr = 0x4000000,
            SASA_FaultErr = 0x8000000,
            SASA_TransFaultErr = 0x10000000,
            Rtd_StopLightErr = 0x20000000,
            Rtd_WarnErr = 0x40000000,
            Gear_ShiftInErr = 0x80000000,
            NGear_ShiftInErr = 0x100000000,
            DGear_ShiftInErr = 0x200000000,
            RGear_ShiftInErr = 0x400000000,
            Park_ReleaseErr = 0x800000000,
            Park_StartErr = 0x1000000000,
            EHI_NoReadyErr = 0x2000000000,
            EHI_CurResponseErr = 0x4000000000,
            EHI_SteerModeErr = 0x8000000000,
            EHI_WarnLightErr = 0x10000000000,
            EHI_StrWhePosErr = 0x20000000000,
            EPB_LowAIrErr = 0x40000000000,
            WeightErr = 0x80000000000,
            Drive_ResponseErr = 0x100000000000,
            EBrake_NoResponseErr = 0x200000000000,
            UmPBreke_SwitchErr = 0x400000000000,
            UmPResponse_SwitchErr = 0x800000000000,
            Rtd_NoOpeErr = 0x1000000000000
            
        };

        /*车辆2级故障 安全停车处理*/
        enum struct VehicleLevel2Fault : uint64
        {
            NoError = 0,
            THCU_FaultLvl_TCUErr = 0x01,
            ADCU_FaultLvl_EBSErr = 0x02,
            ADCU_FaultLvl_EPBErr = 0x04,
            RtdFailErr = 0x08,
            ADCU_FaultLvl_EHIErr = 0x10,
            ADCU_FaultLvlErr = 0x20,
            THCU_FaultLvl_BMSErr = 0x40,
            THCU_FaultLvl_IMMotErr = 0x80,
            THCU_FaultLvl_TMMotErr = 0x100,
            THCU_FaultLvl_HCUErr = 0x200,
            THCU_FaultLvl_CCUErr = 0x400,
            THCU_FaultLvl_EngErr = 0x800,
            THCU_VehFaultErr = 0x1000,
            IC_BrkPressLowErr = 0x2000,
            THCU_FaultErr = 0x4000,
            THCU_TransFaultErr = 0x8000,
            EBS_TransFaultErr = 0x10000,
            EBP_TransFaultErr = 0x20000,
            EHI_TransFaultErr = 0x40000,
            LCC_TransFaultErr = 0x80000,
            BCM_TransFaultErr = 0x100000,
            Instrument_TransFaultErr = 0x200000,
            ADAS_TransFaultErr = 0x400000,
            EBS_YLightErr = 0x800000,
            EBS_RLightErr = 0x1000000,
            EBS_XBRErr = 0x2000000,
            EBP_FaultErr = 0x4000000,
            EBP_DriverSystemErr = 0x8000000,
            Engine_ShutdownErr = 0x10000000,
            EHI_StopLightErr = 0x20000000,
            EHI_SafeModeErr = 0x40000000,
            Battery_LowErr = 0x80000000,
            THCU_GearNoReadyErr = 0x100000000,
            THCU_DriveNoReadyErr = 0x200000000,
            THCU_EBrakeNoReadyErr = 0x400000000
        };

        /*车辆3级故障 紧急停车处理*/
        enum struct VehicleLevel3Fault : uint32
        {
            NoError = 0,
            THCU_FaultLvl_TCUErr = 0x01,
            THCU_FaultLvl_BMSErr = 0x02,
            THCU_FaultLvl_IMMotErr = 0x04,
            THCU_FaultLvl_TMMotErr = 0x08,
            THCU_FaultLvl_HCUErr = 0x10,
            THCU_FaultLvl_CCUErr = 0x20,
            THCU_FaultLvl_EngErr = 0x40,
            THCU_VehFaultErr = 0x80
        };

        /*系统1级故障 报警处理*/
        enum struct SystemLevel1Fault : uint64
        {
            NoError = 0,

            GuiNodeLost = 0x01,
            GridNodeLost = 0x02,
            TaskInfoabnormal = 0x04,
           
            PlanFailOfProcessError = 0x10,
            PlanFailOfStartPointTransborder = 0x20,
            PlanFailOfEndPointTransborder = 0x40,
            PlanFailOfPositionMoved = 0x80,

            PlanFailOfRouteConflict = 0x100,
            PlanFailOfRouteExistOtherVehs = 0x200,
            FileFormatError = 0x400,
            FileTrajNumFew = 0x800,

            FileNoExist = 0x1000,
            NeighRoadConnectFar = 0x2000,
            PlannerStartPointDistFar = 0x4000,
            PlannerUnknownVehicleType = 0x8000,
            
            PlannerSmoothFailure = 0x10000,
            PlannerFailedGenerateTraj = 0x20000,
            PlannerHorizontalUnsolvable = 0x40000,
            PlannerVerticalUnsolvable = 0x80000,
            
            PlannerInsufficientSpaceForDetour = 0x100000,
            StartLateErrorLarge = 0x200000,
            PlannerStartHeadingDeviationLarge = 0x400000,
            PlannerOnRecvNewTask = 0x800000,     

            LaneDeparture = 0x1000000,
            DrivingLateErrorLarge = 0x2000000,
            DetourRouteExistCollision = 0x4000000,
            DetourSpeedTooFast = 0x8000000,    

            VehStuck = 0x10000000,
            DumpAlarm = 0x20000000,
            RecvNewTaskInDriving = 0x40000000,
            VehStartShiftAbnormal = 0x80000000,

            WallHigh = 0x100000000,
            MinSlope = 0x200000000,
            MaxSlope = 0x400000000,
            StandardRatio = 0x800000000,
            
        };


        /*系统2级故障 停车处理*/
        enum struct SystemLevel2Fault : uint32
        {
            NoError = 0,

            /* 节点失联 0x01-0x800 */
            AdcuNodeLost = 0x01,
            CansensorNodeLost = 0x02,
            CostmapNodeLost = 0x04,
            BehaviorNodeLost = 0x08,

            PerceptNodeLost = 0x10,
            PlanNodeLost = 0x20,
            CtrlNodeLost = 0x40,
            MqttNodeLost = 0x80,

            DecisionNodeLost = 0x100,
            SafeNodeLost = 0x200,
            DispatchInternetLost = 0x400,
            DispatchAckFail = 0x800,

            SpeedAbnomal = 0x1000,
            ExceedSpeed = 0x2000,
            ExceedSpeedContinuous = 0x4000,
            PlanVelAbnormal = 0x8000,

            PlanMessageError = 0x10000,
            RoadSqeAbnomal = 0x20000

        };


        /*系统3级故障 紧急停车处理*/
        enum struct SystemLevel3Fault : uint32
        {
            NoError = 0,

            GpsNodeLost = 0x01,
            GpsInitSt = 0x02,
            GpsNotCombineMode = 0x04,
            GpsNotStableSolution = 0x08,
            AEBstate = 0x10
        };

        /*自动驾驶无法进入原因*/
        enum struct ADCU_AutoDrvNotRdyReason : uint32
        {
            NoError = 0,
            Key_SwitchOff = 0x01,
            EStop_SwitchOn = 0x02,
            Gear_NotNeutral = 0x04,
            NotParkState = 0x08,
            PTO_SwitchOn= 0x10,
            ADCU_SecondaryErr = 0x20,
            engine_SpeedLow  = 0x040,
            THCU_Notready  = 0x80,
            THCU_SecondaryErr = 0x100,
            Brake_PedalDepressed = 0x200,
            EPB_Applied = 0x400,
            EPB_Released = 0x800,
            EHI_SafeMode = 0x1000,
            ADAS_GearNotNeutral = 0x2000,
            ADAS_Brake = 0x4000,
            ADAS_NotZero = 0x8000,
            ADAS_BoxUnloading = 0x10000,
            THCU_Gearnoready = 0x20000,
            THCU_Brakenoready = 0x40000,
            THCU_Drivenoready = 0x80000,
            EPB_NotReady = 0x100000
        };


        /*自动驾驶无法进入原因*/
        enum struct ADCU_AutoDrvExistReason : uint32
        {
            NoError = 0,
            AD_ExitDriving = 0x01,
            AD_CommunicationErr = 0x02,
            Key_SwitchOff = 0x04,
            EStop_SwitchOn = 0x08,
            engine_SpeedLow= 0x10,
            THCU_Notready = 0x20,
            THCU_SecondaryErr  = 0x040,
            ADCU_SecondaryErr  = 0x80,
            Brake_PedalDepressed = 0x100,
            EPB_Applied = 0x200,
            EPB_Released = 0x400,
            EHI_ExitsWireMode = 0x800,
            THCU_Gearnoready = 0x1000,
            THCU_Brakenoready = 0x2000,
            THCU_Drivenoready = 0x4000,
            EPB_NotReady = 0x8000,
            EBS_RejRequest = 0x10000
        };

        enum class DriverType{
            CONSERVATIVE = 0,
            NORMAL = 1,
            AGGRESSIVE = 2
        };

        enum class Acc_Action{
            ACCELERATE = 0,
            DECELEARTE = 1
        };



        // ===================== 父状态(任务、指令、异常) =====================
        enum class ParentState : uint32_t {
            NONE        = 0,   // 无任务
            LOAD        = 1,   // 装载任务
            UNLOAD      = 2,   // 卸载任务
            REFUEL      = 3,   // 补能任务
            PARK        = 4,   // 收车任务
            MAINT       = 5,   // 维修任务
            AVOID_BLAST = 6,   // 避爆任务

            LOAD_OP     = 20,   // 装料任务(操作)
            DUMP_OP     = 21,   // 卸料任务(操作)
            
            COOP        = 22,  // 行为 多机协同
            COMMAND     = 23,   // 指令
            ABNORMAL    = 24   // 抢占式异常
        };

        // ===================== 无任务子状态(父状态0) =====================
        enum NoTaskSub : uint32_t {
            NT_MANUAL_DRIVE   = 0,   // 人工驾驶
            NT_STANDBY        = 1    // 待机
        };

        // ===================== 行驶类子状态(父状态1~6) =====================
        enum DriveSub : uint32_t {
            DS_ENTRY_GO       = 1,   // 驶向目标区域入口
            DS_ENTRY_ARRIVE   = 2,   // 到达目标区域入口
            DS_QUEUE_GO       = 3,   // 驶向目标区域排队车位
            DS_QUEUE_ARRIVE   = 4,   // 到达目标区域排队车位
            DS_NEXT_QUEUE_GO  = 5,   // 驶向目标区域下一个排队车位
            DS_NEXT_QUEUE_ARR = 6,   // 到达目标区域下一个排队车位
            DS_POINT_GO       = 7,   // 驶向目标区域目标点
            DS_POINT_ARRIVE   = 8,   // 到达目标区域目标点
            DS_EXIT_GO        = 9,   // 驶向目标区域出口
            DS_EXIT_ARRIVE    = 10  // 到达目标区域出口
        };

        // ===================== 操作类子状态(父状态20/21) =====================
        enum OpSub : uint32_t {
            OS_LOAD_START  = 1,   // 开始装料
            OS_LOAD_DONE   = 2,   // 完成装料
            OS_LIFT_START  = 3,   // 开始举斗
            OS_LIFTING     = 4,   // 车斗正在上升
            OS_LIFT_MAX    = 5,   // 车斗到达最高位置
            OS_CARRY_DRIVE = 6,   // 带斗行驶中
            OS_DESCENDING  = 7,   // 车斗正在下降
            OS_DUMP_DONE   = 8    // 完成卸料
        };

        // ===================== 指令类子状态(父状态22) =====================
        enum CmdSub : uint32_t {
            CS_TASK_ABORT     = 1,   // 任务废止
            CS_TASK_PAUSE     = 2,   // 任务暂停
            CS_EMERGENCY_STOP = 3,   // 紧急停车(安全类)
        };

        // ===================== 多机协同子状态(父状态23) =====================
        enum CoopSub : uint32_t {
            CO_YIELD_STOP   = 1,   // 避让停车
            CO_FOLLOW_STOP  = 2,   // 跟车停车
            CO_FOLLOW_DRIVE = 3,   // 跟车行驶中
            CO_OVERTAKE     = 4,   // 强行超车中
            CO_AVOID_ROUTE  = 5    // 绕障行驶中
        };

        // ===================== 抢占式异常子状态(父状态24) =====================
        enum AbnSub : uint32_t {
            AS_OBSTACLE_STOP = 1,   // 障碍物停车
            AS_FAULT_GENERAL = 2,   // 一般故障停车
            AS_FAULT_SEVERE  = 3,   // 严重故障停车
            AS_AEB_STOP      = 4    // AEB停车
        };

        // ===================== 复合状态 =====================
        struct TruckState {
            ParentState parent;
            UINT32    sub;
            bool operator==(const TruckState& o) const { return parent==o.parent && sub==o.sub; }
            bool operator!=(const TruckState& o) const { return !(*this==o); }
        };

        // 状态输出结构
        struct StateCode {
            UINT32    code;         // 完整状态码 = 父*1000 + 子
            UINT32    parentCode;   // 父状态码
            UINT32    subCode;      // 子状态码
        };




        /*车辆参数*/
        struct Paras
        {
            parameters::Vehicle vehicle;
            parameters::Controller controller;
            parameters::Threshold threshold;
            parameters::Version version;
            parameters::narrow_road narrow_road;
            parameters::AEB aeb;
        };

        /*********************与状态模块接口*/
        struct StateInputData
        {
            cansensor::chassis_state vehicle_base_info; /*车辆底层消息*/
            mqtt::BrainTask dispatch_task;              /*调度系统任务消息*/
            gpscom::Gpscom gps_info;                    /*GPS消息*/
            behavior::BehaviorInfo behaviorData; /*行为接口消息*/  
            common::Planning2Decision planInfo;      /*规划消息*/
            model_predictive_control::tracking_control tracking_ctrl; /*控制跟踪消息*/
            TaskCmd schedulingCmd;          /*任务操作命令*/
            DriverMode current_drive_mode; /*当前驾驶模式*/

            bool is_agreed_exception;        /*是否为约定异常*/
            bool is_general_fault;   /*车辆是否有安全停车类故障*/
            bool is_emerg_fault;     /*车辆是否有紧急停车类故障*/
            bool is_traj_end;        /*是否到达停车终点*/
            bool is_vehicle_motionless; /*车辆是否静止*/
            bool is_aeb_triggered = false;  /*AEB是否触发*/
            bool is_finish_dump = false;        /*是否完成卸载*/
            int obst_mode;  /*绕障模式 0-不绕障 1-绕障*/
            
            uint16 behavior_switch; /*行为决策开关 0-开启  1-关闭 */
            uint16 brake_measure; /*制动措施 0-无制动 0x01-制动措施1 0x02-制动措施2 0x04-制动措施3 0x08-制动措施4 */

            bool is_temp_detour = false ;  /*是否临时绕障*/
            bool is_temp_over_taking = false ;  /*是否临时超车*/
            uint16 is_temp_speed_limit = 0 ;  /*是否临时限速*/            
            uint16 is_narrow_road = 0 ;  /*是否开启窄路段*/            
            float64 tire_id[10];
            float64 tire_press[10];           
            float64 tire_temp[10];
            StateInputData() {}
        };

        struct StateOutputData
        {
            ActionState current_action_state; /*当前行为状态*/
            StateCode current_state_code;
            PlanCommand current_plan_command = PlanCommand::CLOSE_TASK; /*当前规划指令*/
            
            bool is_task_finish;
            bool is_task_start;
            bool is_task_abolish = false;/*是否任务废止*/
            bool is_task_connect = false;/*是否为拼接任务*/
            bool is_start_dump = false;/*是否开始卸载*/               
            uint32_t current_fault;         

            StateOutputData() {}
        };
        /**********************/

        /*********************与驾驶模式接口*/
        struct DriveModeInputData
        {
            cansensor::chassis_state vehicle_base_info; /*车辆底层消息*/
            DriverMode drive_mode_share;                /*UI或调度系统驾驶模式指令*/

            bool is_vehicle_motionless; /*车辆是否静止*/
            bool is_exist_fault;        /*车辆是否存在故障*/

            uint16 fliter_current_driving_state; /*驾驶模式过滤值*/
            uint16 fliter_brake_pedel_state; /*制动踏板过滤值*/
            uint16 fliter_ehi_operation_state; /*方向盘过滤值*/

            bool IsRequestManualWork() const
            {
                if (DriverMode::ManualWork == drive_mode_share)
                {
                    return true;
                }
                else
                {
                    return false;
                }
            }

            bool IsRequestLocalAutomation() const
            {
                if (DriverMode::LocalAutomation == drive_mode_share)
                {
                    return true;
                }
                else
                {
                    return false;
                }
            }

            bool IsRequestSimulate() const
            {
                if (DriverMode::Simulate == drive_mode_share)
                {
                    return true;
                }
                else
                {
                    return false;
                }
            }

            bool IsRequestRemoteAutomation() const
            {
                if (DriverMode::RemoteAutomation == drive_mode_share)
                {
                    return true;
                }
                else
                {
                    return false;
                }
            }

            bool IsRequestRemoteControl() const
            {
                if (4 == fliter_current_driving_state)
                {
                    return true;
                }
                else
                {
                    return false;
                }
            }

            bool IsExistIntervention() const
            {
                if (1 == fliter_current_driving_state)
                {
                    if ((1 == fliter_brake_pedel_state) || (17 == fliter_ehi_operation_state))
                    {
                        LOG(info)<<"安全员踩踏制动踏板或转动方向盘，退出自动驾驶！！！";
                        return true;
                    }
                }
                return false;
            }

            DriveModeInputData() {}
        };

        struct DriveModeOutputData
        {
            DriverMode current_drive_mode; /*驾驶模式*/

            bool is_man_intervent; /*存在人工干预*/

            DriveModeOutputData() {}
        };
        /**********************/



        /*********************与安全模块接口*/
        // /* 毫米波雷达目标边界点*/
        // struct RadarTargetPoint
        // {
        //     float32 x;
        //     float32 y;
        // };

        // /* 毫米波雷达目标*/
        // struct RadarTarget
        // {
        //     std::vector<RadarTargetPoint> corners; /*目标边界点(车辆坐标系)*/
        // };

        // /* 毫米波雷达目标列表*/
        // struct RadarTargetList
        // {
        //     std::vector<RadarTarget> targets;
        // };

        struct SafetyInputData
        {
            cansensor::live_state gui_life_data;      /*gui生命信号消息*/
            cansensor::can_state cansensor_st;      /*cansensor状态消息*/
            mqtt::BrainTask dispatch_task;              /*调度系统任务消息*/
            mqtt::Comm mqtt_data;      /*mqtt消息*/
            decision::msg_UI2Decision ui_ctrl_cmd;      /*UI控制指令*/
            gpscom::Gpscom gps_info;                    /*GPS消息*/
            global_plan::grid_plan global_plan;                /*栅格规划消息*/
            common::Planning2Decision planInfo;      /*规划消息*/
            common::Mqtt2Planning trucksInfo;  
            cansensor::chassis_state vehicle_base_info; /*车辆底层消息*/
            cansensor::chassis_control vehicle_control_base_info; /*车辆底层消息*/
            model_predictive_control::tracking_control tracking_ctrl; /*控制跟踪消息*/
            decision::msg_Ctrl2Decision ctrl_data;      /*控制消息*/
            behavior::Comm behaviorComData; /*行为接口通信消息*/    
            safety::msg_Safe2Decision safeData; /*安全接口消息*/                       

            obstacle_msg::perception_status percept_data; /*感知消息*/
            obstacle_msg::wall_status perceptwall_data; /*感知挡墙消息*/
            obstacle_msg::mapping_status perceptmap_data; /*感知建图消息*/
            obstacle_msg::fault_status fault_status_data; /*感知故障状态消息*/
            
            float32 obstacle_dist;         /*障碍物距离*/
            uint32 obstacle_lifecn;         /*障碍物距离*/            
            float32 obst_stop_dist_20kmh;          /*20km/h障碍物停车距离 空载下坡*/
            float32 obst_stop_dist_15kmh;          /*15km/h障碍物停车距离*/
            float32 obst_stop_dist_10kmh;          /*10km/h障碍物停车距离*/
            float32 obst_stop_dist_5kmh;           /*5km/h障碍物停车距离*/

            uint16 SpeedCkcTimes; /*速度异常检测周期 */
            uint16 HeartCkcTimes; /*心跳信号检测周期 */
            uint16 StartDelayTimes; /*启动延迟周期 */
            float32  SpeedThreshold;/*速度异常判断阈值 km/h*/

            float32  RollbackCkcTimes;/*溜车检测周期 */
            float32  RollbackSpeedThreshold;/*溜车速度阈值 km/h*/
            float32  BrakePedalThreshold;/*踏板开度阈值 */
            float32  DumpSpeedThreshold; /*-举斗行驶速度阈值 */
            float32  DumpCkcTimes; /*-货箱检测周期 */
            float32  DumpPositionCkcTimes; /*-货箱检测周期 */
            float32  DumpHoldTimeThreshold; /*-货箱检测周期 */

            bool is_start_dump;

            uint16 ack_reply;/*调度对ack的消息握手 */
            bool is_exist_roadSqeAbnormal;        /*是否接收到原地掉头路网序列*/

            ActionState current_action_state; /*当前行为状态*/
            DriverMode current_drive_mode;    /*当前驾驶模式*/
            PlanMode plan_mode;    /*当前规划模式*/
            bool is_recv_new_task_in_driving = false;/*车辆行驶过程中收到调度任务*/
            bool is_task_info_abnormal = false;/*任务信息是否异常*/

            mqtt::OverTaking over_taking_data;          /*超车消息*/
            mqtt::FollowDistance follow_distance_data; /*跟车距离消息*/

            // RadarTargetList arsBoxData;                        /*毫米波雷达目标消息*/
            object_msgs::DynamicObjectArray vehicleObstaclesData; /*车辆障碍物消息*/

            SafetyInputData() {}
        };

        struct SafetyOutputData
        {
            bool is_agreed_exception;        /*是否为约定异常*/
            bool is_general_fault;      /*车辆是否有一般故障类停车*/
            bool is_emerg_fault;     /*车辆是否有紧急停车类故障*/
            bool is_vehicle_motionless; /*车辆是否静止*/
            bool is_traj_end;           /*车辆是否到达停车终点*/
            bool last_ack_sent;           /*上一次是否发送故障*/

            float32 acc_limit; /*加速度限值*/
            float32 dec_limit; /*减速度限值*/

            uint32 vehicle_level1_fault_code; /*车辆1级故障*/
            uint32 vehicle_level2_fault_code; /*车辆2级故障*/
            uint32 vehicle_level3_fault_code; /*车辆3级故障*/
            uint64 system_level1_fault_code; /*系统1级故障*/
            uint32 system_level2_fault_code; /*系统2级故障*/
            uint32 system_level3_fault_code; /*系统3级故障*/
            uint32 ADCU_AutoDrvNotRdyReason; /*没有进入自动驾驶原因*/
            uint32 ADCU_AutoDrvExistReason;  /*自动驾驶退出原因*/

            // AEB 日志字段
            bool aeb_triggered = false;        /*AEB是否触发*/
            float aeb_distance = 999.0f;       /*障碍物距离 (m)*/
            float aeb_ttc = 999.0f;            /*TTC (秒)*/
            float aeb_safety_distance = 999.0f; /*安全距离 (m)*/
            float aeb_velocity = 0.0f;         /*车速 (km/h)*/
            int aeb_hold_counter = 0;          /*保持帧数*/
            bool aeb_active = false;           /*AEB激活状态*/
            float aeb_hold_distance = 999.0f;  /*触发时距离 (m)*/

            // 障碍物数据统计 (新增)
            int obstacle_count = 0;              /*满足阈值的障碍物数量*/
            int valid_point_count = 0;           /*满足阈值的边界点数量*/
            int total_obstacle_count = 0;        /*所有障碍物数量(含阈值外)*/
            int total_point_count = 0;           /*所有边界点数量(含阈值外)*/
            int static_obstacle_count = 0;       /*静止障碍物数量*/
            float min_obstacle_x = 999.0f;       /*最近障碍物x坐标*/
            float min_obstacle_y = 999.0f;       /*最近障碍物y坐标*/
            float min_obstacle_collision_dist = 999.0f;  /*最近碰撞距离*/
            float avg_obstacle_x = 0.0f;         /*所有障碍物平均x*/
            float std_obstacle_x = 0.0f;         /*障碍物x标准差 (稳定性指标)*/
            int obstacle_data_valid = 0;         /*数据是否有效*/

            // 横向阈值内所有障碍物坐标 (最多记录10个)
            static const int MAX_VALID_OBSTACLES = 10;
            float valid_obstacle_x[MAX_VALID_OBSTACLES]; /*有效障碍物代表点x坐标*/
            float valid_obstacle_y[MAX_VALID_OBSTACLES]; /*有效障碍物代表点y坐标*/
            float valid_point_x[MAX_VALID_OBSTACLES]; /*满足阈值的有效边界点x坐标*/
            float valid_point_y[MAX_VALID_OBSTACLES]; /*满足阈值的有效边界点y坐标*/
            
            uint32 current_fault ;  /*当前故障*/
            uint32 last_primary_fault ;  /*上一次故障*/

            bool need_redundant_brake;  /*需要冗余制动（制动失效时触发）*/

            uint16 fliter_current_driving_state; /*驾驶模式过滤值*/
            uint16 fliter_brake_pedel_state; /*制动踏板过滤值*/
            uint16 fliter_ehi_operation_state; /*方向盘过滤值*/

            bool IsExistFault()
            {
                return (is_emerg_fault || is_general_fault);
            }

            SafetyOutputData() {}
        };
        /**********************/

        /*********************与窄路接口*/
        struct NarrowInputData
        {
            cansensor::live_state gui_life_data;      /*gui生命信号消息*/
            cansensor::can_state cansensor_st;      /*cansensor状态消息*/
            mqtt::BrainTask dispatch_task;              /*调度系统任务消息*/
            mqtt::Comm mqtt_data;      /*mqtt消息*/
            decision::msg_UI2Decision ui_ctrl_cmd;      /*UI控制指令*/
            gpscom::Gpscom gps_info;                    /*GPS消息*/
            global_plan::grid_plan global_plan;                /*栅格规划消息*/
            common::Planning2Decision planInfo;      /*规划消息*/
            common::Mqtt2Planning trucksInfo;  
            cansensor::chassis_state vehicle_base_info; /*车辆底层消息*/
            decision::msg_Ctrl2Decision ctrl_data;      /*控制消息*/
            behavior::Comm behaviorComData; /*行为接口通信消息*/    
            behavior::ObjectInfo objectinfoData; /*行为接口通信消息*/    
            safety::msg_Safe2Decision safeData; /*安全接口消息*/                       

            obstacle_msg::perception_status percept_data; /*感知消息*/
            obstacle_msg::wall_status perceptwall_data; /*感知挡墙消息*/
            obstacle_msg::mapping_status perceptmap_data; /*感知建图消息*/

            float32 obstacle_dist;         /*障碍物距离*/
            uint32 obstacle_lifecn;         /*障碍物距离*/            
            float32 obst_stop_dist_20kmh;          /*20km/h障碍物停车距离 空载下坡*/
            float32 obst_stop_dist_15kmh;          /*15km/h障碍物停车距离*/
            float32 obst_stop_dist_10kmh;          /*10km/h障碍物停车距离*/
            float32 obst_stop_dist_5kmh;           /*5km/h障碍物停车距离*/

            uint16 SpeedCkcTimes; /*速度异常检测周期 */
            uint16 HeartCkcTimes; /*心跳信号检测周期 */
            uint16 StartDelayTimes; /*启动延迟周期 */
            float32  SpeedThreshold;/*速度异常判断阈值 km/h*/

            float32  RollbackCkcTimes;/*溜车检测周期 */
            float32  RollbackSpeedThreshold;/*溜车速度阈值 km/h*/


            uint16 ack_reply;/*调度对ack的消息握手 */
            bool is_exist_roadSqeAbnormal;        /*是否接收到原地掉头路网序列*/

            ActionState current_action_state; /*当前行为状态*/
            DriverMode current_drive_mode;    /*当前驾驶模式*/
            PlanMode plan_mode;    /*当前规划模式*/
            bool is_recv_new_task_in_driving = false;/*车辆行驶过程中收到调度任务*/

            NarrowInputData() {}
        };

        struct NarrowOutputData
        {
            bool is_agreed_exception;        /*是否为约定异常*/
            bool is_general_fault;      /*车辆是否有一般故障类停车*/
            bool is_emerg_fault;     /*车辆是否有紧急停车类故障*/
            bool is_vehicle_motionless; /*车辆是否静止*/
            bool is_traj_end;           /*车辆是否到达停车终点*/
            bool is_narrow;           /*车辆是否窄路*/
            bool is_conflict;           /*车辆是否进入冲突区域*/
            bool is_start_game;           /*车辆是否开始博弈*/

            float64 CarA_accel; /*A车的加速度*/
            float64 CarB_accel; /*B车的加速度*/
            float64 CarA_speed; /*A车的速度*/
            float64 CarB_speed; /*B车的速度*/
            float64 max_utility; /*B车的速度*/
            float64 carA_safety; /*A车的安全权益*/
            float64 carB_safety; /*B车的安全权益*/
            float64 CarA_eff; /*A车的效率权益*/
            float64 CarB_eff; /*B车的效率权益*/
            float64 CarA_com; /*A车的舒适权益*/
            float64 CarB_com; /*B车的舒适权益*/
            float64 CarA_U; /*A车的驾驶权益*/
            float64 CarB_U; /*B车的驾驶权益*/
            float64 best_CarA_accel; /*A车的加速度*/
            float64 best_CarB_accel; /*B车的加速度*/


            float32 acc_limit; /*加速度限值*/
            float32 dec_limit; /*减速度限值*/

            uint32 vehicle_level1_fault_code; /*车辆1级故障*/
            uint32 vehicle_level2_fault_code; /*车辆2级故障*/
            uint32 vehicle_level3_fault_code; /*车辆3级故障*/
            uint64 system_level1_fault_code; /*系统1级故障*/
            uint32 system_level2_fault_code; /*系统2级故障*/
            uint32 system_level3_fault_code; /*系统3级故障*/

            uint32 ADCU_AutoDrvNotRdyReason; /*没有进入自动驾驶原因*/
            uint32 ADCU_AutoDrvExistReason;  /*自动驾驶退出原因*/

            uint16 fliter_current_driving_state; /*驾驶模式过滤值*/
            uint16 fliter_brake_pedel_state; /*制动踏板过滤值*/
            uint16 fliter_ehi_operation_state; /*方向盘过滤值*/

            bool IsExistFault()
            {
                return (is_emerg_fault || is_general_fault);
            }

            NarrowOutputData() {}
        };
        /**********************/

    }
}
#endif // COMMONINTERFACEDATA_H