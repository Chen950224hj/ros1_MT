#ifndef CONTRO_DATA_H
#define CONTRO_DATA_H
// #include "control_data.h"
#include <iostream>
#include <vector>

namespace vehicle_params
{
// 数值仅由config/vehicle_params.yaml通过ROS参数服务器加载。
extern double wheelbase_m;
extern double wheelbase_mm;
}

struct vehicle_para
{
    double gps_x;
    double gps_y;
    double gps_yaw;
    double gps_pitch;
    double gps_v;
    // 规划参数
    double plan_x;
    double plan_y;
    double plan_v;
    double plan_yaw;
    double plan_angle;
    int path_point_num;
    int present_index;
    float min_v;
    float max_v;
    int plan_mode;
    int park_status;
    double wheel_angle;

    double Target_Speed;
    int exceeding_speed_flag = 0;
    int is_stuck_flag;
    int stucking_flag;
    int plan_size;
    bool replan_required;

    // double ADCU_BrkPedPos;//制动踏板位置

    // double ADCU_AccPedPos;//油门踏板行程
    // double ADCU_ECM_TripDistance;//单程里程
    // double IC_TotalDistance;//累计里程
    // double ADCU_ECM_EngTotalFuel;//发动机燃油消耗率
    // double FuelLevel;//燃油液位百分比
    // double ActualSpeed;//ADCU车速
    // int is_redundant_brake;//应急制动
    double acc_x;
    double acc_y;
    double acc_z;
    double gps_roll;
    double EBS_FrontAxleLeft_RelSpd;    // 前轴左轮相对速度
    double EBS_FrontAxleRight_RelSpd;   // 前轴右轮相对速度
    double EBS_RearAxle1Left_RelSpd;    // 后轴1左轮相对速度
    double EBS_RearAxle1Right_RelSpd;   // 后轴1右轮相对速度
    double EBS_RearAxle2Left_RelSpd;    // 后轴2左轮相对速度
    double EBS_RearAxle2Right_RelSpd;   // 后轴2右轮相对速度
    double EBS_RearAxle1Left_BrkPress;  // 制动压力后桥1左
    double EBS_RearAxle1Right_BrkPress; // 制动压力后桥1右
    double EBS_RearAxle2Left_BrkPress;  // 制动压力后桥2左
    double EBS_RearAxle2Right_BrkPress; // 制动压力后桥2右
    double EBS_RearAxle3Left_BrkPress;  // 制动压力后桥3左
    double EBS_RearAxle3Right_BrkPress; // 制动压力后桥3右
    double FrontLeftWheelSpeed;
	double FrontRightWheelSpeed;
	double RearLeftWheelSpeed;
	double RearRightWheelSpeed;
    double ADCU_OutShaftTq;             //变速箱输出轴扭矩
    double ADCU_OutShiftSpd;            //变速箱输出轴转速
    double ADCU_THCU_CurrentGear;       //变速箱实际档位
    double ADCU_AMTSpd;                 //AMT总成转速
    int THCU_SysAvaiDrvTq;              //动力系统可用驱动扭矩
    int THCU_SysAvaiBrkTq;              //动力系统可用回馈扭矩
    double THCU_IM_MotSpd;              //IM电机转速
    double THCU_TM_MotSpd;              //TM电机转速
    double THCU_IM_MotTq;               //IM电机扭矩
    double THCU_TM_MotTq;               //TM电机扭矩
};
struct Point
{
    double traj_x;
    double traj_y;
    double traj_yaw; // 假设yaw是以弧度为单位
    double traj_v;
    double traj_angle;
};
struct ControlCommands
{
    double targetAcceleration;
    double targetDeceleration;
};

#endif // CONTRO_DATA_H
