#include <sstream>
#include <algorithm>
#include "ros/ros.h"
#include <geometry_msgs/Twist.h>
#include <decision/msg_Decision2Ctrl.h>
#include <decision/msg_Decision2UI.h>
#include <math.h>
#include <cmath>
#include <limits>
#include <cansensor/chassis_state.h>
#include <gpscom/Gpscom.h>
#include <vehicle_plan/Plan_2_ctrl.h>
#include "model_predictive_control/tracking_control.h"
#include <decision/msg_Ctrl2Decision.h>
#include <cansensor/chassis_control.h>
#include <iostream>
#include "MPC.h"
#include "LateralController.h"
#include "lon_controller.h"
#include <ctime>
#include <iostream>
#include <unistd.h>
#include "control_data.h"
#include "logfile.h"
#include <chrono>
#include <thread>
#include <mutex>
#include "cal_index.h"
#include "SpeedCtl.h"
#include "AdaptiveBiasKalmanFilter.h"
#include "SpeedCtl_pro.h"
#include "SpeedFusion.h"
#include "wheel_slip_monitor.h" // 【WheelSlipMonitor-打滑检测】独立模块，见 wheel_slip_monitor.cpp

namespace vehicle_params
{
double wheelbase_m = 0.0;
double wheelbase_mm = 0.0;
}

model_predictive_control::tracking_control Data_test;
decision::msg_Ctrl2Decision msg_ctrl2decision;
cansensor::chassis_control mpc_control;
struct vehicle_para vehicle_para;
std::vector<Point> points;
std::vector<vehicle_plan::TrajectoryPoint> g_full_traj; // 存储完整轨迹，用于计算连续s
std::mutex globalMutex;
double last_time = 0.0;
double SteerOffset_Est = 0.0;
double SteerOffset_WinEst = 0.0;
double pi = M_PI;
int life_count = 0;
int current_gear;
int load_status;
int decision_state;
int drive_mode_state = 0;
int dump_action = 0;
// 控制参数
int auto_driving_enable;
int Parkcmd;
double min_des_plan = 0;
int turn_light_enable = 0; // 转向灯
int LowBeamReq = 0;        // 近光灯
int HighBeamReq = 0;       // 远光灯
int BlindLampReq = 0;      // 盲区灯
int FrontWorkLampReq = 0;  // 前工作照明灯
int HornReq = 0;           // 喇叭
int PlatWorkLampReq = 0;   // 平台工作照明灯
int FogLampReq = 0;        // 雾灯
float stop_dec = -5;
double end_dis = 0; // 规划终点距离，作为终点判断
double smooth_targetAcceleration = 0;
double smooth_targetDeceleration = 0;
// gps参数
int current_driving_state;
std::chrono::steady_clock::time_point lastMessageTime;
bool plan_no_message = false;
int gear_flag = 0;
double ADCU_BrkPedPos;        // 制动踏板位置
double ADCU_AccPedPos;        // 油门踏板行程
double IC_TripDistance; // 单程里程
double IC_TotalDistance;      // 累计里程
double FuelLevel;       // 燃油液位百分比
double ActualSpeed;     // ADCU车速
int is_redundant_brake; // 应急制动
double FusionSpeed;     // 融合车速 m/s
double isMPCSolverFail; // MPC无解，9初始化无解，10求解无解
int debug_mode = 0;// 1调试模式

// 将GPS坐标投影到轨迹线段上，返回车辆当前的连续s坐标（SL坐标系）
double computeVehicleS(const std::vector<vehicle_plan::TrajectoryPoint> &traj,
                       double gps_x, double gps_y)
{
    int n = traj.size();
    if (n == 0)
        return 0.0;
    if (n == 1)
        return traj[0].s;

    double best_s = 0.0;
    double best_dist2 = std::numeric_limits<double>::max();

    for (int i = 0; i < n - 1; i++)
    {
        double x0 = traj[i].x, y0 = traj[i].y;
        double x1 = traj[i + 1].x, y1 = traj[i + 1].y;
        double s0 = traj[i].s, s1 = traj[i + 1].s;

        double dx = x1 - x0;
        double dy = y1 - y0;
        double len2 = dx * dx + dy * dy;
        if (len2 < 1e-12)
            continue;

        // 投影到线段上，并clamp到[0,1]
        double t = ((gps_x - x0) * dx + (gps_y - y0) * dy) / len2;
        if (t < 0.0)
            t = 0.0;
        else if (t > 1.0)
            t = 1.0;

        double px = x0 + t * dx;
        double py = y0 + t * dy;
        double d2 = (gps_x - px) * (gps_x - px) + (gps_y - py) * (gps_y - py);

        if (d2 < best_dist2)
        {
            best_dist2 = d2;
            best_s = s0 + t * (s1 - s0);
        }
    }

    return best_s;
}

void decision2ctrl_CallBack(const decision::msg_Decision2Ctrl::ConstPtr &msg)
{

    auto_driving_enable = msg->auto_drive_allow; // 自动驾驶申请：0-自动驾驶不允许 1-自动驾驶允许
    load_status = 1;
    // turn_light_enable = msg->turn_light_enable;//转向灯
    LowBeamReq = msg->low_beam_req;              // 近光灯
    HighBeamReq = msg->high_beam_req;            // 远光灯
    BlindLampReq = msg->blind_Lamp_req;          // 盲区灯
    FrontWorkLampReq = msg->front_work_lamp_req; // 前工作照明灯
    PlatWorkLampReq = msg->plat_work_lamp_req;   // 平台工作照明灯
    FogLampReq = msg->fog_lamp_req;              // 雾灯
    HornReq = msg->horn_req;                     // 喇叭
    dump_action = msg->dump_action;
    is_redundant_brake = msg->is_redundant_brake;
    // ROS_INFO("is_redundant_brake is %d", is_redundant_brake);
}
void decision_state_CallBack(const decision::msg_Decision2UI::ConstPtr &msg)
{
    drive_mode_state = msg->drive_mode_state; // 驾驶模式状态：0-人工驾驶 1-自动驾驶 2-远程手动驾驶 3-远程自动驾驶 4-仿真模式
    decision_state = msg->action_state;       // 决策状态 1-自动行驶中 2-到达任务终点 3-障碍物停车 4-故障停车 5-卸载完成 6-等待状态 7-非自动或仿真模式 8-紧急停车
}
void vehicle_state_CallBack(const cansensor::chassis_state::ConstPtr &msg)
{
    current_gear = msg->ActualGear;
    vehicle_para.wheel_angle = atan(-1 * vehicle_params::wheelbase_mm * msg->ActualCurverature * 0.000001);
    if (drive_mode_state == 4)
    {
        vehicle_para.wheel_angle = msg->ActualCurverature;
    }
    vehicle_para.park_status = msg->park_status;
    current_driving_state = msg->ADCU_Drive_Mode;
    // int wagon_status = msg->wagon_status;
    ADCU_BrkPedPos = msg->ADCU_BrkPedPos;         // 制动踏板位置
    ADCU_AccPedPos = msg->ADCU_AccPedPos;         // 油门踏板行程
    IC_TripDistance = msg->IC_TripDistance; // 单程里程
    IC_TotalDistance = msg->IC_TotalDistance;     // 累计里程
    FuelLevel = msg->IC_FuelLevel;                                               // 燃油液位百分比
    ActualSpeed = msg->ActualSpeed;                                              // ADCU车速
    vehicle_para.EBS_FrontAxleLeft_RelSpd = msg->EBS_FrontAxleLeft_RelSpd;       // 前轴左轮相对速度
    vehicle_para.EBS_FrontAxleRight_RelSpd = msg->EBS_FrontAxleRight_RelSpd;     // 前轴右轮相对速度
    vehicle_para.EBS_RearAxle1Left_RelSpd = msg->EBS_RearAxle1Left_RelSpd;       // 后轴1左轮相对速度
    vehicle_para.EBS_RearAxle1Right_RelSpd = msg->EBS_RearAxle1Right_RelSpd;     // 后轴1右轮相对速度
    vehicle_para.EBS_RearAxle2Left_RelSpd = msg->EBS_RearAxle2Left_RelSpd;       // 后轴2左轮相对速度
    vehicle_para.EBS_RearAxle2Right_RelSpd = msg->EBS_RearAxle2Right_RelSpd;     // 后轴2右轮相对速度
    vehicle_para.EBS_RearAxle1Left_BrkPress = msg->EBS_RearAxle1Left_BrkPress;   // 制动压力后桥1左
    vehicle_para.EBS_RearAxle1Right_BrkPress = msg->EBS_RearAxle1Right_BrkPress; // 制动压力后桥1右
    vehicle_para.EBS_RearAxle2Left_BrkPress = msg->EBS_RearAxle2Left_BrkPress;   // 制动压力后桥2左
    vehicle_para.EBS_RearAxle2Right_BrkPress = msg->EBS_RearAxle2Right_BrkPress; // 制动压力后桥2右
    vehicle_para.EBS_RearAxle3Left_BrkPress = msg->EBS_RearAxle3Left_BrkPress;   // 制动压力后桥3左
    vehicle_para.EBS_RearAxle3Right_BrkPress = msg->EBS_RearAxle3Right_BrkPress; // 制动压力后桥3右
    vehicle_para.FrontLeftWheelSpeed = msg->EBS_FrontLeftWheelSpeed / 3.6;
    vehicle_para.FrontRightWheelSpeed = msg->EBS_FrontRightWheelSpeed / 3.6;
    vehicle_para.RearLeftWheelSpeed = msg->EBS_RearLeftWheelSpeed / 3.6;
    vehicle_para.RearRightWheelSpeed = msg->EBS_RearRightWheelSpeed / 3.6;
    vehicle_para.ADCU_OutShaftTq = msg->ADCU_OutShaftTq;
    vehicle_para.ADCU_OutShiftSpd = msg->ADCU_OutShiftSpd;
    vehicle_para.ADCU_THCU_CurrentGear = msg->ADCU_THCU_CurrentGear;
    vehicle_para.ADCU_AMTSpd = msg->ADCU_AMTSpd;
    vehicle_para.THCU_SysAvaiDrvTq = msg->THCU_SysAvaiDrvTq;
    vehicle_para.THCU_SysAvaiBrkTq = msg->THCU_SysAvaiBrkTq;
    vehicle_para.THCU_IM_MotSpd = msg->THCU_IM_MotSpd;
    vehicle_para.THCU_TM_MotSpd = msg->THCU_TM_MotSpd;
    vehicle_para.THCU_IM_MotTq = msg->THCU_IM_MotTq;
    vehicle_para.THCU_TM_MotTq = msg->THCU_TM_MotTq;
}

void gps_CallBack(const gpscom::Gpscom::ConstPtr &msg)
{
    vehicle_para.gps_yaw = msg->Heading * pi / 180.0;
    if (vehicle_para.gps_yaw < 0)
    {
        vehicle_para.gps_yaw = vehicle_para.gps_yaw + 2 * pi;
    }
    if (vehicle_para.gps_yaw > 2 * pi)
    {
        vehicle_para.gps_yaw = vehicle_para.gps_yaw - 2 * pi;
    }
    vehicle_para.gps_pitch = msg->Pitch;
    vehicle_para.gps_x = msg->e;
    vehicle_para.gps_y = msg->n;
    vehicle_para.gps_v = msg->vel;
    vehicle_para.acc_x = msg->acc_x; // gps x方向加速度
    vehicle_para.acc_y = msg->acc_y; // gps y方向加速度
    vehicle_para.acc_z = msg->acc_z; // gps z方向加速度
    vehicle_para.gps_roll = msg->Roll;

    if (current_gear == 2 && drive_mode_state != 4)
    {
        vehicle_para.gps_v = -vehicle_para.gps_v;
        vehicle_para.gps_pitch = -vehicle_para.gps_pitch;
        if ((vehicle_para.min_v - vehicle_para.gps_v) > 1.5)
        {
            vehicle_para.exceeding_speed_flag = 1;
        }
        else
        {
            vehicle_para.exceeding_speed_flag = 0; // 0
        }
    }
    else if (current_gear == 1)
    {
        if ((vehicle_para.gps_v - vehicle_para.max_v) > 1.5)
        {
            vehicle_para.exceeding_speed_flag = 1;
        }
        else
        {
            vehicle_para.exceeding_speed_flag = 0; // 0
        }
    }
    // 停车减速度
    stop_dec = -5;
    if (fabs(vehicle_para.gps_pitch) > 1)
    { // 坡道停车
        stop_dec = -6;
    }
    if (fabs(vehicle_para.gps_pitch) > 4)
    {
        stop_dec = -7;
    }
    if (fabs(vehicle_para.gps_pitch) > 6)
    {
        stop_dec = -8;
    }
    if (load_status == 2 && vehicle_para.gps_pitch < 0)
    { // 重载停车
        stop_dec = -8;
    }
    stop_dec = 0.6 * stop_dec;

    // 计算end_dis: 轨迹终点s - 车辆当前投影s（SL坐标系）
    if (!g_full_traj.empty() && g_full_traj.back().s > g_full_traj[0].s)
    {
        double vehicle_s = computeVehicleS(g_full_traj, vehicle_para.gps_x, vehicle_para.gps_y);
        end_dis = g_full_traj.back().s - vehicle_s;
        if (end_dis < 0)
            end_dis = 0;
    }

    //ctrl2decision_pub（msg_ctrl2decision);
}

void plan2ctrl_CallBack(const vehicle_plan::Plan_2_ctrl::ConstPtr &msg)
{
    // 找点
    lastMessageTime = std::chrono::steady_clock::now();
    size_t size = msg->trajectory_points.size();
    vehicle_para.min_v = msg->min_v;
    vehicle_para.max_v = msg->max_v;
    vehicle_para.plan_mode = msg->plan_mode;
    vehicle_para.path_point_num = msg->path_point_num;
    vehicle_para.plan_size = size;
    vehicle_para.replan_required = msg->replan_required;
    // ROS_INFO("replan_required is %d", vehicle_para.replan_required);
    int present_index = 0; // 当前点数
    points.clear();        // 清空之前的点
    Point p;
    // 检查trajectory_points是否为空
    if (size == 0 || vehicle_para.plan_mode >= 100)
    {
        g_full_traj.clear();
        end_dis = 0.0;
        present_index = 0;
        min_des_plan = 10000;
        vehicle_para.plan_x = vehicle_para.gps_x;
        vehicle_para.plan_y = vehicle_para.gps_y;
        vehicle_para.plan_v = 0;
        vehicle_para.plan_yaw = vehicle_para.gps_yaw;
        vehicle_para.plan_angle = vehicle_para.wheel_angle;
        vehicle_para.min_v = msg->min_v;
        vehicle_para.max_v = msg->max_v;
        ROS_WARN("Trajectory points is empty!");
        return;
    }
    else
    {
        cal_index cal_index;
        present_index = cal_index.Cal_index(msg->trajectory_points, vehicle_para.gps_x, vehicle_para.gps_y, vehicle_para.gps_yaw, vehicle_para.gps_v);
        vehicle_para.present_index = present_index;
        // 0.8s曲率前馈预瞄补偿118车转向延迟与惯性；轨迹点间距约0.3m。
        const double PREVIEW_TAU = 0.8;
        const int preview_max_point = 20;
        int preview_points = (PREVIEW_TAU > 0.0 && std::abs(vehicle_para.gps_v) > 0)
                             ? (int)std::round(std::abs(vehicle_para.gps_v) * PREVIEW_TAU / 0.3) : 0;
        preview_points = std::max(0, std::min(preview_points, preview_max_point));
        const int match_index = std::min(present_index + preview_points, static_cast<int>(size) - 1);
        ROS_INFO("match_index is %d", match_index);
        g_full_traj = msg->trajectory_points; // 存储完整轨迹，供GPS回调计算end_dis
        vehicle_para.plan_x = msg->trajectory_points[present_index].x;
        vehicle_para.plan_y = msg->trajectory_points[present_index].y;
        vehicle_para.plan_v = msg->trajectory_points[present_index].speed;
        vehicle_para.plan_yaw = msg->trajectory_points[present_index].yaw;
        if (vehicle_para.plan_yaw < 0)
        {
            vehicle_para.plan_yaw = vehicle_para.plan_yaw + 2 * pi;
        }
        if (vehicle_para.plan_yaw > 2 * pi)
        {
            vehicle_para.plan_yaw = vehicle_para.plan_yaw - 2 * pi;
        }
        double plan_angle_deg = msg->trajectory_points[present_index].angle;
        vehicle_para.plan_angle = -1 * plan_angle_deg * pi / 180.0;
        min_des_plan = (vehicle_para.plan_y - vehicle_para.gps_y) * cos(vehicle_para.gps_yaw) - (vehicle_para.plan_x - vehicle_para.gps_x) * sin(vehicle_para.gps_yaw);
        // ROS_INFO("plan: x=%.2f, plan_y=%.2f, plan_yaw=%.2f", vehicle_para.plan_x, vehicle_para.plan_y, vehicle_para.plan_yaw);
        // ROS_INFO("min_dis is %.2f", min_des_plan);
        for (int i = 0; i < 50; ++i)
        {
            if (match_index + i < size) 
            {
                // 如果索引在范围内，直接取值
                p.traj_x = msg->trajectory_points[match_index + i].x;
                p.traj_y = msg->trajectory_points[match_index + i].y;
                p.traj_yaw = msg->trajectory_points[match_index + i].yaw;
                p.traj_v = msg->trajectory_points[match_index + i].speed;
                p.traj_angle = -1 * msg->trajectory_points[match_index + i].angle * pi / 180.0;
            }
            else
            {
                // 如果索引超出范围，填充最后一个值
                p.traj_x = msg->trajectory_points[size - 1].x;
                p.traj_y = msg->trajectory_points[size - 1].y;
                p.traj_yaw = msg->trajectory_points[size - 1].yaw;
                p.traj_v = msg->trajectory_points[size - 1].speed;
                p.traj_angle = -1 * msg->trajectory_points[size - 1].angle * pi / 180.0;
            }
            points.push_back(p);
        }
    }

    // std::cout << "end_dis:" << std::endl << end_dis << std::endl;
    // ROS_INFO("present_index %d",present_index);
    // std::cout << "point size: " << points.size() << std::endl;
}

int main(int argc, char **argv)
{
    int HAS_flag = 1; // 上坡起步标志
    int count = 0;
    int arrived_flag = 0;
    double angle = 0;
    double v;
    double tgacc;
    double deta_x;
    double deta_y;
    double cal_time;
    double run_time;
    double Acc_bd;
    double Dec_bd;
    double delta_v;
    double pitch_court = 1;
    bool flag = 1;
    double current_time;
    double SteerAng_rad;
    double observed_yaw_rad;
    double YawRate_Cal;
    double YawRate_Est;
    double chassis_speed_mps;
    isMPCSolverFail = 0;

    ros::init(argc, argv, "model_predictive_control");
    ros::NodeHandle n;
    double configured_wheelbase = 0.0;
    if (!n.getParam("vehicle_params/wheelbase_m", configured_wheelbase)
        || !std::isfinite(configured_wheelbase) || configured_wheelbase <= 0.0)
    {
        ROS_ERROR("Missing or invalid ROS param: vehicle_params/wheelbase_m");
        return 1;
    }
    vehicle_params::wheelbase_m = configured_wheelbase;
    vehicle_params::wheelbase_mm = configured_wheelbase * 1000.0;
    ROS_INFO("Vehicle wheelbase: %.3f m", vehicle_params::wheelbase_m);

    // 必须在轴距配置加载后构造控制器和估计器。
    MPC Mpc;
    LateralController lateral_controller;
    lon_controller lon_controller1;
    AdaptiveBiasKalmanFilter KfEstimator;
    logfile log_;
    SpeedCtl speedctl1; // 实例化油门刹车控制类
    LongitudinalController SpeedCtl;
    SpeedFusion speedfusion;
    ROS_INFO("ZL-DQ-KK-ZT115G-OO1-control-1.0.8 118EV");
    ROS_INFO("2026-09-02 sy");//新增打滑标志
    ros::Rate loop_rate(10);
    ros::AsyncSpinner spinner(1);
    // 订阅底盘信息、gps、plan话题
    ros::Subscriber vehicle_state_sub = n.subscribe("chassis_state", 1000, vehicle_state_CallBack);        
    ros::Subscriber gps_sub = n.subscribe("gps_data", 1000, gps_CallBack);                                 
    ros::Subscriber plan2ctrl_sub = n.subscribe("plan_info_ctrl", 1000, plan2ctrl_CallBack);               
    ros::Subscriber decision_conmand_sub = n.subscribe("msg_decision2ctrl", 1000, decision2ctrl_CallBack); 
    ros::Subscriber decisionstate_sub = n.subscribe("msg_decision2UI", 1000, decision_state_CallBack);     
    
    ros::Publisher log_pub = n.advertise<model_predictive_control::tracking_control>("Data_test", 1000);
    ros::Publisher ctrl2decision_pub = n.advertise<decision::msg_Ctrl2Decision>("msg_ctrl2decision", 1000);
    ros::Publisher control_pub = n.advertise<cansensor::chassis_control>("mpc_control", 1000);
    while (ros::ok())
    {
        clock_t start_run, end_run;
        start_run = clock();
        // ROS_INFO("start");
        // ROS_INFO("auto_driving_enable2 is %d",auto_driving_enable);
        life_count++;
        if (life_count > 15)
        {
            life_count = 0;
        }
        msg_ctrl2decision.life_count = life_count;

        current_time = ros::Time::now().toSec();
        // ROS_INFO("current_time is %f", current_time);
        SteerAng_rad = vehicle_para.wheel_angle - SteerOffset_Est;
        // ROS_INFO("True_wheel_angle is %f", SteerAng_rad*57.3);
        observed_yaw_rad = vehicle_para.gps_yaw;
        // ROS_INFO("observed_yaw_rad is %f", observed_yaw_rad*57.3);
        KfEstimator.setVelocity(vehicle_para.gps_v, SteerAng_rad); // 设置当前速度
        // 首次调用时不更新
        if (last_time > 0)
        {
            KfEstimator.predict(SteerAng_rad);
            KfEstimator.update(observed_yaw_rad, current_time);
            KfEstimator.updateWindowEstimate(SteerAng_rad);
        }
        last_time = current_time;
        SteerOffset_Est = KfEstimator.getEstimatedBias();
        // [FIX 2026-11-04] 内部单位为弧度，原限幅±4.0rad(≈±229°)形同虚设；改为±4°(≈0.07rad)防发散
        const double STEER_OFFSET_LIMIT_RAD = 4.0 / 57.3;  // ±4°
        SteerOffset_Est = (SteerOffset_Est < -STEER_OFFSET_LIMIT_RAD) ? -STEER_OFFSET_LIMIT_RAD
                       : (SteerOffset_Est >  STEER_OFFSET_LIMIT_RAD) ?  STEER_OFFSET_LIMIT_RAD
                                                                     :  SteerOffset_Est;
        SteerOffset_Est = 0;  // [TEST 2026-11-04] A/B对照实验：强制零偏为0，验证末段右偏是否由零偏估计发散引起。验证完毕请改回注释！
        YawRate_Cal = KfEstimator.getCalculatedYawRate();
        YawRate_Est = KfEstimator.getEstimatedYawRate();
        SteerOffset_WinEst = KfEstimator.getWindowBiasEstimate();

        if(vehicle_para.gps_v >= 0){
            chassis_speed_mps = ActualSpeed/3.6;
        }else{
            chassis_speed_mps = -ActualSpeed/3.6;
        }
        FusionSpeed = speedfusion.update(chassis_speed_mps, vehicle_para.gps_v);

        //log_.msg2log(Data_test, vehicle_para, dump_action, ADCU_BrkPedPos, ADCU_AccPedPos, IC_TripDistance, IC_TotalDistance, FuelLevel, ActualSpeed, FusionSpeed, isMPCSolverFail);

        if (auto_driving_enable == 1)
        { // 自动驾驶
            mpc_control.auto_driving_enable = 1;
            msg_ctrl2decision.is_slip = 0;
            Data_test.fl_slip = 0;
            Data_test.fr_slip = 0;
            Data_test.rl_slip = 0;
            Data_test.rr_slip = 0;
            
            auto now = std::chrono::steady_clock::now();
            if ((now - lastMessageTime > std::chrono::seconds(1)) && abs(vehicle_para.gps_v) > 0.2 && (vehicle_para.plan_mode > 0 && vehicle_para.plan_mode < 100))
            {
                std::cout << "Callback function did not receive message within timeout." << std::endl;
                plan_no_message = true;
            }
            else
            {
                plan_no_message = false;
            }
            msg_ctrl2decision.plan_message_error = plan_no_message;

            if (is_redundant_brake == 1)
            { // 应急停车
                mpc_control.Parkcmd = 0;
                mpc_control.TargetThrottle = 0;
                mpc_control.TargetCurverature = 0;
                mpc_control.TargetDec = stop_dec;
                mpc_control.IPC_RedunBrkReq = 1;
            }
            else
            {
                mpc_control.IPC_RedunBrkReq = 0;
                if ((current_driving_state == 1 || drive_mode_state == 4) && debug_mode == 0)
                {
                    // mpc_control.Parkcmd = 2;
                    // msg_ctrl2decision.exceeding_speed_limit = 1;
                    // ROS_INFO("exceeding_speed_limit is %d",msg_ctrl2decision.exceeding_speed_limit);
                    // ROS_INFO("auto");
                    log_.msg2log(Data_test, vehicle_para, dump_action, ADCU_BrkPedPos, ADCU_AccPedPos, IC_TripDistance, IC_TotalDistance, FuelLevel, ActualSpeed, FusionSpeed, isMPCSolverFail);
                    log_.run_rm();
                    msg_ctrl2decision.exceeding_speed_limit = vehicle_para.exceeding_speed_flag;

                    msg_ctrl2decision.is_stuck = vehicle_para.is_stuck_flag;
                    if ((current_gear == 1 && vehicle_para.plan_v < 0) || (current_gear == 2 && vehicle_para.plan_v > 0))
                    {
                        msg_ctrl2decision.is_plan_vel_normal = 1;
                    }
                    else
                    {
                        msg_ctrl2decision.is_plan_vel_normal = 0;
                    }

                    // mpc_control.turn_light_enable = turn_light_enable; //转向灯
                    mpc_control.LowBeamReq = LowBeamReq;             // 近光灯
                    mpc_control.HighBeamReq = HighBeamReq;           // 远光灯
                    mpc_control.BlindLampReq = BlindLampReq;         // 盲区灯
                    mpc_control.FrontWorkLampReq = FrontWorkLampReq; // 前工作照明灯
                    mpc_control.HornReq = HornReq;                   // 喇叭
                    mpc_control.PlatWorkLampReq = PlatWorkLampReq;   // 平台工作照明灯
                    mpc_control.FogLampReq = FogLampReq;             // 雾灯
                    mpc_control.load_status = load_status;           //装载状态1空载2满载3半载
                    if (dump_action != 0)
                    {
                        ROS_INFO("dump_action is %d", dump_action);
                        if (dump_action == 1) // 卸料动作
                        {
                            mpc_control.Parkcmd = 1;
                            mpc_control.unload_request = 1;
                            mpc_control.TargetGear = 0;
                            mpc_control.TargetThrottle = 0;
                            mpc_control.TargetDec = 0;
                        }
                        else if (dump_action == 2) // 保持前进
                        {
                            mpc_control.TargetGear = 1;
                            mpc_control.TargetThrottle = 0;
                            mpc_control.TargetDec = -3;
                            if (current_gear == 1)
                            {
                                mpc_control.TargetThrottle = 10;
                                mpc_control.TargetDec = 0;
                                mpc_control.TargetCurverature = 0;
                                mpc_control.Parkcmd = 2;
                                mpc_control.unload_request = 2;
                                if (load_status == 2)
                                {
                                    mpc_control.TargetThrottle = 20;
                                }
                            }
                        }
                        else if (dump_action == 4) // 静止
                        {
                            mpc_control.TargetThrottle = 0;
                            mpc_control.TargetDec = -3;
                            mpc_control.Parkcmd = 1;
                            mpc_control.TargetCurverature = 0;
                            mpc_control.unload_request = 2;
                            mpc_control.TargetGear = 0;
                        }
                        else if (dump_action == 3) // 车斗回落
                        {
                            mpc_control.TargetThrottle = 0;
                            mpc_control.TargetDec = 0;
                            mpc_control.TargetCurverature = 0;
                            mpc_control.Parkcmd = 1;
                            mpc_control.unload_request = 3;
                            mpc_control.TargetGear = 0;
                        }
                    }
                    else
                    {
                        if (vehicle_para.plan_mode == 1 || vehicle_para.plan_mode == 2 || vehicle_para.plan_mode == 3 || vehicle_para.plan_mode == 4 || vehicle_para.plan_mode == 5 || vehicle_para.plan_mode >= 100 || vehicle_para.plan_v == 0)
                        {
                            // ROS_INFO("plan");
                            mpc_control.unload_request = 0;
                            // if (((vehicle_para.plan_mode == 100 || vehicle_para.plan_mode == 101) && fabs(vehicle_para.gps_v) <= 0.5) || ((end_dis < 0.5 && abs(vehicle_para.gps_v) > 1) || (end_dis < 0.3 && abs(vehicle_para.gps_v) <= 1) && vehicle_para.plan_mode !=1) || vehicle_para.plan_mode >= 102 || (abs(vehicle_para.path_point_num - vehicle_para.present_index) <= 3 && vehicle_para.plan_mode == 1) || plan_no_message == true){
                            if (((vehicle_para.plan_mode == 100 || vehicle_para.plan_mode == 101) && fabs(vehicle_para.gps_v) <= 0.5) || vehicle_para.plan_mode >= 102 || plan_no_message == true || decision_state == 6 || decision_state == 10 || end_dis <= 0.15)
                            {
                                // ROS_INFO("stop");
                                // ROS_INFO("vehicle_para.path_point_num is %d",vehicle_para.path_point_num);
                                // ROS_INFO("vehicle_para.present_index is %d",vehicle_para.present_index);

                                gear_flag = 0;
                                msg_ctrl2decision.start_shift_normal = 0;
                                angle = vehicle_para.wheel_angle;
                                vehicle_para.Target_Speed = vehicle_para.gps_v;
                                if (fabs(vehicle_para.gps_v) < 0.1 || fabs(ActualSpeed) < 0.1)
                                {
                                    mpc_control.Parkcmd = 1;
                                    mpc_control.TargetThrottle = 0;
                                    mpc_control.TargetCurverature = 0;
                                    // std::this_thread::sleep_for(std::chrono::seconds(1));
                                    if ((vehicle_para.park_status == 1 || drive_mode_state == 4) && vehicle_para.plan_mode != 100)
                                    {
                                        mpc_control.TargetGear = 0;
                                        mpc_control.TargetDec = 0;
                                        mpc_control.TargetThrottle = 0;
                                        mpc_control.TargetCurverature = 0;
                                        // std::this_thread::sleep_for(std::chrono::seconds(1));
                                        if (vehicle_para.plan_mode < 100 && current_gear == 0)
                                        {
                                            arrived_flag = 1;
                                            lon_controller1.stuck_clc(vehicle_para.plan_mode);
                                            vehicle_para.is_stuck_flag = 0;
                                            vehicle_para.is_stuck_flag = 0;
                                        }
                                        ROS_INFO("arrived");
                                    }
                                }
                                else
                                {
                                    mpc_control.TargetDec = stop_dec;
                                    mpc_control.TargetThrottle = 0;
                                    mpc_control.TargetCurverature = 0;
                                    arrived_flag = 0;
                                    // std::this_thread::sleep_for(std::chrono::seconds(10));
                                }
                            }
                            else
                            {
                                arrived_flag = 0;
                                
                                // 输出档位信息
                                if (current_gear == 0)
                                {
                                    HAS_flag = 1; // 起步标志
                                    count = 0;
                                    angle = vehicle_para.wheel_angle;
                                    vehicle_para.Target_Speed = vehicle_para.gps_v;
                                    if ((vehicle_para.plan_mode < 100 && fabs(vehicle_para.wheel_angle - vehicle_para.plan_angle) > 100 && drive_mode_state != 4))
                                    { // 原地转向
                                        mpc_control.TargetCurverature = (-1 * (tan(vehicle_para.plan_angle)) * 1000000 / vehicle_params::wheelbase_mm);
                                        mpc_control.Parkcmd = 1;
                                        mpc_control.TargetDec = stop_dec;
                                        mpc_control.TargetThrottle = 0;
                                    }
                                    else
                                    {
                                        gear_flag += 1;
                                        if (gear_flag >= 300)
                                        {
                                            msg_ctrl2decision.start_shift_normal = 1;
                                        }
                                        else
                                        {
                                            msg_ctrl2decision.start_shift_normal = 0;
                                        }
                                        if (vehicle_para.plan_v < 0)
                                        {
                                            mpc_control.TargetGear = 2;
                                            mpc_control.Parkcmd = 1;
                                            mpc_control.TargetDec = stop_dec;
                                            mpc_control.TargetThrottle = 0;
                                        }
                                        if (vehicle_para.plan_v > 0)
                                        {
                                            mpc_control.TargetGear = 1;
                                            mpc_control.Parkcmd = 1;
                                            mpc_control.TargetDec = stop_dec;
                                            mpc_control.TargetThrottle = 0;
                                        }
                                    }
                                    // ROS_INFO("current_gear is %d",current_gear);
                                }
                                else
                                {

                                    msg_ctrl2decision.start_shift_normal = 0;
                                    gear_flag = 0;
                                    // ROS_INFO("cal");
                                    // min_des_plan = std::sqrt(std::pow((vehicle_para.gps_x - vehicle_para.plan_x),2)+std::pow((vehicle_para.gps_y - vehicle_para.plan_y),2));
                                    clock_t start, end;
                                    start = clock();
                                    // auto result= Mpc.mpcControl(vehicle_para.gps_x, vehicle_para.gps_y, vehicle_para.gps_yaw, vehicle_para.gps_v, vehicle_para.gps_pitch, vehicle_para.wheel_angle,points, vehicle_para.min_v, vehicle_para.max_v);
                                     double max_v_temp = vehicle_para.max_v;
                                     if (vehicle_para.plan_v > 0 && vehicle_para.plan_v < vehicle_para.max_v)
                                     {
                                         max_v_temp = vehicle_para.plan_v + 0.1;
                                     }
                                     
                                    auto result = Mpc.mpcControl(vehicle_para.gps_x, vehicle_para.gps_y, vehicle_para.gps_yaw, vehicle_para.gps_v, vehicle_para.gps_pitch, vehicle_para.wheel_angle, points, vehicle_para.min_v, max_v_temp, vehicle_para.Target_Speed, angle);
                                    end = clock();
                                    cal_time = double(end - start) / CLOCKS_PER_SEC;
                                    vehicle_para.Target_Speed = std::get<0>(result);
                                    angle = std::get<1>(result);
                                    const bool use_frenet_lateral = !points.empty()
                                        && std::abs(vehicle_para.plan_v) > 0.0
                                        && std::abs(vehicle_para.gps_v) > 0.05
                                        && vehicle_para.plan_v * vehicle_para.gps_v > 0.0;
                                    if (use_frenet_lateral)
                                    {
                                        angle = lateral_controller.calculate(
                                            vehicle_para.plan_x, vehicle_para.plan_y, vehicle_para.plan_yaw,
                                            vehicle_para.plan_angle, points.front().traj_angle,
                                            vehicle_para.gps_x, vehicle_para.gps_y, vehicle_para.gps_yaw,
                                            vehicle_para.gps_v, vehicle_para.wheel_angle, angle);
                                    }
                                    angle = angle - SteerOffset_Est;
                                    isMPCSolverFail = std::get<2>(result);
                                    //ROS_INFO("vehicle_para.Target_Speed is %f", vehicle_para.Target_Speed);
                                    mpc_control.Parkcmd = 2;
                                    WheelSlipMonitor_Update(vehicle_para.gps_v, vehicle_para.FrontLeftWheelSpeed, vehicle_para.FrontRightWheelSpeed,
                                        vehicle_para.RearLeftWheelSpeed, vehicle_para.RearRightWheelSpeed);
                                    int slip_cnt =(slip_wheel_flag & 1 ? 1 : 0)+(slip_wheel_flag & 2 ? 1 : 0)+(slip_wheel_flag & 4 ? 1 : 0)+(slip_wheel_flag & 8 ? 1 : 0);
                                    msg_ctrl2decision.is_slip = (slip_cnt >= 2) ? 1 : 0;                                    
                                    Data_test.fl_slip = (slip_wheel_flag & 1 ? 1 : 0);
                                    Data_test.fr_slip = (slip_wheel_flag & 2 ? 1 : 0);
                                    Data_test.rl_slip = (slip_wheel_flag & 4 ? 1 : 0);
                                    Data_test.rr_slip = (slip_wheel_flag & 8 ? 1 : 0);

                                    // 输出转角
                                    if (drive_mode_state == 4)
                                    {
                                        mpc_control.TargetCurverature = angle;
                                        // ROS_INFO("drive_mode_state is %d",drive_mode_state);
                                    }
                                    else
                                    {
                                        //double angle_left_out = atan(5.575 / (5.575 / tan(angle) - 2.955 / 2));           // 输出左轮控制转角
                                        //mpc_control.TargetCurverature = (-1 * (tan(angle_left_out)) * 1000000 / vehicle_params::wheelbase_mm); // 弧度转曲率
                                        mpc_control.TargetCurverature = (-1 * tan(angle)* 1000000 / vehicle_params::wheelbase_mm);
                                        //if (fabs(angle)<0.017){
                                        //    mpc_control.TargetCurverature = 0;
                                        //}
                                    }
                                    // 输出目标油门/刹车
                                    if (vehicle_para.gps_pitch > 2 && load_status == 2 && HAS_flag == 1 && count <= 20)
                                    { // 上坡起步
                                        mpc_control.TargetThrottle = 35 + int(vehicle_para.gps_pitch) * 3;
                                        mpc_control.TargetDec = 0;
                                        count = count + 1;
                                        mpc_control.Parkcmd = 1;
                                        if (count >= 10)
                                        {
                                            mpc_control.Parkcmd = 2;
                                        }
                                        ROS_INFO("EPB");
                                    }
                                    else
                                    { // 正常行驶

                                        // vehicle_para.gps_pitch = 0.015*pitch_court;
                                        // pitch_court = pitch_court + 1;
                                        // 新油门刹车标定
                                        delta_v = std::get<3>(result);
                                        //ROS_INFO("delta_v is %f", delta_v);
                                        SpeedCtl.update(delta_v/0.1, vehicle_para.gps_v, vehicle_para.Target_Speed, Acc_bd, Dec_bd, vehicle_para.stucking_flag);



                                        auto result2 = lon_controller1.Lon_Controller(vehicle_para.Target_Speed, vehicle_para.gps_v, vehicle_para.gps_pitch, vehicle_para.plan_angle, load_status, drive_mode_state, vehicle_para.max_v, vehicle_para.plan_v);

                                        if (drive_mode_state == 4)
                                        {
                                            mpc_control.TargetThrottle = std::get<0>(result2);
                                            mpc_control.TargetDec = std::get<1>(result2);
                                        }
                                        else{
                                            mpc_control.TargetThrottle = Acc_bd;
                                            mpc_control.TargetDec = Dec_bd;
                                        }

                                        // 油门刹车平滑
                                        static double previous_targetAcceleration = mpc_control.TargetThrottle;
                                        static double previous_targetDeceleration = mpc_control.TargetDec;
                                        const double smoothingFactor = 0.4;
                                        if (mpc_control.TargetThrottle > 0)
                                        {
                                            smooth_targetAcceleration =
                                                (1 - smoothingFactor) * previous_targetAcceleration +
                                                smoothingFactor * mpc_control.TargetThrottle;
                                            smooth_targetDeceleration = 0;
                                        }
                                        else
                                        {
                                            smooth_targetDeceleration =
                                                (1 - smoothingFactor) * previous_targetDeceleration +
                                                smoothingFactor * mpc_control.TargetDec;
                                            smooth_targetAcceleration = 0;
                                        }
                                        previous_targetAcceleration = smooth_targetAcceleration;
                                        previous_targetDeceleration = smooth_targetDeceleration; // Update previous commands for the next iteration

                                        mpc_control.TargetThrottle = smooth_targetAcceleration;
                                        mpc_control.TargetDec = smooth_targetDeceleration;
                                        if (drive_mode_state == 4)
                                        {
                                            mpc_control.TargetThrottle = std::get<0>(result2);
                                            mpc_control.TargetDec = std::get<1>(result2);
                                        }
                                        vehicle_para.is_stuck_flag = std::get<2>(result2);
                                        vehicle_para.stucking_flag = std::get<3>(result2);
                                        msg_ctrl2decision.is_stuck = vehicle_para.is_stuck_flag;
                                    }
                                }
                            }
                        }
                    }
                }
                if ((current_driving_state == 1 || drive_mode_state == 4) && debug_mode == 1)
                {
                    ROS_INFO("debug");
                    log_.run_rm();
                    mpc_control.auto_driving_enable = 1;
                    mpc_control.unload_request = 0;
                    mpc_control.load_status = 1;
                    mpc_control.TargetCurverature = 0;//根据实际曲率改，左正右负
                    mpc_control.unload_request = 0;
                    mpc_control.IPC_EACReq = 2;
                    static int speed_limit = 0;
                    if (vehicle_para.gps_v < 4 && speed_limit == 0){//限速
                        mpc_control.TargetGear = 1;
                        if (current_gear == 1){
                            mpc_control.Parkcmd = 2;
                            if (vehicle_para.park_status == 2){
                                mpc_control.TargetThrottle = 30;//油门：0、10、20、30、40、50、60。。
                                mpc_control.TargetDec = 0;
                            }
                            else{
                                mpc_control.TargetThrottle = 0;
                                mpc_control.TargetDec = 0;
                            }
                        }
                        else{
                            mpc_control.TargetThrottle = 0;
                            mpc_control.TargetDec = 0;
                        }
                    }
                    else{
                        speed_limit = 1;
                        mpc_control.TargetThrottle = 0;
                        mpc_control.TargetDec = -3; //刹车：-0.2、-0.4、-0.6、-0.8、-1、-1.5、-2、-3
                        if (vehicle_para.gps_v < 0.3){
                            mpc_control.TargetGear = 0;
                            mpc_control.Parkcmd = 1;
                        }
                    }

                    
                    
                }
            }
        }

        else
        { // 人工驾驶
            mpc_control.auto_driving_enable = 0;
            WheelSlipMonitor_Reset(); // 【WheelSlipMonitor-打滑检测】退出智驾清空打滑状态
            mpc_control.load_status = load_status;
            gear_flag = 0;
            msg_ctrl2decision.start_shift_normal = 0;
            mpc_control.TargetThrottle = 0;
            mpc_control.TargetDec = 0;
            mpc_control.TargetCurverature = 0;
            mpc_control.TargetGear = 0;
            mpc_control.unload_request = 0;
            mpc_control.Parkcmd = 1;
            arrived_flag = 0;
            HAS_flag = 1; // 上坡起步标志
            count = 0;
            vehicle_para.plan_mode = -1;
            lon_controller1.stuck_clc(vehicle_para.plan_mode);
            turn_light_enable = 0;
            LowBeamReq = 0;       // 近光灯
            HighBeamReq = 0;      // 远光灯
            BlindLampReq = 0;     // 盲区灯
            FrontWorkLampReq = 0; // 前工作照明灯
            HornReq = 0;          // 喇叭
            PlatWorkLampReq = 0;  // 平台工作照明灯
            FogLampReq = 0;       // 雾灯
            vehicle_para.is_stuck_flag = 0;
            vehicle_para.is_stuck_flag = 0;
            msg_ctrl2decision.is_slip = 0;
            msg_ctrl2decision.is_stuck = 0;
            msg_ctrl2decision.plan_message_error = 0;
            vehicle_para.exceeding_speed_flag = 0; // 此处需发布msg_ctrl2decision和mpc_control两个话题
            plan_no_message = false;
            msg_ctrl2decision.exceeding_speed_limit = 0;
            // lon_controller.is_stuck = 0;
            angle = vehicle_para.wheel_angle;
            vehicle_para.Target_Speed = vehicle_para.gps_v;
            Data_test.fl_slip = 0;
            Data_test.fr_slip = 0;
            Data_test.rl_slip = 0;
            Data_test.rr_slip = 0;
        }
        
        if (mpc_control.TargetDec < -3){
            mpc_control.TargetDec = -3;
            }
        time_t now = time(NULL);
        char ch[64] = {0};
        strftime(ch, sizeof(ch) - 1, "%Y-%m-%d %H:%M:%S", localtime(&now));
        end_run = clock();
        run_time = double(end_run - start_run) / CLOCKS_PER_SEC;
        Data_test.Drive_mode = drive_mode_state;
        Data_test.decision_state = decision_state;
        Data_test.park_status = vehicle_para.park_status;
        Data_test.eror = min_des_plan;
        Data_test.stucking_flag = vehicle_para.stucking_flag;
        Data_test.cur_x = vehicle_para.gps_x;
        Data_test.cur_y = vehicle_para.gps_y;
        Data_test.cur_yaw = vehicle_para.gps_yaw * 57;
        Data_test.cur_vel = vehicle_para.gps_v; 
        Data_test.cur_angle = vehicle_para.wheel_angle * 57;
        Data_test.tar_x = vehicle_para.plan_x;
        Data_test.tar_y = vehicle_para.plan_y;
        Data_test.tar_yaw = vehicle_para.plan_yaw * 57;
        Data_test.tar_vel = vehicle_para.plan_v;
        Data_test.tar_angle = vehicle_para.plan_angle * 57;
        Data_test.ctr_Gear = mpc_control.TargetGear;           // 档位
        Data_test.ctr_vel = vehicle_para.Target_Speed;         // 目标车速
        Data_test.ctr_angle = angle * 57;                      // 目标转角
        Data_test.TargetCurve = mpc_control.TargetCurverature; // 目标曲率
        Data_test.Acc = mpc_control.TargetThrottle;            // 目标加速度
        Data_test.Dec = mpc_control.TargetDec;                 // 减速度
        Data_test.Parkcmd = mpc_control.Parkcmd;               // 手刹
        Data_test.plan_mode = vehicle_para.plan_mode;
        Data_test.unload_request = mpc_control.unload_request;
        Data_test.arrived_flag = arrived_flag;
        Data_test.pitch = vehicle_para.gps_pitch;
        Data_test.date_time = ch;
        Data_test.is_stuck = msg_ctrl2decision.is_stuck;
        Data_test.exceeding_speed_limit = msg_ctrl2decision.exceeding_speed_limit;
        Data_test.plan_vel_normal = msg_ctrl2decision.is_plan_vel_normal;
        Data_test.load_status = load_status;
        Data_test.cur_gear = current_gear;
        Data_test.cal_time = cal_time;
        Data_test.publish_time = run_time;
        Data_test.turn_light_enable = turn_light_enable; // 转向灯
        Data_test.LowBeamReq = LowBeamReq;               // 近光灯
        Data_test.HighBeamReq = HighBeamReq;             // 远光灯
        Data_test.BlindLampReq = BlindLampReq;           // 盲区灯
        Data_test.FrontWorkLampReq = FrontWorkLampReq;   // 前工作照明灯
        Data_test.HornReq = HornReq;                     // 喇叭
        Data_test.PlatWorkLampReq = PlatWorkLampReq;     // 平台工作照明灯
        Data_test.FogLampReq = FogLampReq;               // 雾灯
        Data_test.end_dis = end_dis;
        Data_test.plan_size = vehicle_para.plan_size;
        Data_test.replan_required = vehicle_para.replan_required;
        Data_test.present_index = vehicle_para.present_index;
        Data_test.plan_message_error = plan_no_message;
        Data_test.gear_fail = msg_ctrl2decision.start_shift_normal;
        Data_test.is_redundant_brake = is_redundant_brake;
        Data_test.SteerOffset_Est = SteerOffset_Est * 57.3;
        Data_test.SteerOffset_WinEst = -SteerOffset_WinEst * 57.3;
        Data_test.is_slip_flag = msg_ctrl2decision.is_slip;
        // log_.msg2log(Data_test);
        // log_.run_rm();
        // cal_time
        // float64 publish_time
        // 故障停车或终点停车
        control_pub.publish(mpc_control);
        log_pub.publish(Data_test);
        ctrl2decision_pub.publish(msg_ctrl2decision);
        ros::spinOnce();
        loop_rate.sleep();
    }
    ros::waitForShutdown();
    return 0;
}
