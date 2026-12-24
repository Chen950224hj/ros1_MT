// mqtt
#include "mqtt/mqtt_client.h"
#include <string>
#include <nlohmann/json.hpp>

#include <iostream>
#include <sstream>
#include "ros/ros.h"
#include "ros/console.h"
#include <ros/package.h>
#include <mutex>
#include <system_error>
#include "std_msgs/String.h"

#include <cstdio>   // for snprintf
#include <memory>
#include <stdio.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/fcntl.h>
#include <netinet/in.h>
#include <string.h>

#include <unistd.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <arpa/inet.h>

#include <mqtt/BrainCommand.h>
#include <mqtt/BrainTask.h>
#include <mqtt/BrainSwitch.h>
#include <mqtt/Detour.h>
#include <mqtt/BrainTempVel.h>
#include <mqtt/BrainLight.h>
#include <mqtt/BrainHorn.h>

#include <mqtt/RouteData.h>
#include <mqtt/LinesData.h>
#include <mqtt/ActionData.h>
#include <mqtt/Comm.h>
#include <mqtt/GPSData.h>
#include <mqtt/UploadData.h>
#include <mqtt/BackendReply.h>
#include <mqtt/IsContinue.h>
#include <mqtt/ParkPotPark.h>
#include <mqtt/FollowDistance.h>
#include <mqtt/OverTaking.h>
//#include <mqtt/LoadTask.h>

#include <decision/TruckState.h>
#include <decision/TruckAck.h>
#include <decision/TruckAvoid.h>

#include <common/PlanInfo.h>
#include "common/ObsInfo.h"
#include "common/Mqtt2Planning.h"
#include "common/VehicleType.h"
#include "common/VehiclePose.h"
#include "common/TrajectoryPoint.h"
#include "common/Planning2Mqtt.h"
#include "vehicle_plan/stop_obs.h"
#include "vehicle_plan/DetourObs.h"
#include <common/Planning2Decision.h>
#include <common/DynamicObjectArray.h>
#include <geometry_msgs/Point32.h>
#include <geometry_msgs/Polygon.h>

#include <model_predictive_control/tracking_control.h>
#include <cansensor/chassis_state.h>
#include <cansensor/gateway.h>
#include <cansensor/chassis_control.h>
#include <decision/msg_Decision2Ctrl.h>
#include <cansensor/can_state.h>
#include <obstacle_msg/mapping_status.h>
#include <obstacle_msg/wall_status.h>
#include <obstacle_msg/Point2DArray.h>

#include <behavior/ObjectInfo.h>
#include <behavior/BehaviorInfo.h>

#include <spdlog/spdlog.h>
#include <spdlog/sinks/basic_file_sink.h>
#include <ctime>
#include <iomanip>

#include <thread>

#include <filesystem>
#include "miniocpp/client.h"
#include "miniocpp/credentials.h"

#include <ros/time.h>
static ros::Time g_last_traj_stamp; // 最近一次收到轨迹的时间
static constexpr double TRAJ_TIMEOUT = 3.0;

using json = nlohmann::json;
using namespace std;
namespace fs = std::filesystem;

std::shared_ptr<spdlog::logger> logger;

decision::TruckState TruckStateMsg;
decision::TruckAck TruckAckMsg;
decision::TruckAvoid TruckAvoidMsg;
mqtt::GPSData GPSMsg;
mqtt::UploadData UploadMsg;
behavior::ObjectInfo ObjectMsg;
mqtt::BackendReply BackendMsg;
behavior::BehaviorInfo BehaviorMsg;

mqtt::IsContinue IsContinueMsg;
mqtt::ParkPotPark ParkPotParkMsg;

mqtt::FollowDistance FollowDistanceMsg;
mqtt::OverTaking OverTakingMsg;

common::Mqtt2Planning MqttToPlanMsg;
// common::Planning2Mqtt PlanToMqttMsg;
// model_predictive_control::tracking_control CtrlMsg;
// cansensor::chassis_state ChassisStateMsg;
// cansensor::chassis_control ChassisCtrlMsg;
// decision::msg_Decision2Ctrl Decision2CtrlMsg;

mqtt_client *mqtt_client_;

ros::Subscriber truck_state_sub;
// ros::Subscriber excavator_state_sub;
ros::Subscriber truck_avoid_sub;
ros::Subscriber truck_ack_sub;
ros::Subscriber truck_traj_sub;
ros::Subscriber truck_Min_dis_sub;
ros::Subscriber truck_ctrl_sub;
ros::Subscriber chassis_state_sub;
ros::Subscriber gateway_state_sub;
ros::Subscriber chassis_ctrl_sub;
ros::Subscriber decision_2_ctrl_sub;
ros::Subscriber behavior_sub;
ros::Subscriber perception_sub;
ros::Subscriber cross_perception_sub;
ros::Subscriber can_state_sub;
ros::Subscriber map_sub;
ros::Subscriber wall_sub;
ros::Subscriber boundary_points_sub;

ros::Publisher brain_task_pub;
ros::Publisher brain_command_pub;
ros::Publisher brain_switch_pub;
ros::Publisher brain_detour_pub;
ros::Publisher load_task_pub;
ros::Publisher brain_vel_pub;
ros::Publisher brain_light_pub;
ros::Publisher brain_horn_pub;

ros::Publisher comm_pub;

ros::Publisher truck1_pos_pub;
ros::Publisher truck2_pos_pub;
ros::Publisher truck3_pos_pub;
ros::Publisher truck4_pos_pub;
ros::Publisher truck5_pos_pub;
ros::Publisher truck6_pos_pub;
ros::Publisher truck7_pos_pub;
ros::Publisher truck8_pos_pub;
ros::Publisher truck9_pos_pub;
ros::Publisher digger1_pos_pub;
ros::Publisher digger2_pos_pub;
ros::Publisher vision_pos_pub;

ros::Publisher mqtt_to_plan_pub;

ros::Publisher truck1_info_pub;
ros::Publisher truck2_info_pub;
ros::Publisher truck3_info_pub;
ros::Publisher truck4_info_pub;
ros::Publisher truck5_info_pub;
ros::Publisher truck6_info_pub;
ros::Publisher truck7_info_pub;
ros::Publisher truck8_info_pub;
ros::Publisher truck9_info_pub;

ros::Publisher is_continue_pub;
ros::Publisher park_pot_park_pub;

ros::Publisher upload_pub;
ros::Publisher backend_pub;

ros::Publisher follow_distance_pub;
ros::Publisher over_taking_pub;
ros::Publisher paint_obstacle_pub;

string truck_token = "";
const string truck_id = cfgID.CLIENT_ID;
// const string excavator_token = "";
// const string excavator_id = "";
const char *version = "\n---------------------\nZL-DQ-KK-ZT118EV-000-mqtt-1.0\n---------------------\n\n";//20261014(新增调度任务路段文件对应类型、后退路段文件对应限速值)

int temp = 0;
int heart_beat = 0;
// float time_stamp;

string truck_task_id;
int truck_soc;
float truck_position[3];
float truck_heading;
float truck_velocity;
float truck_pitch;
float truck_roll;
int truck_gps_state;
float truck_acc[3];
float trip_distance;
float total_distance;
// float fuel_rate;
float oil_total_consumption;
float IC_total_distance;
int truck_drive_mode;
int global_plan_status;
// int mode_switch_status;
int truck_vehicle_level1;
int truck_vehicle_level2;
int truck_vehicle_level3;
uint64_t truck_system_level1;
int truck_system_level2;
int truck_system_level3; // 新增
int auto_ready_status;
int action_state;
int parent_state_code;    //新增20260922
int sub_state_code;
int full_state_code;
int plan_mode_state;

float velocity_limit = 25.0;
float target_acc;
float current_angle;

float target_throttle, target_dec;
int target_gear;
float target_curverature, target_steering_angle;
int park_cmd, redunbrk_req, veh_start_req, autoDrivingEnable, ipc_livecount, brkCtrlMode;
float ebsDeceReq, elecTqPctReq, rtdTqPctReq;
int wireCalibReq, wireCalibGearEna, wireCalibThroEna, wireCalibBrkEna, wireCalibParkEna, wireCalibSteerEna, autoDrvSwSta, turnLightEnable;
int lowBeamReq, highBeamReq, blindLampReq, frontWorkLampReq, platWorkLampReq, fogLampReq, hornReq, positionLampReq;
int rotWarnLampSta, axlediffValve_sta, wiper_req, eac_req, unloadRequest, loadStatus, veh_mode, OilTankChang_cmd;

int load_status;
float gw_Rssi;
float gw_Rsrp;
float gw_Rsrq;
float gw_Sinr;
float cur_vel_limit;

float plan_lati_error;

//float truck_tireId[10];        //轮胎ID
//float truck_tirePress[10];   //轮胎压力
//float truck_tireTemp[10];    //轮胎温度 20251224新增
QVector<float> truck_tireId(10);//轮胎ID
QVector<float> truck_tirePress(10);//轮胎压力
QVector<float> truck_tireTemp(10);//轮胎温度
float truck_totalWeight; //货物、货箱总重量
int truck_Intervention;  //人工干预
int truck_brakePedelState; //踩下制动踏板
int truck_ehiOperationState; //转动方向盘
int truck_is_slip;//是否打滑

static std::vector<common::TrajectoryPoint> g_trajectory; // 缓存最新轨迹
static std::atomic<uint64_t> g_traj_seq{0};               // 轨迹 seq 自增

string lane_id;
// float ctrl_vel;
// float ctrl_acc;
// int plan_index;
// float plan_interval;
int plan_direction;
float lane_pos;
int narrow;

// chassis_state里边的变量
int adr, adm, ps, kos, esss;
int vipbf, vopbf;
float bpp, ac;
int os, lc;
float osft, osfs, as, aapp;
int agear;
float cgear, rgear, espd;
int eact, wsta, wbp, advs, actv, fb, ssta, acm, sstate, pbss, rbss;
float sopp, otdeg;
int flebs, flepb, flehi, flrtd, fcode, flvl, ots, wcon;
float lbv;
int wsfd, wsfc, sadt, sabt;
float appos;
int vrsta, vfsta, wcgm, wcdm, wcbm, vmode, lcnt;
float imimms, tmmots, immott, tmotq;
int ptoss, ptor, ptos, flbms, flimmot, fltmmot, fltcu, tfh, tfc, tffe;
float tvs, tvc, icbs, icfl, icvs;
int icbplw, icugc;
float iceop, icewt, icbt, icfla, icfp, icrp, ictd, ictdis;
int hbsta, lbsta, fogls, blils, frowls, lcchas, lcclts, lccrts;
int lccbrls, lccpwls, lccbals, lccwbuws, lccwbdws, lccrwls, lccadvs, lcches, lccews, lccrbs;
float ebsfaas, ebsfalr, ebsfarr, ebsra1lr, ebsra1rr, ebsra2lr, ebsra2rr, ebsfalb, ebsfarb, ebsfa1lb, ebsfa1rb, ebsra2lb, ebsra2rb, ebsra3lb, ebsra3rb;
//int rtdtqmode, rtdbas, rtdsas;
float adcuatp, adcurttp;
//int rtdecli, rtdrbl, rtdrlsw, rtdrses;
//float rtdsac, rtdddtp, rtdstp, rtdmatp;
int tmpstsvf, tmpststa;
float tmpstss, tmpstalr, tmpstloca, tmpstpre, tmpstt;
int tmpstpwarn, tmpsttwarn, tmpstpsta, acczcsta, acctf;
float accaax, accaaz, accaay, accerror, ehirsp, ehiasl, ehiwa1v, ehiwa2v;
//新增底盘软件版本号
string vehicle_soft_version;
// // //

int decision_live_sta;
string software_version;

//新增底盘软件版本号函数
std::string BuildVehicleSoftVersion(
        int ADCU_HwVerNum,
        int ADCU_MajVerNum,
        int ADCU_MinVerNum,
        int ADCU_ReVerNum,
        int ADCU_DevelopStageNum,
        int ADCU_VerIteraNum,
        int ADCU_YearNum,
        int ADCU_MonthNum,
        int ADCU_DayNum)
{
    // 1. 构造日期字符串 "YYYYMMDD"
    int year = 2000 + ADCU_YearNum;          // 如 26 → 2026
    char dateStr[9];                         // 8位日期 + 终止符
    snprintf(dateStr, sizeof(dateStr), "%04d%02d%02d",
             year, ADCU_MonthNum, ADCU_DayNum);

    // 2. 根据开发阶段号选择拼接格式
    char buffer[64];                         // 足够容纳所有字段和连字符
    if (ADCU_DevelopStageNum == 1) {
        // 格式：硬件-开发阶段-迭代-年月日
        snprintf(buffer, sizeof(buffer), "%d-%d-%d-%s",
                 ADCU_HwVerNum,
                 ADCU_DevelopStageNum,
                 ADCU_VerIteraNum,
                 dateStr);
    } else {
        // 格式：硬件-主-子-修订-年月日
        snprintf(buffer, sizeof(buffer), "%d-%d-%d-%d-%s",
                 ADCU_HwVerNum,
                 ADCU_MajVerNum,
                 ADCU_MinVerNum,
                 ADCU_ReVerNum,
                 dateStr);
    }

    return std::string(buffer);
}


void RosPubBrainTask()
{
    try
    {
        mqtt::BrainTask BrainTaskMsg;
        mqtt::ActionData ActionDataMsg;

        BrainTaskMsg.task_id = mqtt_client_->cb->task_id;
        BrainTaskMsg.msg_id = mqtt_client_->cb->msg_id;
        BrainTaskMsg.state_type = mqtt_client_->cb->state_type;   // 新增20260914
        BrainTaskMsg.load_status = mqtt_client_->cb->load_status;
        BrainTaskMsg.auto_diving_detour_switch = mqtt_client_->cb->auto_diving_detour_switch; // 新增20250807
        BrainTaskMsg.auto_parking_detourswitch = mqtt_client_->cb->auto_parking_detourswitch; // 新增20250807
        BrainTaskMsg.per_switch = mqtt_client_->cb->per_switch;
        BrainTaskMsg.action_number = mqtt_client_->cb->action_number;

        for (int i = 0; i < mqtt_client_->cb->action_data.size(); i++)
        {
            ActionDataMsg.id = mqtt_client_->cb->action_data[i].id;
            ActionDataMsg.type = mqtt_client_->cb->action_data[i].type;
            ActionDataMsg.sub_state_type = mqtt_client_->cb->action_data[i].sub_state_type;  //20260914新增
            ActionDataMsg.region_id = mqtt_client_->cb->action_data[i].region_id;
            ActionDataMsg.velocity_limit = mqtt_client_->cb->action_data[i].velocity_limit;
            ActionDataMsg.start_position_x = mqtt_client_->cb->action_data[i].start_position_x;
            ActionDataMsg.start_position_y = mqtt_client_->cb->action_data[i].start_position_y;
            ActionDataMsg.start_position_heading = mqtt_client_->cb->action_data[i].start_position_heading;
            ActionDataMsg.target_position_x = mqtt_client_->cb->action_data[i].target_position_x;
            ActionDataMsg.target_position_y = mqtt_client_->cb->action_data[i].target_position_y;
            ActionDataMsg.target_position_heading = mqtt_client_->cb->action_data[i].target_position_heading;
            ActionDataMsg.target_position_type = mqtt_client_->cb->action_data[i].target_position_type;
            ActionDataMsg.target_area_name = mqtt_client_->cb->action_data[i].target_area_name;
            ActionDataMsg.road_number = mqtt_client_->cb->action_data[i].road_number;
            ActionDataMsg.traj_file = mqtt_client_->cb->action_data[i].traj_file;
            ActionDataMsg.road_code_str = mqtt_client_->cb->action_data[i].road_code_str;// 新增20251224
            ActionDataMsg.road_code_position_x = mqtt_client_->cb->action_data[i].road_code_position_x;// 新增20251224
            ActionDataMsg.road_code_position_y = mqtt_client_->cb->action_data[i].road_code_position_y;// 新增20251224
            ActionDataMsg.road_code_position_heading = mqtt_client_->cb->action_data[i].road_code_position_heading;// 新增20251224

            ActionDataMsg.road_code.clear();
            for (int j = 0; j < mqtt_client_->cb->action_data[i].road_code.size(); j++)
            {
                ActionDataMsg.road_code.push_back(mqtt_client_->cb->action_data[i].road_code[j]);
            }

            ActionDataMsg.road_code_return.clear();// 新增20251224
            for (int j = 0; j < mqtt_client_->cb->action_data[i].road_code_return.size(); j++)
            {
                ActionDataMsg.road_code_return.push_back(mqtt_client_->cb->action_data[i].road_code_return[j]);
            }

            ActionDataMsg.road_vel_limit.clear();
            for (int j = 0; j < mqtt_client_->cb->action_data[i].road_vel_limit.size(); j++)
            {
                ActionDataMsg.road_vel_limit.push_back(mqtt_client_->cb->action_data[i].road_vel_limit[j]);
            }
            //20261014新增后退限速
            ActionDataMsg.road_back_vel_limit.clear();
            for (int j = 0; j < mqtt_client_->cb->action_data[i].road_back_vel_limit.size(); j++)
            {
                ActionDataMsg.road_back_vel_limit.push_back(mqtt_client_->cb->action_data[i].road_back_vel_limit[j]);
            }

            //20261014新增路段文件对应类型
            ActionDataMsg.road_type.clear();
            for (int j = 0; j < mqtt_client_->cb->action_data[i].road_type.size(); j++)
            {
                ActionDataMsg.road_type.push_back(mqtt_client_->cb->action_data[i].road_type[j]);
            }

            // 填充 extra_commands
            ActionDataMsg.extra_commands.clear();
            for (int cmd : mqtt_client_->cb->action_data[i].extra_operate.commands) {
                ActionDataMsg.extra_commands.push_back(cmd);
            }

            // 填充 unload_spaces
            ActionDataMsg.unload_spaces.clear();
            for (const auto& us : mqtt_client_->cb->action_data[i].extra_operate.unloadSpaces) {
                mqtt::UnloadSpace us_msg;
                us_msg.x = us.x;
                us_msg.y = us.y;
                ActionDataMsg.unload_spaces.push_back(us_msg);
            }

            BrainTaskMsg.action_data.push_back(ActionDataMsg);
        }

        brain_task_pub.publish(BrainTaskMsg);
        ROS_INFO("ROS Publish Brain Task.\n");
        logger->info("ROS,Publish,Brain Task");
        // cout << "ROS Publish Brain Task.\n" << endl;
    }
    catch (const std::invalid_argument &e)
    {
        ROS_INFO("ROS PUBLISH Brain Task ERROR...\n");
        logger->error("ROS,PUBLISH,Brain Task ERROR");
        // cout<<"ROS PUBLISH ERROR...\n"<<e.what()<<endl;
    }
}

void RosPubBrainCommand()
{
    try
    {
        mqtt::BrainCommand BrainCommandMsg;

        BrainCommandMsg.action = mqtt_client_->cb->command_action;
        BrainCommandMsg.msgid = mqtt_client_->cb->command_msgid;

        brain_command_pub.publish(BrainCommandMsg);
        ROS_INFO("ROS Publish Brain Command.\n");
        logger->info("ROS,Publish,Brain Command");
        // cout << "ROS Publish Brain Command.\n" << endl;
    }
    catch (const std::invalid_argument &e)
    {
        ROS_INFO("ROS PUBLISH Brain Command ERROR...\n");
        logger->error("ROS,PUBLISH,Brain Command ERROR");
        // cout<<"ROS PUBLISH ERROR..."<<e.what()<<endl;
    }
}

void RosPubBrainSwitch()
{
    try
    {
        mqtt::BrainSwitch BrainSwitchMsg;

        BrainSwitchMsg.action = mqtt_client_->cb->switch_action;

        brain_switch_pub.publish(BrainSwitchMsg);
        ROS_INFO("ROS Publish Brain Switch.\n");
        logger->info("ROS,Publish,Brain Switch");
        // cout << "ROS Publish Brain Switch.\n" << endl;
    }
    catch (const std::invalid_argument &e)
    {
        ROS_INFO("ROS PUBLISH Brain Switch ERROR...\n");
        logger->error("ROS,PUBLISH,Brain Switch ERROR");
        // cout<<"ROS PUBLISH ERROR..."<<e.what()<<endl;
    }
}

void RosPubBrainVel()
{
    try
    {
        mqtt::BrainTempVel BrainTempVelMsg;

        BrainTempVelMsg.id = mqtt_client_->cb->tempVel_id;
        BrainTempVelMsg.taskId = mqtt_client_->cb->tempVel_taskId;
        BrainTempVelMsg.msgID = mqtt_client_->cb->tempVel_msgID;
        BrainTempVelMsg.isEnabled = mqtt_client_->cb->tempVel_isEnabled;
        BrainTempVelMsg.limit = mqtt_client_->cb->tempVel_limit;

        brain_vel_pub.publish(BrainTempVelMsg);
        ROS_INFO("ROS Publish Brain Temp Vel Limit.\n");
        logger->info("ROS,Publish,Brain Temp Vel Limit");
        // cout << "ROS Publish Brain Unload.\n" << endl;
    }
    catch (const std::invalid_argument &e)
    {
        ROS_INFO("ROS PUBLISH Brain Temp Vel Limit ERROR...\n");
        logger->error("ROS,PUBLISH,Brain Temp Vel Limit ERROR");
        // cout<<"ROS PUBLISH ERROR..."<<e.what()<<endl;
    }
}

void RosPubBrainLight()
{
    try
    {
        mqtt::BrainLight BrainLightMsg;

        BrainLightMsg.id = mqtt_client_->cb->light_id;
        BrainLightMsg.taskId = mqtt_client_->cb->light_taskId;
        BrainLightMsg.msgID = mqtt_client_->cb->light_msgID;
        BrainLightMsg.control = mqtt_client_->cb->light_ctrl;

        brain_light_pub.publish(BrainLightMsg);
        ROS_INFO("ROS Publish Brain Light.\n");
        logger->info("ROS,Publish,Brain Light");
        // cout << "ROS Publish Brain Unload.\n" << endl;
    }
    catch (const std::invalid_argument &e)
    {
        ROS_INFO("ROS PUBLISH Brain Light ERROR...\n");
        logger->error("ROS,PUBLISH,Brain Light ERROR");
        // cout<<"ROS PUBLISH ERROR..."<<e.what()<<endl;
    }
}

void RosPubBrainHorn()
{
    try
    {
        mqtt::BrainHorn BrainHornMsg;

        BrainHornMsg.isEnabled = mqtt_client_->cb->horn_isEnabled;
        BrainHornMsg.taskId = mqtt_client_->cb->horn_taskId;
        BrainHornMsg.msgID = mqtt_client_->cb->horn_msgID;

        brain_horn_pub.publish(BrainHornMsg);
        ROS_INFO("ROS Publish Brain Horn.\n");
        logger->info("ROS,Publish,Brain Horn");
        // cout << "ROS Publish Brain Unload.\n" << endl;
    }
    catch (const std::invalid_argument &e)
    {
        ROS_INFO("ROS PUBLISH Brain Horn ERROR...\n");
        logger->error("ROS,PUBLISH,Brain Horn ERROR");
        // cout<<"ROS PUBLISH ERROR..."<<e.what()<<endl;
    }
}

void RosPubDetour()
{
    try
    {
        mqtt::Detour DetourMsg;

        DetourMsg.action = mqtt_client_->cb->detour_action;
        DetourMsg.serial = mqtt_client_->cb->detour_serial;
        DetourMsg.msgid = mqtt_client_->cb->detour_msgid;
        DetourMsg.timestamp = mqtt_client_->cb->detour_timestamp;

        brain_detour_pub.publish(DetourMsg);
        ROS_INFO("ROS Publish Brain Detour.\n");
        logger->info("ROS,Publish,Brain Detour");
        // cout << "ROS Publish Brain Detour.\n" << endl;
    }
    catch (const std::invalid_argument &e)
    {
        ROS_INFO("ROS PUBLISH Brain Detour ERROR...\n");
        logger->error("ROS,PUBLISH,Brain Detour ERROR");
        // cout<<"ROS PUBLISH ERROR..."<<e.what()<<endl;
    }
}

//20260914
//void RosPubLoadTask()
//{
//    try
//    {
//        mqtt::LoadTask LoadTaskMsg;

//        LoadTaskMsg.action = mqtt_client_->cb->loadtask_action;
//        LoadTaskMsg.msgid = mqtt_client_->cb->loadtask_msgid;
//        LoadTaskMsg.timestamp = mqtt_client_->cb->loadtask_timestamp;

//        load_task_pub.publish(LoadTaskMsg);
//        ROS_INFO("ROS Publish Load Task.\n");
//        logger->info("ROS,Publish,Load Task");
//        // cout << "ROS Publish Load Task.\n" << endl;
//    }
//    catch (const std::invalid_argument &e)
//    {
//        ROS_INFO("ROS PUBLISH Load Task ERROR...\n");
//        logger->error("ROS,PUBLISH,Load Task ERROR");
//        // cout<<"ROS PUBLISH ERROR..."<<e.what()<<endl;
//    }
//}


static std::string resolveIniPath()
{
    const std::string rel = "src/mqtt/config/equipmentID.ini";
    if (fs::exists(rel)) return rel;

    const std::string pkg = ros::package::getPath("mqtt");
    if (!pkg.empty()) {
        const std::string p = pkg + "/config/equipmentID.ini";
        if (fs::exists(p)) return p;
    }

    const std::string up = "../src/mqtt/config/equipmentID.ini";
    if (fs::exists(up)) return up;

    return rel;
}

void receive_map(const std::string &key_grid, const std::string &key_road,
                 bool want_grid, bool want_road)
{
    //通过MinIO文件服务器下载地图
    const std::string ini_path = resolveIniPath();
    inicpp::IniManager _ini(ini_path);

    if (!want_grid && !want_road) return;
    if (want_grid && key_grid.empty())
        ROS_WARN("MQTT MinIO: grid key is empty, skip grid download");
    if (want_road && key_road.empty())
        ROS_WARN("MQTT MinIO: road key is empty, skip road download");
    if ((!want_grid || key_grid.empty()) && (!want_road || key_road.empty())) return;

    try {
        const std::string server_url   = _ini["MINIO_MESSAGE"]["server_url"];
        const std::string access_key   = _ini["MINIO_MESSAGE"]["access_key"];
        const std::string secret_key   = _ini["MINIO_MESSAGE"]["secret_key"];
        const std::string bucket_name  = _ini["MINIO_MESSAGE"]["bucket_name"];
        const std::string local_root   = _ini["MINIO_MESSAGE"]["local_root"];

        if (server_url.empty() || access_key.empty() || secret_key.empty() ||
            bucket_name.empty() || local_root.empty()) {
            ROS_ERROR_STREAM("MQTT MinIO: invalid configuration in " << ini_path);
            return;
        }

        const bool https = server_url.compare(0, 8, "https://") == 0;
        minio::s3::BaseUrl base_url(server_url, https);
        if (!base_url) {
            ROS_ERROR_STREAM("MQTT MinIO: invalid server_url " << server_url);
            return;
        }
        minio::creds::StaticProvider provider(access_key, secret_key);
        minio::s3::Client client(base_url, &provider);

        // 连接 & 权限探测
        minio::s3::BucketExistsArgs ping;
        ping.bucket = bucket_name;
        auto ping_resp = client.BucketExists(ping);
        if (!ping_resp) {
            ROS_ERROR_STREAM("MQTT MinIO: cannot access bucket " << bucket_name
                             << ": " << ping_resp.error().String());
            return;
        }
        ROS_INFO_STREAM("MQTT MinIO: connected, bucket " << bucket_name << " exists");

        auto download = [&](const std::string &object_key) -> bool {
            if (object_key.empty()) return false;
            if (object_key.front() == '/' || object_key.find("..") != std::string::npos) {
                ROS_ERROR_STREAM("MQTT MinIO: unsafe object key [" << object_key << "]");
                return false;
            }

            const std::string local_path = local_root + "/" + object_key;
            std::error_code ec;
            fs::create_directories(fs::path(local_path).parent_path(), ec);
            if (ec) {
                ROS_ERROR_STREAM("MQTT MinIO: cannot create directory for "
                                 << local_path << ": " << ec.message());
                return false;
            }

            minio::s3::DownloadObjectArgs args;
            args.bucket = bucket_name;
            args.object = object_key;
            args.filename = local_path;
            args.overwrite = true;

            auto resp = client.DownloadObject(args);
            if (!resp) {
                ROS_ERROR_STREAM("MQTT MinIO: download [" << object_key
                                 << "] failed: " << resp.error().String());
                return false;
            }
            ROS_INFO_STREAM("MQTT MinIO: downloaded [" << object_key
                            << "] -> " << local_path);
            return true;
        };

        if (want_grid && !key_grid.empty()) download(key_grid);
        if (want_road && !key_road.empty()) download(key_road);

        std::cout << "全部完成" << std::endl;
    }
    catch (const std::exception &e) {
        ROS_ERROR_STREAM("MQTT MinIO exception: " << e.what());
        std::cerr << "异常: " << e.what() << std::endl;
    }
}

void RosPubComm()
{
    try
    {
        mqtt::Comm CommMsg;
        CommMsg.heart_beat = heart_beat;
        CommMsg.connection = connect_success;

        comm_pub.publish(CommMsg);
    }
    catch (const std::invalid_argument &e)
    {
        ROS_INFO("ROS PUBLISH Comm Msg ERROR...\n");
        // cout<<"ROS PUBLISH ERROR..."<<e.what()<<endl;
    }
}

void loop()
{
    while (ros::ok())
    {
        heart_beat += 1;
        RosPubComm();
        usleep(100000);
    }
}

void TruckStateCallBack(const decision::TruckState::ConstPtr &msg)
{
    // truck_task_id = msg->task_id;
    // truck_token = msg->token;
    truck_soc = msg->soc;
    truck_drive_mode = msg->drive_mode_state;
    truck_position[0] = msg->position[0];
    truck_position[1] = msg->position[1];
    truck_position[2] = msg->position[2];
    truck_heading = msg->heading;
    truck_velocity = msg->velocity;
    truck_pitch = msg->pitch;
    truck_roll = msg->roll;
    truck_gps_state = msg->gpsState;
    truck_acc[0] = msg->acc[0];
    truck_acc[1] = msg->acc[1];
    truck_acc[2] = msg->acc[2];
    trip_distance = msg->tripDistance;
    total_distance = msg->totalDistance;
    // fuel_rate = msg->fuelRate;//totalDistance(瞬时油耗)
    truck_vehicle_level1 = msg->vehicleLevel1FaultCode;
    truck_vehicle_level2 = msg->vehicleLevel2FaultCode;
    truck_vehicle_level3 = msg->vehicleLevel3FaultCode;
    truck_system_level1 = msg->systemLevel1FaultCode;
    truck_system_level2 = msg->systemLevel2FaultCode;
    truck_system_level3 = msg->systemLevel3FaultCode; // 新增
    cur_vel_limit = msg->crrt_vel_limit;

    global_plan_status = msg->global_plan_status;
    // mode_switch_status = msg->mode_switch_status;
    auto_ready_status = msg->autoDriveReady;
    action_state = msg->actionState;
    //新增20260922
    parent_state_code = msg->parentStateCode;
    sub_state_code = msg->subStateCode;
    full_state_code = msg->fullStateCode;
    plan_mode_state = msg->plan_mode_state;
    truck_tireId[0] = msg->tireId[0];
    truck_tireId[1] = msg->tireId[1];
    truck_tireId[2] = msg->tireId[2];
    truck_tireId[3] = msg->tireId[3];
    truck_tireId[4] = msg->tireId[4];
    truck_tireId[5] = msg->tireId[5];
    truck_tireId[6] = msg->tireId[6];
    truck_tireId[7] = msg->tireId[7];
    truck_tireId[8] = msg->tireId[8];
    truck_tireId[9] = msg->tireId[9];
    truck_tirePress[0] = msg->tirePress[0];
    truck_tirePress[1] = msg->tirePress[1];
    truck_tirePress[2] = msg->tirePress[2];
    truck_tirePress[3] = msg->tirePress[3];
    truck_tirePress[4] = msg->tirePress[4];
    truck_tirePress[5] = msg->tirePress[5];
    truck_tirePress[6] = msg->tirePress[6];
    truck_tirePress[7] = msg->tirePress[7];
    truck_tirePress[8] = msg->tirePress[8];
    truck_tirePress[9] = msg->tirePress[9];
    truck_tireTemp[0] = msg->tireTemp[0];
    truck_tireTemp[1] = msg->tireTemp[1];
    truck_tireTemp[2] = msg->tireTemp[2];
    truck_tireTemp[3] = msg->tireTemp[3];
    truck_tireTemp[4] = msg->tireTemp[4];
    truck_tireTemp[5] = msg->tireTemp[5];
    truck_tireTemp[6] = msg->tireTemp[6];
    truck_tireTemp[7] = msg->tireTemp[7];
    truck_tireTemp[8] = msg->tireTemp[8];
    truck_tireTemp[9] = msg->tireTemp[9];
    truck_totalWeight = msg->totalWeight;
    truck_Intervention = msg->Intervention;
    truck_brakePedelState = msg->brakePedelState;
    truck_ehiOperationState = msg->ehiOperationState;
    truck_is_slip = msg->is_slip;
    // software_version = msg->version;
}

void TruckCtrlCallBack(const model_predictive_control::tracking_control::ConstPtr &msg)
{
    // target_gear = msg->ctr_Gear;
    // target_curvature = msg->TargetCurve;
    target_acc = msg->Acc;
    current_angle = msg->cur_angle;
}

void TruckChassisStateCallBack(const cansensor::chassis_state::ConstPtr &msg)
{
    adr = msg->Auto_Drive_Ready;
    adm = msg->ADCU_Drive_Mode;
    ps = msg->park_status;
    kos = msg->ADCU_KeyOnSta;
    esss = msg->ADCU_EmergStopSwSta;
    bpp = msg->ADCU_BrkPedPos;

    ac = msg->ActualCurverature;
    os = msg->EHPS_Operation_State;
    lc = msg->live_count;
    osft = msg->ADCU_OutShaftTq;
    osfs = msg->ADCU_OutShiftSpd;

    as = msg->ActualSpeed;
    aapp = msg->ADCU_ActAccPedPos;
    agear = msg->ActualGear;
    cgear = msg->ADCU_THCU_CurrentGear;
    rgear = msg->ADCU_SCU_ReqGear;
    espd = msg->ADCU_AMTSpd;
    eact = msg->ADCU_AMTActTq;

    wsta = msg->wagon_status;
    wbp = msg->ADCU_WagonBoxPos;
    advs = msg->ADCU_AxleDiffValveSw;
    actv = msg->ADCU_EBS_ABS_Actv;
    fb = msg->foundation_brake;
    ssta = msg->ADCU_EBS_XBRSystemSta;

    acm = msg->ADCU_EBS_XBRActiveCtrlMode;
    sstate = msg->EPB_System_State;
    pbss = msg->ADCU_EPB_ParkBtSwSta;
    rbss = msg->ADCU_EPB_RelsBtSwSta;
    sopp = msg->ADCU_SteerOilPress_Mpa;
    otdeg = msg->ADCU_OilTemp_deg;
    flebs = msg->ADCU_FaultLvl_EBS;
    flepb = msg->ADCU_FaultLvl_EPB;
    flehi = msg->ADCU_FaultLvl_EHI;
    flrtd = msg->ADCU_FaultLvl_Rtd;
    fcode = msg->ADCU_FaultCode;
    flvl = msg->ADCU_FaultLvl;
    ots = msg->ADCU_Z_OilTankSta;

    wcon = msg->ADCU_Z_Rtd_WorkCondition;
    lbv = msg->ADCU_LowBatVolt;

    wsfd = msg->ADCU_WireSysFaultDevice;
    wsfc = msg->ADCU_WireSysFaultCode;
    sadt = msg->THCU_SysAvaiDrvTq;
    sabt = msg->THCU_SysAvaiBrkTq;
    appos = msg->ADCU_AccPedPos;
    vrsta = msg->THCU_VehReadySta;
    vfsta = msg->THCU_VehFaultSta;
    wcgm = msg->THCU_WireCtrlGearMode;
    wcdm = msg->THCU_WireCtrlDrvMode;
    wcbm = msg->THCU_WireCtrlBrkMode;
    vmode = msg->THCU_VehMode;
    lcnt = msg->THCU_LiveCnt;
    imimms = msg->THCU_IM_MotSpd;
    tmmots = msg->THCU_TM_MotSpd;
    immott = msg->THCU_IM_MotTq;
    tmotq = msg->THCU_TM_MotTq;
    ptoss = msg->THCU_PTOSwSta;
    ptor = msg->THCU_PTOReq;
    ptos = msg->THCU_PTOSta;
    flbms = msg->THCU_FaultLvl_BMS;

    flimmot = msg->THCU_FaultLvl_IMMot;
    fltmmot = msg->THCU_FaultLvl_TMMot;
    fltcu = msg->THCU_FaultLvl_TCU;
    tfh = msg->THCU_FaultLvl_HCU;
    tfc = msg->THCU_FaultLvl_CCU;
    tffe = msg->THCU_FaultLvl_Eng;
    tvs = msg->THCU_VehSpd;

    tvc = msg->THCU_VehFaultCode;
    icbs = msg->IC_BatSOC;
    icfl = msg->IC_FuelLevel;

    icvs = msg->IC_VehSpd;
    icbplw = msg->IC_BrkPressLowWarn;
    icugc = msg->IC_UpGradeCmd;
    iceop = msg->IC_EngOilPress;
    icewt = msg->IC_EngWaterTemp;
    icbt = msg->IC_BatTemp;
    icfla = msg->IC_FuelLevel_Aux;
    icfp = msg->IC_FrontPress;
    icrp = msg->IC_RearPress;
    ictd = msg->IC_TripDistance;
    ictdis = msg->IC_TotalDistance;

    hbsta = msg->ADCU_HighBeamSta;
    lbsta = msg->ADCU_LowBeamSta;
    fogls = msg->ADCU_FogLampSta;
    blils = msg->ADCU_BlindLampSta;
    frowls = msg->ADCU_FrontWorkLampSta;
    lcchas = msg->LCC_HornAirSta;
    lcclts = msg->LCC_LeftTurnSta;
    lccrts = msg->LCC_RightTurnSta;
    lccbrls = msg->LCC_BrkLampSta;
    lccpwls = msg->LCC_PlatWorkLampSta;
    lccbals = msg->LCC_BackupLampSta;

    lccwbuws = msg->LCC_WagonBoxUpWorkSta;
    lccwbdws = msg->LCC_WagonBoxDownWorkSta;
    lccrwls = msg->LCC_RotWarnLampSta;
    lccadvs = msg->LCC_AxleDiffValveSta;
    lcches = msg->LCC_HornElcSta;
    lccews = msg->LCC_EACWorkSta;
    lccrbs = msg->LCC_RedunBrkSta;

    ebsfaas = msg->EBS_FrontAxle_AvgSpd;
    ebsfalr = msg->EBS_FrontAxleLeft_RelSpd;
    ebsfarr = msg->EBS_FrontAxleRight_RelSpd;
    ebsra1lr = msg->EBS_RearAxle1Left_RelSpd;
    ebsra1rr = msg->EBS_RearAxle1Right_RelSpd;
    ebsra2lr = msg->EBS_RearAxle2Left_RelSpd;
    ebsra2rr = msg->EBS_RearAxle2Right_RelSpd;
    ebsfalb = msg->EBS_FrontAxleLeft_BrkPress;
    ebsfarb = msg->EBS_FrontAxleRight_BrkPress;
    ebsfa1lb = msg->EBS_RearAxle1Left_BrkPress;
    ebsfa1rb = msg->EBS_RearAxle1Right_BrkPress;
    ebsra2lb = msg->EBS_RearAxle2Left_BrkPress;
    ebsra2rb = msg->EBS_RearAxle2Right_BrkPress;
    ebsra3lb = msg->EBS_RearAxle3Left_BrkPress;
    ebsra3rb = msg->EBS_RearAxle3Right_BrkPress;
    //rtdtqmode = msg->Rtd_TqMode;
    //rtdbas = msg->Rtd_BrkAssistSwEna;
    //rtdsas = msg->Rtd_ShiftAssistSwEna;

    //adcuatp = msg->ADCU_RtdActTqPct;
    //adcurttp = msg->ADCU_RtdTgtTqPct;
    //rtdecli = msg->Rtd_EngCoolantloadIncrease;
    //rtdrbl = msg->Rtd_ReqBrkLight;
    //rtdrlsw = msg->Rtd_RoadSpeedLimitSw;
    //rtdrses = msg->Rtd_RoadSpeedExceededSta;
    //rtdsac = msg->Rtd_SourceAddressCtrl;
    //rtdddtp = msg->Rtd_DrverDemandTqPct;
    //rtdstp = msg->Rtd_SelectionTqPct;
    //rtdmatp = msg->Rtd_MaxAvaiTqPct;
    tmpstloca = msg->TPMS_TireLocation;
    tmpstpre = msg->TPMS_TirePress;
    tmpstt = msg->TPMS_TireTemp;
    tmpstsvf = msg->TPMS_TireSensorVoltFault;
    tmpststa = msg->TPMS_TireSta;
    tmpstss = msg->TPMS_TireSensorSta;
    tmpstalr = msg->TPMS_TireAirLeakageRate;
    tmpstpwarn = msg->TPMS_TirePressWarn;
    tmpsttwarn = msg->TPMS_TireTempWarn;
    tmpstpsta = msg->TPMS_TireProofSta;
    acczcsta = msg->ACC_ZeroCorSta;
    acctf = msg->ACC_TurnFlag;
    accaax = msg->ACC_AccsrAxisX;
    accaaz = msg->ACC_AccsrAxisZ;
    accaay = msg->ACC_AccsrAxisY;
    accerror = msg->ACC_Error;
    ehirsp = msg->EHI_ReqSpoolPos;
    ehiasl = msg->EHI_ActSpoolPos;
    ehiwa1v = msg->EHI_WheelAngle1Volt;
    ehiwa2v = msg->EHI_WheelAngle2Volt;
    vipbf = msg->vehicle_in_press_button_feedback;
    vopbf = msg->vehicle_out_press_button_feedback;

    //底盘软件版本号
    vehicle_soft_version = BuildVehicleSoftVersion(
                msg->ADCU_HwVerNum, msg->ADCU_MajVerNum, msg->ADCU_MinVerNum, msg->ADCU_ReVerNum, msg->ADCU_DevelopStageNum, msg->ADCU_VerIteraNum, msg->ADCU_YearNum, msg->ADCU_MonthNum, msg->ADCU_DayNum
                );
    //printf("vehicle_soft_version  ====== %s",vehicle_soft_version.c_str());//功能已经验证完毕，正确。20260810
}

// cansensor模块中的814网关状态消息。
void TruckGatewayStateCallBack(const cansensor::gateway::ConstPtr &msg)
{
    gw_Rssi = msg->GW_Rssi;
    gw_Rsrp = msg->GW_Rsrp;
    gw_Rsrq = msg->GW_Rsrq;
    gw_Sinr = msg->GW_Sinr;
}

void TruckChassisCtrlCallBack(const cansensor::chassis_control::ConstPtr &msg)
{
    target_throttle = msg->TargetThrottle;
    target_dec = msg->TargetDec;
    target_gear = msg->TargetGear;
    target_curverature = msg->TargetCurverature;
    //target_steering_angle = msg->TargetSteeringAngle;
    park_cmd = msg->Parkcmd;

    redunbrk_req = msg->IPC_RedunBrkReq;
    veh_start_req = msg->IPC_VehStartReq;
    autoDrivingEnable = msg->auto_driving_enable;
    ipc_livecount = msg->IPC_live_count;
    brkCtrlMode = msg->IPC_BrkCtrlMode;
    ebsDeceReq = msg->IPC_EBSDeceReq;
    elecTqPctReq = msg->IPC_ElecTqPctReq;
    rtdTqPctReq = msg->IPC_RtdTqPctReq;
    wireCalibReq = msg->IPC_WireCalibReq;
    wireCalibGearEna = msg->IPC_WireCalibGearEna;

    wireCalibThroEna = msg->IPC_WireCalibThroEna;
    wireCalibBrkEna = msg->IPC_WireCalibBrkEna;
    wireCalibParkEna = msg->IPC_WireCalibParkEna;
    wireCalibSteerEna = msg->IPC_WireCalibSteerEna;
    autoDrvSwSta = msg->IPC_AutoDrvSwSta;
    turnLightEnable = msg->turn_light_enable;
    lowBeamReq = msg->LowBeamReq;
    highBeamReq = msg->HighBeamReq;
    blindLampReq = msg->BlindLampReq;
    frontWorkLampReq = msg->FrontWorkLampReq;
    platWorkLampReq = msg->PlatWorkLampReq;
    fogLampReq = msg->FogLampReq;
    hornReq = msg->HornReq;
    positionLampReq = msg->IPC_PositionLampReq;
    rotWarnLampSta = msg->IPC_RotWarnLampSta;

    axlediffValve_sta = msg->IPC_AxleDiffValveSta;
    wiper_req = msg->IPC_WiperReq;
    eac_req = msg->IPC_EACReq;
    unloadRequest = msg->unload_request;
    loadStatus = msg->load_status;
    veh_mode = msg->IPC_VehMode;
    OilTankChang_cmd = msg->IPC_OilTankChangCmd;
}

void TruckDecision2CtrlCallBack(const decision::msg_Decision2Ctrl::ConstPtr &msg)
{
    load_status = msg->load_status;
}

// 回调函数获取感知障碍物信息的4个顶点
//void ObstaclesInfoCallBack(const common::ObsInfo::ConstPtr &msg)
//{
//    json msg_;
//    /*---------------------------------------获取障碍物信息----------------------------------------*/
//    msg_["obsDis"] = msg->obs_dis;
//    msg_["startS"] = msg->per_start_s;
//    msg_["startL"] = msg->per_start_l;
//    msg_["endS"] = msg->per_end_s;
//    msg_["endL"] = msg->per_end_l;

//    /*---------------------------------------DynamicObject 障碍物停车信息--------------------------------*/
//    // id
//    msg_["id"] = msg->outline_obs.id;

//    /*---- Semantic ----*/
//    msg_["semantic"]["unknown"] = msg->outline_obs.semantic.UNKNOWN;
//    msg_["semantic"]["car"] = msg->outline_obs.semantic.CAR;
//    msg_["semantic"]["truck"] = msg->outline_obs.semantic.TRUCK;
//    msg_["semantic"]["bus"] = msg->outline_obs.semantic.BUS;
//    msg_["semantic"]["bicycle"] = msg->outline_obs.semantic.BICYCLE;
//    msg_["semantic"]["motorbike"] = msg->outline_obs.semantic.MOTORBIKE;
//    msg_["semantic"]["pedestrian"] = msg->outline_obs.semantic.PEDESTRIAN;
//    msg_["semantic"]["animal"] = msg->outline_obs.semantic.ANIMAL;
//    msg_["semantic"]["type"] = msg->outline_obs.semantic.type;
//    msg_["semantic"]["confidence"] = msg->outline_obs.semantic.confidence;

//    /*---- State ----*/
//    const auto &st = msg->outline_obs.state;
//    // pose
//    const auto &p = st.pose_covariance.pose;
//    msg_["state"]["pose"]["position"]["x"] = p.position.x;
//    msg_["state"]["pose"]["position"]["y"] = p.position.y;
//    msg_["state"]["pose"]["position"]["z"] = p.position.z;
//    msg_["state"]["pose"]["orientation"]["x"] = p.orientation.x;
//    msg_["state"]["pose"]["orientation"]["y"] = p.orientation.y;
//    msg_["state"]["pose"]["orientation"]["z"] = p.orientation.z;
//    msg_["state"]["pose"]["orientation"]["w"] = p.orientation.w;
//    msg_["state"]["orientationReliable"] = st.orientation_reliable;

//    // twist
//    const auto &t = st.twist_covariance.twist;
//    msg_["state"]["twist"]["linear"]["x"] = t.linear.x;
//    msg_["state"]["twist"]["linear"]["y"] = t.linear.y;
//    msg_["state"]["twist"]["linear"]["z"] = t.linear.z;
//    msg_["state"]["twist"]["angular"]["x"] = t.angular.x;
//    msg_["state"]["twist"]["angular"]["y"] = t.angular.y;
//    msg_["state"]["twist"]["angular"]["z"] = t.angular.z;
//    msg_["state"]["twistReliable"] = st.twist_reliable;

//    // acceleration
//    const auto &a = st.acceleration_covariance.accel;
//    msg_["state"]["acceleration"]["linear"]["x"] = a.linear.x;
//    msg_["state"]["acceleration"]["linear"]["y"] = a.linear.y;
//    msg_["state"]["acceleration"]["linear"]["z"] = a.linear.z;
//    msg_["state"]["accelerationReliable"] = st.acceleration_reliable;

//    /*---- Shape ----*/
//    msg_["shape"]["boundingBox"] = msg->outline_obs.shape.type;
//    msg_["shape"]["cylinder"] = msg->outline_obs.shape.type;
//    msg_["shape"]["polygon"] = msg->outline_obs.shape.type;
//    msg_["shape"]["type"] = msg->outline_obs.shape.type;
//    msg_["shape"]["dimensions"]["x"] = msg->outline_obs.shape.dimensions.x;
//    msg_["shape"]["dimensions"]["y"] = msg->outline_obs.shape.dimensions.y;
//    msg_["shape"]["dimensions"]["z"] = msg->outline_obs.shape.dimensions.z;

//    // footprint 多边形的所有顶点
//    json footprint = json::array();
//    for (const auto &pt : msg->outline_obs.shape.footprint.points)
//    {
//        json p;
//        p["x"] = pt.x;
//        p["y"] = pt.y;
//        p["z"] = pt.z;
//        footprint.emplace_back(std::move(p));
//    }
//    msg_["shape"]["footprint"] = std::move(footprint);

//    string msg_s = msg_.dump();
//    mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC12, 0, msg_s);
//}

// 回调函数获取感知障碍物信息的4个顶点
void ObstaclesInfoCallBack(const vehicle_plan::stop_obs::ConstPtr &msg)
{
    json msg_;
    if (msg->obs_points.size() > 0)    //如果感知有识别到障碍物
    {
        for (size_t i = 0; i < msg->obs_points.size(); i++)
        {
            msg_["obstaclePositionX"].push_back(msg->obs_points[i].x);
            msg_["obstaclePositionY"].push_back(msg->obs_points[i].y);
        }
        msg_["startS"] = msg->per_start_s;
        msg_["startL"] = msg->per_start_l;
        msg_["endS"] = msg->per_end_s;
        msg_["endL"] = msg->per_end_l;

        string msg_s = msg_.dump();
        mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC12, 0, msg_s);
    }
}

//绕障过程中的障碍物信息显示
void CrossObstaclesInfoCallBack(const vehicle_plan::DetourObs::ConstPtr &msg)
{
    // 如果感知在绕障过程中识别到障碍物
    if (msg->obs_vec.size() > 0)
    {
        json msg_;
        msg_["crossObstacle"] = json::array();

        for (size_t i = 0; i < msg->obs_vec.size(); i++)
        {
            const auto& obs = msg->obs_vec[i];
            json obstacle_json;

            obstacle_json["points"] = json::array();

            for (size_t j = 0; j < obs.obs_points.size(); j++)
            {
                const auto& pt = obs.obs_points[j];
                json point_json;
                point_json["x"] = pt.x;
                point_json["y"] = pt.y;
                obstacle_json["points"].push_back(point_json);
            }

            msg_["crossObstacle"].push_back(obstacle_json);
        }

        string msg_s = msg_.dump();
        mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC13, 0, msg_s);
    }
}

// 决策节点心跳接收
void CanStateInfoCallBack(const cansensor::can_state::ConstPtr &msg)
{
    decision_live_sta = msg->decision_live_state;
}
//建图话题-倒车时开始建图,停车时发送结束话题
void MapStateInfoCallBack(const obstacle_msg::mapping_status::ConstPtr &msg)
{
    json msg_;
    msg_["mapStart"] = msg->is_mapping_start;
    msg_["tifConvert"]  = msg->tif_convert;

    string msg_s = msg_.dump();
    mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC14, 0, msg_s);
    // logger->info("MQTT Publish Status.");
}

//挡墙信息
void WallStateInfoCallBack(const obstacle_msg::wall_status::ConstPtr &msg)
{
    json msg_;
    msg_["wallHeight"]  = msg->wall_height;
    msg_["wallAngle"]  = msg->wall_angle;
    msg_["gapWidth"]  = msg->gap_width;

    string msg_s = msg_.dump();
    mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC15, 0, msg_s);
}

//排土场卸载区与装载区域更新范围(新增20261109)
void BoundaryPointsCallBack(const obstacle_msg::Point2DArray::ConstPtr &msg)
{
    json msg_;
    msg_["token"] = "";     //保留口令位，验证身份
    msg_["areaType"] = 0;   //区域类型 0 装载区，1 卸载区

    msg_["positions"] = json::array();
    for (const auto &point : msg->points)
    {
        json pos_;
        pos_["x"] = point.x;
        pos_["y"] = point.y;
        msg_["positions"].push_back(pos_);
    }

    string msg_s = msg_.dump();
    mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC16, 0, msg_s);
}


void TruckAvoidCallBack(const decision::TruckAvoid::ConstPtr &msg)
{
    json msg_;
    msg_["ID"] = truck_id;
    msg_["taskID"] = msg->task_id;

    msg_["GPS"]["x"] = msg->position[0];
    msg_["GPS"]["y"] = msg->position[1];
    msg_["GPS"]["z"] = msg->position[2];
    msg_["heading"] = msg->heading;

    msg_["obstruction"]["distance"] = msg->obs_dis;
    msg_["obstruction"]["x"] = msg->obs_x;
    msg_["obstruction"]["y"] = msg->obs_y;
    msg_["obstruction"]["type"] = msg->obs_type;

    msg_["time"] = msg->time;

    string msg_s = msg_.dump();
    mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC2, 0, msg_s);

    ROS_INFO("MQTT Publish Truck Avoid.");
    logger->info("MQTT,Publish,Truck Avoid");

    //    cout << "MQTT Publish Truck Avoid.\n" << endl;

    ros::Duration(1.0).sleep();
    if (mqtt_client_->cb->backend_type == 2)
    {
        ROS_INFO("MQTT Receive Backend Avoid Reply.\n");
        logger->info("MQTT,Receive,Backend Avoid Reply");
        mqtt_client_->cb->backend_type = 0;
        BackendMsg.type = 2;
        BackendMsg.msgID = "";
        BackendMsg.reply = 0;

        backend_pub.publish(BackendMsg);
        ROS_INFO("ROS Publish Backend Avoid Reply.\n");
        logger->info("ROS,Publish,Backend Avoid Reply");
    }
    else
    {
        mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC2, 0, msg_s);
        ROS_INFO("MQTT Republish Truck Avoid.\n");
        logger->info("MQTT,Republish,Truck Avoid");
        ros::Duration(1.0).sleep();
        if (mqtt_client_->cb->backend_type == 2)
        {
            ROS_INFO("MQTT Receive Backend Avoid Reply.\n");
            logger->info("MQTT,Receive,Backend Avoid Reply");
            mqtt_client_->cb->backend_type = 0;
            BackendMsg.type = 2;
            BackendMsg.msgID = "";
            BackendMsg.reply = 0;

            backend_pub.publish(BackendMsg);
            ROS_INFO("ROS Publish Backend Avoid Reply.\n");
            logger->info("ROS,Publish,Backend Avoid Reply");
        }
        else
        {
            mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC2, 0, msg_s);
            ROS_INFO("MQTT Republish Truck Avoid Again.\n");
            logger->info("MQTT,Republish,Truck Avoid Again");
            ros::Duration(2.0).sleep();
            if (mqtt_client_->cb->backend_type == 2)
            {
                ROS_INFO("MQTT Receive Backend Avoid Reply.\n");
                logger->info("MQTT,Receive,Backend Avoid Reply");
                mqtt_client_->cb->backend_type = 0;
                BackendMsg.type = 2;
                BackendMsg.msgID = "";
                BackendMsg.reply = 0;

                backend_pub.publish(BackendMsg);
                ROS_INFO("ROS Publish Backend Avoid Reply.\n");
                logger->info("ROS,Publish,Backend Avoid Reply");
            }
            else
            {
                ROS_INFO("MQTT Didn't Receive Backend Avoid Reply After 3 Publishings.\n");
                logger->info("MQTT,Didn't Receive,Backend Avoid Reply After 3 Publishings");
                // 反馈给决策
                BackendMsg.type = 2;
                BackendMsg.msgID = "";
                BackendMsg.reply = 1;

                backend_pub.publish(BackendMsg);
                ROS_INFO("ROS Publish Backend Avoid Reply.\n");
                logger->info("ROS,Publish,Backend Avoid Reply");
            }
        }
    }
}

void TruckAckCallBack(const decision::TruckAck::ConstPtr &msg)
{
    json msg_;
    msg_["type"] = msg->type;
    msg_["taskID"] = msg->task_id;
    msg_["msgID"] = msg->msg_id;
    msg_["status"] = msg->status;
    msg_["taskErrorCode"] = msg->task_error_code;
    msg_["cmdErrorCode"] = msg->cmd_error_code;
    msg_["switchErrorCode"] = msg->switch_error_code;
    msg_["detourErrorCode"] = msg->detour_error_code;

    string msg_s = msg_.dump();
    mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC3, 0, msg_s);
    ROS_INFO("MQTT Publish Truck Ack.\n");
    // cout << "MQTT Publish Truck Ack.\n" << endl;
    logger->info("MQTT,Publish,Truck Ack");

    ros::Duration(1.0).sleep();
    if (mqtt_client_->cb->backend_type == 1 && mqtt_client_->cb->backend_msgID == msg->msg_id)
    {
        ROS_INFO("MQTT Receive Backend Ack Reply.\n");
        logger->info("MQTT,Receive,Backend Ack Reply");
        mqtt_client_->cb->backend_type = 0;
        mqtt_client_->cb->backend_msgID = "";
        BackendMsg.type = 1;
        BackendMsg.msgID = mqtt_client_->cb->backend_msgID;
        BackendMsg.reply = 0;

        backend_pub.publish(BackendMsg);
        ROS_INFO("ROS Publish Backend Ack Reply.\n");
        logger->info("ROS,Publish,Backend Ack Reply");
    }
    else
    {
        mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC3, 0, msg_s);
        ROS_INFO("MQTT Republish Truck Ack.\n");
        logger->info("MQTT,Republish,Truck Ack");
        ros::Duration(1.0).sleep();
        if (mqtt_client_->cb->backend_type == 1 && mqtt_client_->cb->backend_msgID == msg->msg_id)
        {
            ROS_INFO("MQTT Receive Backend Ack Reply.\n");
            logger->info("MQTT,Receive,Backend Ack Reply");
            mqtt_client_->cb->backend_type = 0;
            mqtt_client_->cb->backend_msgID = mqtt_client_->cb->backend_msgID;
            BackendMsg.type = 1;
            BackendMsg.msgID = "";
            BackendMsg.reply = 0;

            backend_pub.publish(BackendMsg);
            ROS_INFO("ROS Publish Backend Ack Reply.\n");
            logger->info("ROS,Publish,Backend Ack Reply");
        }
        else
        {
            mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC3, 0, msg_s);
            ROS_INFO("MQTT Republish Truck Ack Again.\n");
            logger->info("MQTT,Republish,Truck Ack Again");
            ros::Duration(2.0).sleep();
            if (mqtt_client_->cb->backend_type == 1 && mqtt_client_->cb->backend_msgID == msg->msg_id)
            {
                ROS_INFO("MQTT Receive Backend Ack Reply.\n");
                logger->info("MQTT,Receive,Backend Ack Reply");
                mqtt_client_->cb->backend_type = 0;
                mqtt_client_->cb->backend_msgID = mqtt_client_->cb->backend_msgID;
                BackendMsg.type = 1;
                BackendMsg.msgID = "";
                BackendMsg.reply = 0;

                backend_pub.publish(BackendMsg);
                ROS_INFO("ROS Publish Backend Ack Reply.\n");
                logger->info("ROS,Publish,Backend Ack Reply");
            }
            else
            {
                ROS_INFO("MQTT Didn't Receive Backend Ack Reply After 3 Publishings.\n");
                logger->info("MQTT,Didn't Receive,Backend Ack Reply After 3 Publishings");
                // 反馈给决策
                BackendMsg.type = 1;
                BackendMsg.msgID = msg->msg_id;
                BackendMsg.reply = 1;

                backend_pub.publish(BackendMsg);
                ROS_INFO("ROS Publish Backend Ack Reply.\n");
                logger->info("ROS,Publish,Backend Ack Reply");
            }
        }
    }
}
// 发布本车的姿态、轨迹信息等内容，通过mqtt进行发布
// void TruckTrajCallBack(const common::Planning2Mqtt::ConstPtr &msg)
//{
//     json msg_;
//     msg_["header"]["seq"] = msg->header.seq;
//     //double current_time = ros::Time::now().toSec();
//     //string stamp = to_string(current_time);
//     //msg_["header"]["stamp"] = stamp;
//     msg_["header"]["stamp"] = std::to_string(msg->header.stamp.toSec());
//     msg_["header"]["frame_id"] = std::string("mqtt_") + cfgID.CLIENT_ID;
//     msg_["vehicle_info"]["header"]["seq"]   = msg->vehicle_info.header.seq;
//     msg_["vehicle_info"]["header"]["stamp"] = std::to_string(msg->vehicle_info.header.stamp.toSec());
//     msg_["vehicle_info"]["header"]["frame_id"] = std::string("mqtt_") + cfgID.CLIENT_ID;
//     msg_["vehicle_info"]["frame_id"] = std::string("mqtt_") + cfgID.CLIENT_ID;
//     msg_["vehicle_info"]["vehicle_pose"]["position_x"] = truck_position[0];
//     msg_["vehicle_info"]["vehicle_pose"]["position_y"] = truck_position[1];
//     msg_["vehicle_info"]["vehicle_pose"]["heading"] = truck_heading;
//     msg_["vehicle_info"]["vel"] = truck_velocity;
//     msg_["vehicle_info"]["acc"] = aapp;
//     msg_["vehicle_info"]["angle"] = current_angle;

//    msg_["vehicle_info"]["unreached_trajectory"] = json::array();//先给数组留空，避免缺失key

//    for (const auto& tp : msg->vehicle_info.unreached_trajectory) {
//        msg_["vehicle_info"]["unreached_trajectory"].push_back({
//                                                                   {"x",  tp.x},
//                                                                   {"y",  tp.y},
//                                                                   {"z",  tp.z},
//                                                                   {"yaw", tp.yaw},
//                                                                   {"kappa", tp.kappa},
//                                                                   {"s", tp.s},
//                                                                   {"dkappa", tp.dkappa},
//                                                                   {"ddkappa", tp.ddkappa},
//                                                                   {"x_derivative", tp.x_derivative},
//                                                                   {"y_derivative", tp.y_derivative},
//                                                                   {"speed", tp.speed},
//                                                                   {"a", tp.a},
//                                                                   {"relative_time", tp.relative_time},
//                                                                   {"da", tp.da},
//                                                                   {"angle", tp.angle},
//                                                                   {"d", tp.d},
//                                                                   {"type", tp.type},
//                                                                   {"direction", tp.direction}
//                                                               });
//    }
//    string msg_s = msg_.dump();

//    if(mqtt_client_->client->is_connected())
//    {
//        mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC6, 0, msg_s);//有变化，沿用了之前的
//    }
//}

// 接收来自规划模块当前车辆的轨迹信息。
void TruckTrajCallBack(const common::Planning2Mqtt::ConstPtr &msg)
{
    //g_trajectory.clear();
    /* 1. 缓存整条轨迹 */
    g_trajectory = msg->vehicle_info.unreached_trajectory; // 深拷贝
    /* 2. 记录 seq 供 MQTT 消息使用 */
    g_traj_seq = msg->header.seq;
    g_last_traj_stamp = ros::Time::now();
}

// 规划发送的车辆与参考线之间的横向误差min_dis ---> 车道偏差值
//void TruckMinDisCallBack(const common::PlanInfo::ConstPtr &msg)
//{
//    plan_lati_error = msg->plan_lat_error;
//}
void TruckMinDisCallBack(const common::Planning2Decision::ConstPtr &msg)
{
    plan_lati_error = msg->plan_status.plan_lat_error;
}

void TruckBehaviorInfoCallBack(const behavior::BehaviorInfo::ConstPtr &msg)
{
    narrow = msg->narrow;
}

void MqttPubTruckState()
{
    json msg_;

    msg_["token"] = truck_token;
    // msg_["taskID"] = truck_id;
    msg_["heartBeat"] = heart_beat;
    // msg_["soc"] = truck_soc;
    msg_["driveModeState"] = truck_drive_mode;
    if ((truck_position[0] != 0) && (truck_position[1] != 0) && (truck_position[2] != 0))
    {
        msg_["GPS"]["x"] = truck_position[0];
        msg_["GPS"]["y"] = truck_position[1];
        msg_["GPS"]["z"] = truck_position[2];
    }
    msg_["heading"] = truck_heading;
    msg_["velocity"] = truck_velocity;
    msg_["pitch"] = truck_pitch;
    msg_["roll"] = truck_roll;
    msg_["gpsStatus"] = truck_gps_state;
    msg_["acc"]["x"] = truck_acc[0];
    msg_["acc"]["y"] = truck_acc[1];
    msg_["acc"]["z"] = truck_acc[2];
    //    msg_["oilConsumption"] = fuel_rate;//发动机瞬时燃油消耗率
    //    msg_["oilTotalConsumption"] = oil_total_consumption;
    //    msg_["tripDistance"] = trip_distance;
    //    msg_["totalDistance"] = total_distance;
    //    msg_["ICtotalDistance"] = IC_total_distance;
    msg_["tripDistance"] = ictd;//仪表的单计里程
    msg_["totalDistance"] = ictdis;//仪表的总计里程
    msg_["ICtotalDistance"] = ictdis;//仪表的总计里程
    msg_["vehicleLevel1FaultCode"] = truck_vehicle_level1;
    msg_["vehicleLevel2FaultCode"] = truck_vehicle_level2;
    msg_["vehicleLevel3FaultCode"] = truck_vehicle_level3;
    msg_["systemLevel1FaultCode"] = truck_system_level1;
    if (decision_live_sta == 1)
    {
        truck_system_level2 = truck_system_level2 | 0x40000;
    }
    msg_["systemLevel2FaultCode"] = truck_system_level2;
    msg_["systemLevel3FaultCode"] = truck_system_level3; // 新增
    msg_["globalPlanStatus"] = global_plan_status;
    // msg_["modeSwitchStatus"] = mode_switch_status;
    msg_["autoDriveReady"] = adr;
    msg_["actionState"] = action_state;
    //20260922新增
    msg_["parentStateCode"] = parent_state_code;
    msg_["subStateCode"] = sub_state_code;
    msg_["fullStateCode"] = full_state_code;//完整状态码(父*1000+子)
    msg_["parkStatus"] = ps;
    msg_["version"] = software_version;
    msg_["gear"] = agear;
    msg_["curvature"] = ac;
    msg_["planModeState"] = plan_mode_state;
    msg_["GWRssi"] = gw_Rssi;
    msg_["GWRsrp"] = gw_Rsrp;
    msg_["GWRsrq"] = gw_Rsrq;
    msg_["GWSinr"] = gw_Sinr;
    msg_["currentVelocityLimit"] = cur_vel_limit; // 当前限速
    msg_["minDistance"] = plan_lati_error;        // 车道偏差值

    msg_["tireId"] = truck_tireId;
    msg_["tirePress"] = truck_tirePress;
    msg_["tireTemp"] = truck_tireTemp;
    msg_["totalWeight"] = truck_totalWeight;
    msg_["intervention"] = truck_Intervention;
    msg_["brakePedelState"] = truck_brakePedelState;
    msg_["ehiOperationState"] = truck_ehiOperationState;
    msg_["vehicleInPressButtonFeedback"] = vipbf;
    msg_["vehicleOutPressButtonFeedback"] = vopbf;

    msg_["vehicleSoftVersion"] = vehicle_soft_version;//底盘软件编号
    msg_["isSlip"] = truck_is_slip;//是否打滑

    string msg_s = msg_.dump();
    mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC1, 0, msg_s);
    // logger->info("MQTT Publish Status.");
}

void MqttPubTruckExtra()
{
    json msg_;

    msg_["targetThrottle"] = target_throttle;
    msg_["loadStatus"] = load_status;
    msg_["targetDec"] = target_dec;
    msg_["velocityLimit"] = velocity_limit;
    msg_["targetGear"] = target_gear;
    //msg_["targetCurverature"] = target_curverature;
    msg_["TargetSteeringAngle"] = target_steering_angle;

    msg_["parkcmd"] = park_cmd;
    msg_["redunBrkReq"] = redunbrk_req;
    msg_["targetAcceleration"] = target_acc;
    msg_["vehStartReq"] = veh_start_req;
    msg_["autoDrivingEnable"] = autoDrivingEnable;
    msg_["ipcLiveCount"] = ipc_livecount;
    msg_["brkCtrlMode"] = brkCtrlMode;
    msg_["ebsDeceReq"] = ebsDeceReq;
    msg_["elecTqPctReq"] = elecTqPctReq;

    msg_["rtdTqPctReq"] = rtdTqPctReq;
    msg_["wireCalibReq"] = wireCalibReq;
    msg_["wireCalibGearEna"] = wireCalibGearEna;
    msg_["wireCalibThroEna"] = wireCalibThroEna;
    msg_["wireCalibBrkEna"] = wireCalibBrkEna;
    msg_["wireCalibParkEna"] = wireCalibParkEna;
    msg_["wireCalibSteerEna"] = wireCalibSteerEna;

    msg_["autoDrvSwSta"] = autoDrvSwSta;
    msg_["turnLightEnable"] = turnLightEnable;
    msg_["lowBeamReq"] = lowBeamReq;
    msg_["highBeamReq"] = highBeamReq;
    msg_["blindLampReq"] = blindLampReq;
    msg_["frontWorkLampReq"] = frontWorkLampReq;
    msg_["platWorkLampReq"] = platWorkLampReq;
    msg_["fogLampReq"] = fogLampReq;
    msg_["hornReq"] = hornReq;
    msg_["positionLampReq"] = positionLampReq;
    msg_["rotWarnLampSta"] = rotWarnLampSta;
    msg_["axlediffValveSta"] = axlediffValve_sta;
    msg_["wiperReq"] = wiper_req;
    msg_["eacReq"] = eac_req;
    msg_["unloadRequest"] = unloadRequest;
    msg_["loadStatus"] = loadStatus;
    msg_["vehMode"] = veh_mode;
    msg_["oilTankChangCmd"] = OilTankChang_cmd;

    string msg_s = msg_.dump();
    mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC7, 0, msg_s);
}

void MqttPubTruckInfo()
{
    json msg_;

    msg_["truck_id"] = cfgID.CLIENT_ID;
    msg_["lane_id"] = lane_id;
    msg_["velocity"] = truck_velocity;
    //    msg_["acceleration"] = ctrl_acc;
    //    msg_["plan_index"] = plan_index;
    //    msg_["plan_interval"] = plan_interval;
    msg_["plan_direction"] = plan_direction;
    msg_["lane_pos"] = lane_pos;
    msg_["narrow"] = narrow;

    string msg_s = msg_.dump();
    mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC8, 0, msg_s);
}

void MqttPubTruckADCU()
{ // adcu/miningtruck       有更新20251224
    json msg_;

    msg_["actualCurverature"] = ac;
    msg_["gear"] = agear;
    msg_["vehSpd"] = as;
    msg_["actAccPedPos"] = aapp;

    msg_["driveMode"] = adm;
    msg_["parkStatus"] = ps;
    msg_["keyOnSta"] = kos;
    msg_["emergStopSwSta"] = esss;
    msg_["brkPedPos"] = bpp;
    msg_["wagonStatus"] = wsta;
    msg_["wagonBoxPos"] = wbp;
    msg_["autoDriveReady"] = adr;
    msg_["THCUCurrentGear"] = cgear;
    msg_["SCUReqGear"] = rgear;
    msg_["engSpd"] = espd;
    msg_["engActTqPct"] = eact;
    msg_["foundationBrake"] = fb;
    msg_["XBRSystemSta"] = ssta;
    msg_["EPBSystemState"] = sstate;
    msg_["EPBParkBtSwSta"] = pbss;
    msg_["EPBRelsBtSwSta"] = rbss;
    msg_["ADCUFaultCode"] = fcode;
    msg_["rtdWorkCondition"] = wcon;

    msg_["THCUVehReadySta"] = vrsta;
    msg_["THCUVehFaultSta"] = vfsta;
    msg_["THCUWireCtrlGearMode"] = wcgm;
    msg_["THCUWireCtrlDrvMode"] = wcdm;
    msg_["THCUWireCtrlBrkMode"] = wcbm;
    msg_["THCUVehMode"] = vmode;
    msg_["THCULiveCnt"] = lcnt;
    msg_["THCUIMMotSpd"] = imimms;
    msg_["THCUTMMotSpd"] = tmmots;
    msg_["THCUIMMotTq"] = immott;
    msg_["THCUTMMotTq"] = tmotq;
    msg_["THCUPTOSwSta"] = ptoss;
    msg_["THCUPTOReq"] = ptor;
    msg_["THCUPTOSta"] = ptos;
    msg_["THCUFaultLvlBMS"] = flbms;

    msg_["highBeam"] = hbsta;
    msg_["lowBeam"] = lbsta;
    msg_["fogLamp"] = fogls;
    msg_["blindLamp"] = blils;
    msg_["frontWorkLamp"] = frowls;
    msg_["hornAir"] = lcchas;
    msg_["leftTurn"] = lcclts;
    msg_["rightTurn"] = lccrts;
    msg_["brkLamp"] = lccbrls;
    msg_["platWorkLamp"] = lccpwls;
    msg_["backupLamp"] = lccbals;
    msg_["THCUFaultLvlIMMot"] = flimmot;
    msg_["THCUFaultLvlTMMot"] = fltmmot;
    msg_["THCUFaultLvlTCU"] = fltcu;
    msg_["THCUFaultLvlHCU"] = tfh;
    msg_["THCUFaultLvlCCU"] = tfc;
    msg_["THCUFaultLvlEng"] = tffe;
    msg_["THCUVehSpd"] = tvs;
    msg_["THCUVehFaultCode"] = tvc;

    msg_["liveCount"] = lc;
    msg_["ADCURtdActTqPct"] = adcuatp;
    msg_["ADCURtdTgtTqPct"] = adcurttp;

    string msg_s = msg_.dump();
    mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC9, 0, msg_s);
}

void MqttPubTruckIC()
{
    json msg_;

    msg_["ICBatSOC"] = icbs;
    msg_["ICFuelLevel"] = icfl;
    msg_["ICVehSpd"] = icvs;
    msg_["ICBrkPressLowWarn"] = icbplw;
    msg_["ICUpGradeCmd"] = icugc;
    msg_["ICEngOilPress"] = iceop;
    msg_["ICEngWaterTemp"] = icewt;
    msg_["ICBatTemp"] = icbt;
    msg_["ICFuelLevel_Aux"] = icfla;
    msg_["ICFrontPress"] = icfp;
    msg_["ICRearPress"] = icrp;
    msg_["ICTripDistance"] = ictd;
    msg_["ICTotalDistance"] = ictdis;

    string msg_s = msg_.dump();
    mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC10, 0, msg_s);
}

void MqttPubTruckLCC()
{
    json msg_;

    msg_["LCCHornAirSta"] = lcchas;
    msg_["LCCLeftTurnSta"] = lcclts;
    msg_["LCCRightTurnSta"] = lccrts;
    msg_["LCCBrkLampSta"] = lccbrls;
    msg_["LCCPlatWorkLampSta"] = lccpwls;
    msg_["LCCBackupLampSta"] = lccbals;
    msg_["LCCWagonBoxUpWorkSta"] = lccwbuws;
    msg_["LCCWagonBoxDownWorkSta"] = lccwbdws;
    msg_["LCCRotWarnLampSta"] = lccrwls;
    msg_["LCCAxleDiffValveSta"] = lccadvs;
    msg_["LCCHornElcSta"] = lcches;
    msg_["LCCEACWorkSta"] = lccews;
    msg_["LCCRedunBrkSta"] = lccrbs;

    string msg_s = msg_.dump();
    mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC11, 0, msg_s);
}

void MqttPubTruckAccess()
{
    json msg_;
    msg_["id"] = truck_id;
    msg_["status"] = 0;
    msg_["time"] = ros::Time::now().toSec();

    string msg_s = msg_.dump();
    mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC4, 0, msg_s);
    ROS_INFO("MQTT Publish Truck Access.\n");
    // cout << "MQTT Publish Truck Access.\n" << endl;
    logger->info("MQTT,Publish,Truck Access");
}

void MqttPubTruckReply(int type)
{
    json msg_;

    switch (type)
    {
    case 1:
        msg_["type"] = 1;
        msg_["taskID"] = mqtt_client_->cb->task_id;
        msg_["msgID"] = mqtt_client_->cb->msg_id;
        break;
    case 2:
        msg_["type"] = 2;
        msg_["taskID"] = NULL;
        msg_["msgID"] = NULL;
        break;
    case 3:
        msg_["type"] = 3;
        msg_["taskID"] = NULL;
        msg_["msgID"] = NULL;
        break;
    case 4:
        msg_["type"] = 4;
        msg_["taskID"] = NULL;
        msg_["msgID"] = NULL;
        break;
    case 5:
        msg_["type"] = 5;
        msg_["taskID"] = mqtt_client_->cb->tempVel_taskId;
        msg_["msgID"] = mqtt_client_->cb->tempVel_msgID;
        break;
    case 6:
        msg_["type"] = 6;
        msg_["taskID"] = mqtt_client_->cb->light_taskId;
        msg_["msgID"] = mqtt_client_->cb->light_msgID;
        break;
    case 7:
        msg_["type"] = 7;
        msg_["taskID"] = mqtt_client_->cb->horn_taskId;
        msg_["msgID"] = mqtt_client_->cb->horn_msgID;
        break;
    case 8:
        msg_["type"] = 8;
        msg_["taskID"] = mqtt_client_->cb->park_taskID;
        msg_["msgID"] = mqtt_client_->cb->park_msgID;
        break;
    case 9:
        msg_["type"] = 9;
        msg_["taskID"] = mqtt_client_->cb->continue_taskID;
        msg_["msgID"] = mqtt_client_->cb->continue_msgID;
        break;
    case 10:
        msg_["type"] = 10;
        msg_["taskID"] = mqtt_client_->cb->overTaking_taskID;
        msg_["msgID"] = mqtt_client_->cb->overTaking_msgID;
        break;
    case 11:
        msg_["type"] = 11;
        msg_["taskID"] = mqtt_client_->cb->diatance_taskID;
        msg_["msgID"] = mqtt_client_->cb->distance_msgID;
        break;
//    case 12:
//        msg_["type"] = 12;
//        msg_["taskID"] = mqtt_client_->cb->loadtask_taskid;
//        msg_["msgID"] = mqtt_client_->cb->loadtask_msgid;
//        break;
    default:
        break;
    }

    string msg_s = msg_.dump();
    mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC5, 0, msg_s);
    ROS_INFO("MQTT Publish Truck Reply.\n");
    logger->info("MQTT,Publish,Truck Reply");
    // cout << "MQTT Publish Truck Reply.\n" << endl;
}
// 发布本车的姿态、轨迹信息等内容，通过mqtt进行发布
void MqttPubTruckTraj()
{
    json msg_;
    /* ---------- header ---------- */
    msg_["header"]["seq"] = g_traj_seq.load();
    msg_["header"]["stamp"] = std::to_string(ros::Time::now().toSec());
    msg_["header"]["frame_id"] = std::string("mqtt_") + cfgID.CLIENT_ID;

    /* ---------- vehicle_info 头 ---------- */
    json &vi = msg_["vehicle_info"];
    vi["header"]["seq"] = g_traj_seq.load();
    vi["header"]["stamp"] = msg_["header"]["stamp"];
    vi["header"]["frame_id"] = std::string("mqtt_") + cfgID.CLIENT_ID;
    vi["frame_id"] = std::string("mqtt_") + cfgID.CLIENT_ID;

    /* ---------- 实时车况（来自全局变量，已在其他回调更新） ---------- */
    vi["vehicle_pose"]["position_x"] = truck_position[0];
    vi["vehicle_pose"]["position_y"] = truck_position[1];
    vi["vehicle_pose"]["heading"] = truck_heading;
    if(agear == 2){
        vi["vel"] = - truck_velocity;
    }
    else{
        vi["vel"] = truck_velocity;
    }
    vi["acc"] = aapp; // 底盘加速度
    vi["angle"] = current_angle;

    bool traj_timeout = (ros::Time::now() - g_last_traj_stamp).toSec() > TRAJ_TIMEOUT;
    if (traj_timeout)
    {
        g_trajectory.clear();
    }
    /* ---------- 整条轨迹 ---------- */
    vi["unreached_trajectory"] = json::array();
    auto &arr = vi["unreached_trajectory"];
    /* 提前分配容量（nlohmann::json 官方写法） */
    arr.get_ref<json::array_t &>().reserve(g_trajectory.size());

    for (const auto &tp : g_trajectory)
    {
        arr.emplace_back(json{
                             {"x", tp.x}, {"y", tp.y}, {"z", tp.z}, {"yaw", tp.yaw}, {"kappa", tp.kappa}, {"s", tp.s}, {"dkappa", tp.dkappa}, {"ddkappa", tp.ddkappa}, {"x_derivative", tp.x_derivative}, {"y_derivative", tp.y_derivative}, {"speed", tp.speed}, {"a", tp.a}, {"relative_time", tp.relative_time}, {"da", tp.da}, {"angle", tp.angle}, {"d", tp.d}, {"type", tp.type}, {"direction", tp.direction}});
    }

    /* ---------- 发出 ---------- */
    std::string msg_s = msg_.dump(); // dump(-1)最紧凑
    if (mqtt_client_->client->is_connected())
        mqtt_client_->mqtt_pub(cfgTopic.PUBTOPIC6, 0, msg_s);
}

void RosPubTruck1Pos()
{
    GPSMsg.position[0] = mqtt_client_->cb->truck1_pos[0];
    GPSMsg.position[1] = mqtt_client_->cb->truck1_pos[1];
    GPSMsg.position[2] = mqtt_client_->cb->truck1_pos[2];
    GPSMsg.position[3] = mqtt_client_->cb->truck1_pos[3];
    GPSMsg.velocity = mqtt_client_->cb->truck1_vel;
    GPSMsg.acceleration[0] = mqtt_client_->cb->truck1_acc[0];
    GPSMsg.acceleration[1] = mqtt_client_->cb->truck1_acc[1];
    GPSMsg.acceleration[2] = mqtt_client_->cb->truck1_acc[2];
    GPSMsg.curvature = mqtt_client_->cb->truck1_cur;

    // GPSMsg.direction = mqtt_client_->cb->truck1_direction;
    // GPSMsg.serial = mqtt_client_->cb->truck1_serial;
    truck1_pos_pub.publish(GPSMsg);
}

void RosPubTruck2Pos()
{
    GPSMsg.position[0] = mqtt_client_->cb->truck2_pos[0];
    GPSMsg.position[1] = mqtt_client_->cb->truck2_pos[1];
    GPSMsg.position[2] = mqtt_client_->cb->truck2_pos[2];
    GPSMsg.position[3] = mqtt_client_->cb->truck2_pos[3];
    GPSMsg.velocity = mqtt_client_->cb->truck2_vel;
    GPSMsg.acceleration[0] = mqtt_client_->cb->truck2_acc[0];
    GPSMsg.acceleration[1] = mqtt_client_->cb->truck2_acc[1];
    GPSMsg.acceleration[2] = mqtt_client_->cb->truck2_acc[2];
    GPSMsg.curvature = mqtt_client_->cb->truck2_cur;
    // GPSMsg.direction = mqtt_client_->cb->truck2_direction;
    // GPSMsg.serial = mqtt_client_->cb->truck2_serial;
    truck2_pos_pub.publish(GPSMsg);
}

void RosPubTruck3Pos()
{
    GPSMsg.position[0] = mqtt_client_->cb->truck3_pos[0];
    GPSMsg.position[1] = mqtt_client_->cb->truck3_pos[1];
    GPSMsg.position[2] = mqtt_client_->cb->truck3_pos[2];
    GPSMsg.position[3] = mqtt_client_->cb->truck3_pos[3];
    GPSMsg.velocity = mqtt_client_->cb->truck3_vel;
    GPSMsg.acceleration[0] = mqtt_client_->cb->truck3_acc[0];
    GPSMsg.acceleration[1] = mqtt_client_->cb->truck3_acc[1];
    GPSMsg.acceleration[2] = mqtt_client_->cb->truck3_acc[2];
    GPSMsg.curvature = mqtt_client_->cb->truck3_cur;
    // GPSMsg.direction = mqtt_client_->cb->truck3_direction;
    // GPSMsg.serial = mqtt_client_->cb->truck3_serial;
    truck3_pos_pub.publish(GPSMsg);
}

void RosPubTruck4Pos()
{
    GPSMsg.position[0] = mqtt_client_->cb->truck4_pos[0];
    GPSMsg.position[1] = mqtt_client_->cb->truck4_pos[1];
    GPSMsg.position[2] = mqtt_client_->cb->truck4_pos[2];
    GPSMsg.position[3] = mqtt_client_->cb->truck4_pos[3];
    GPSMsg.velocity = mqtt_client_->cb->truck4_vel;
    GPSMsg.acceleration[0] = mqtt_client_->cb->truck4_acc[0];
    GPSMsg.acceleration[1] = mqtt_client_->cb->truck4_acc[1];
    GPSMsg.acceleration[2] = mqtt_client_->cb->truck4_acc[2];
    GPSMsg.curvature = mqtt_client_->cb->truck4_cur;
    // GPSMsg.direction = mqtt_client_->cb->truck4_direction;
    // GPSMsg.serial = mqtt_client_->cb->truck4_serial;
    truck4_pos_pub.publish(GPSMsg);
}

void RosPubTruck5Pos()
{
    GPSMsg.position[0] = mqtt_client_->cb->truck5_pos[0];
    GPSMsg.position[1] = mqtt_client_->cb->truck5_pos[1];
    GPSMsg.position[2] = mqtt_client_->cb->truck5_pos[2];
    GPSMsg.position[3] = mqtt_client_->cb->truck5_pos[3];
    GPSMsg.velocity = mqtt_client_->cb->truck5_vel;
    GPSMsg.acceleration[0] = mqtt_client_->cb->truck5_acc[0];
    GPSMsg.acceleration[1] = mqtt_client_->cb->truck5_acc[1];
    GPSMsg.acceleration[2] = mqtt_client_->cb->truck5_acc[2];
    GPSMsg.curvature = mqtt_client_->cb->truck5_cur;
    // GPSMsg.direction = mqtt_client_->cb->truck5_direction;
    // GPSMsg.serial = mqtt_client_->cb->truck5_serial;
    truck5_pos_pub.publish(GPSMsg);
}

void RosPubTruck6Pos()
{
    GPSMsg.position[0] = mqtt_client_->cb->truck6_pos[0];
    GPSMsg.position[1] = mqtt_client_->cb->truck6_pos[1];
    GPSMsg.position[2] = mqtt_client_->cb->truck6_pos[2];
    GPSMsg.position[3] = mqtt_client_->cb->truck6_pos[3];
    GPSMsg.velocity = mqtt_client_->cb->truck6_vel;
    GPSMsg.acceleration[0] = mqtt_client_->cb->truck6_acc[0];
    GPSMsg.acceleration[1] = mqtt_client_->cb->truck6_acc[1];
    GPSMsg.acceleration[2] = mqtt_client_->cb->truck6_acc[2];
    GPSMsg.curvature = mqtt_client_->cb->truck6_cur;
    // GPSMsg.direction = mqtt_client_->cb->truck6_direction;
    // GPSMsg.serial = mqtt_client_->cb->truck6_serial;
    truck6_pos_pub.publish(GPSMsg);
}

void RosPubTruck7Pos()
{
    GPSMsg.position[0] = mqtt_client_->cb->truck7_pos[0];
    GPSMsg.position[1] = mqtt_client_->cb->truck7_pos[1];
    GPSMsg.position[2] = mqtt_client_->cb->truck7_pos[2];
    GPSMsg.position[3] = mqtt_client_->cb->truck7_pos[3];
    GPSMsg.velocity = mqtt_client_->cb->truck7_vel;
    GPSMsg.acceleration[0] = mqtt_client_->cb->truck7_acc[0];
    GPSMsg.acceleration[1] = mqtt_client_->cb->truck7_acc[1];
    GPSMsg.acceleration[2] = mqtt_client_->cb->truck7_acc[2];
    GPSMsg.curvature = mqtt_client_->cb->truck7_cur;
    // GPSMsg.direction = mqtt_client_->cb->truck7_direction;
    // GPSMsg.serial = mqtt_client_->cb->truck7_serial;
    truck7_pos_pub.publish(GPSMsg);
}

void RosPubTruck8Pos()
{
    GPSMsg.position[0] = mqtt_client_->cb->truck8_pos[0];
    GPSMsg.position[1] = mqtt_client_->cb->truck8_pos[1];
    GPSMsg.position[2] = mqtt_client_->cb->truck8_pos[2];
    GPSMsg.position[3] = mqtt_client_->cb->truck8_pos[3];
    GPSMsg.velocity = mqtt_client_->cb->truck8_vel;
    GPSMsg.acceleration[0] = mqtt_client_->cb->truck8_acc[0];
    GPSMsg.acceleration[1] = mqtt_client_->cb->truck8_acc[1];
    GPSMsg.acceleration[2] = mqtt_client_->cb->truck8_acc[2];
    GPSMsg.curvature = mqtt_client_->cb->truck8_cur;
    // GPSMsg.direction = mqtt_client_->cb->truck8_direction;
    // GPSMsg.serial = mqtt_client_->cb->truck8_serial;
    truck8_pos_pub.publish(GPSMsg);
}

void RosPubTruck9Pos()
{
    GPSMsg.position[0] = mqtt_client_->cb->truck9_pos[0];
    GPSMsg.position[1] = mqtt_client_->cb->truck9_pos[1];
    GPSMsg.position[2] = mqtt_client_->cb->truck9_pos[2];
    GPSMsg.position[3] = mqtt_client_->cb->truck9_pos[3];
    GPSMsg.velocity = mqtt_client_->cb->truck9_vel;
    GPSMsg.acceleration[0] = mqtt_client_->cb->truck9_acc[0];
    GPSMsg.acceleration[1] = mqtt_client_->cb->truck9_acc[1];
    GPSMsg.acceleration[2] = mqtt_client_->cb->truck9_acc[2];
    GPSMsg.curvature = mqtt_client_->cb->truck9_cur;
    // GPSMsg.direction = mqtt_client_->cb->truck9_direction;
    // GPSMsg.serial = mqtt_client_->cb->truck9_serial;
    truck9_pos_pub.publish(GPSMsg);
}

void RosPubTruck1Info()
{
    ObjectMsg.object_id = mqtt_client_->cb->behavior_id1;
    ObjectMsg.lane_id = mqtt_client_->cb->behavior_lane1;
    ObjectMsg.velocity = mqtt_client_->cb->behavior_vel1;
    //    ObjectMsg.acceleration = mqtt_client_->cb->behavior_acc1;
    ObjectMsg.direction = mqtt_client_->cb->behavior_direction1;
    ObjectMsg.lane_pos = mqtt_client_->cb->behavior_lane_pos1;
    //    ObjectMsg.index = mqtt_client_->cb->behavior_index1;
    //    ObjectMsg.interval = mqtt_client_->cb->behavior_interval1;
    truck1_info_pub.publish(ObjectMsg);
}

void RosPubTruck2Info()
{
    ObjectMsg.object_id = mqtt_client_->cb->behavior_id2;
    ObjectMsg.lane_id = mqtt_client_->cb->behavior_lane2;
    ObjectMsg.velocity = mqtt_client_->cb->behavior_vel2;
    ObjectMsg.direction = mqtt_client_->cb->behavior_direction2;
    ObjectMsg.lane_pos = mqtt_client_->cb->behavior_lane_pos2;
    truck2_info_pub.publish(ObjectMsg);
}

void RosPubTruck3Info()
{
    ObjectMsg.object_id = mqtt_client_->cb->behavior_id3;
    ObjectMsg.lane_id = mqtt_client_->cb->behavior_lane3;
    ObjectMsg.velocity = mqtt_client_->cb->behavior_vel3;
    ObjectMsg.direction = mqtt_client_->cb->behavior_direction3;
    ObjectMsg.lane_pos = mqtt_client_->cb->behavior_lane_pos3;
    truck3_info_pub.publish(ObjectMsg);
}

void RosPubTruck4Info()
{
    ObjectMsg.object_id = mqtt_client_->cb->behavior_id4;
    ObjectMsg.lane_id = mqtt_client_->cb->behavior_lane4;
    ObjectMsg.velocity = mqtt_client_->cb->behavior_vel4;
    ObjectMsg.direction = mqtt_client_->cb->behavior_direction4;
    ObjectMsg.lane_pos = mqtt_client_->cb->behavior_lane_pos4;
    truck4_info_pub.publish(ObjectMsg);
}

void RosPubTruck5Info()
{
    ObjectMsg.object_id = mqtt_client_->cb->behavior_id5;
    ObjectMsg.lane_id = mqtt_client_->cb->behavior_lane5;
    ObjectMsg.velocity = mqtt_client_->cb->behavior_vel5;
    ObjectMsg.direction = mqtt_client_->cb->behavior_direction5;
    ObjectMsg.lane_pos = mqtt_client_->cb->behavior_lane_pos5;
    truck5_info_pub.publish(ObjectMsg);
}

void RosPubTruck6Info()
{
    ObjectMsg.object_id = mqtt_client_->cb->behavior_id6;
    ObjectMsg.lane_id = mqtt_client_->cb->behavior_lane6;
    ObjectMsg.velocity = mqtt_client_->cb->behavior_vel6;
    ObjectMsg.direction = mqtt_client_->cb->behavior_direction6;
    ObjectMsg.lane_pos = mqtt_client_->cb->behavior_lane_pos6;
    truck6_info_pub.publish(ObjectMsg);
}

void RosPubTruck7Info()
{
    ObjectMsg.object_id = mqtt_client_->cb->behavior_id7;
    ObjectMsg.lane_id = mqtt_client_->cb->behavior_lane7;
    ObjectMsg.velocity = mqtt_client_->cb->behavior_vel7;
    ObjectMsg.direction = mqtt_client_->cb->behavior_direction7;
    ObjectMsg.lane_pos = mqtt_client_->cb->behavior_lane_pos7;
    truck7_info_pub.publish(ObjectMsg);
}

void RosPubTruck8Info()
{
    ObjectMsg.object_id = mqtt_client_->cb->behavior_id8;
    ObjectMsg.lane_id = mqtt_client_->cb->behavior_lane8;
    ObjectMsg.velocity = mqtt_client_->cb->behavior_vel8;
    ObjectMsg.direction = mqtt_client_->cb->behavior_direction8;
    ObjectMsg.lane_pos = mqtt_client_->cb->behavior_lane_pos8;
    truck8_info_pub.publish(ObjectMsg);
}

void RosPubTruck9Info()
{
    ObjectMsg.object_id = mqtt_client_->cb->behavior_id9;
    ObjectMsg.lane_id = mqtt_client_->cb->behavior_lane9;
    ObjectMsg.velocity = mqtt_client_->cb->behavior_vel9;
    ObjectMsg.direction = mqtt_client_->cb->behavior_direction9;
    ObjectMsg.lane_pos = mqtt_client_->cb->behavior_lane_pos9;
    truck9_info_pub.publish(ObjectMsg);
}
void RosPubDigger1Pos()
{
    GPSMsg.position[0] = mqtt_client_->cb->digger1_pos[0];
    GPSMsg.position[1] = mqtt_client_->cb->digger1_pos[1];
    GPSMsg.position[2] = mqtt_client_->cb->digger1_pos[2];
    GPSMsg.position[3] = mqtt_client_->cb->digger1_pos[3];
    digger1_pos_pub.publish(GPSMsg);
}

void RosPubDigger2Pos()
{
    GPSMsg.position[0] = mqtt_client_->cb->digger2_pos[0];
    GPSMsg.position[1] = mqtt_client_->cb->digger2_pos[1];
    GPSMsg.position[2] = mqtt_client_->cb->digger2_pos[2];
    GPSMsg.position[3] = mqtt_client_->cb->digger2_pos[3];
    digger2_pos_pub.publish(GPSMsg);
}

void RosPubVisionPos()
{
    GPSMsg.position[0] = mqtt_client_->cb->vision_pos[0];
    GPSMsg.position[1] = mqtt_client_->cb->vision_pos[1];
    GPSMsg.position[2] = mqtt_client_->cb->vision_pos[2];
    GPSMsg.position[3] = mqtt_client_->cb->vision_pos[3];
    GPSMsg.velocity = mqtt_client_->cb->vision_vel;
    GPSMsg.acceleration[0] = mqtt_client_->cb->vision_acc[0];
    GPSMsg.acceleration[1] = mqtt_client_->cb->vision_acc[1];
    GPSMsg.acceleration[2] = mqtt_client_->cb->vision_acc[2];
    vision_pos_pub.publish(GPSMsg);
}

void RosPubIsContinueInfo()
{
    IsContinueMsg.isContinue = mqtt_client_->cb->is_continue;
    IsContinueMsg.taskId = mqtt_client_->cb->continue_taskID;
    IsContinueMsg.msgID = mqtt_client_->cb->continue_msgID;
    is_continue_pub.publish(IsContinueMsg);
}

void RosPubFollowDistanceInfo()
{
    FollowDistanceMsg.ID = mqtt_client_->cb->diatance_ID;
    FollowDistanceMsg.taskID = mqtt_client_->cb->diatance_taskID;
    FollowDistanceMsg.msgID = mqtt_client_->cb->distance_msgID;
    FollowDistanceMsg.followDistance = mqtt_client_->cb->follow_distance;
    follow_distance_pub.publish(FollowDistanceMsg);
}

void RosPubOverTakingInfo()
{
    OverTakingMsg.action = mqtt_client_->cb->overTaking_action;
    OverTakingMsg.serialNum = mqtt_client_->cb->overTaking_serialNum;
    OverTakingMsg.msgID = mqtt_client_->cb->overTaking_msgID;
    OverTakingMsg.timeStamp = mqtt_client_->cb->overTaking_timeStamp;
    over_taking_pub.publish(OverTakingMsg);
}

void RosPubParkPotParkInfo()
{
    ParkPotParkMsg.taskId = mqtt_client_->cb->park_taskID;
    ParkPotParkMsg.msgID = mqtt_client_->cb->park_msgID;
    ParkPotParkMsg.parkPosition[0] = mqtt_client_->cb->park_pos_x;
    ParkPotParkMsg.parkPosition[1] = mqtt_client_->cb->park_pos_y;
    ParkPotParkMsg.parkPosition[2] = mqtt_client_->cb->park_pos_heading;
    park_pot_park_pub.publish(ParkPotParkMsg);
}

void RosPubPaintObstacleInfo()
{
    common::DynamicObjectArray PaintObstaclemsg;

    PaintObstaclemsg.header.stamp = ros::Time::now();
    PaintObstaclemsg.header.frame_id = "map";

    for (const auto& obs : mqtt_client_->cb->paint_obstacles) {
        common::DynamicObject obj;
        obj.id = obs.id;
        // 设置形状类型为多边形
        obj.shape.type = common::Shape::POLYGON;   // 值为2
        geometry_msgs::Polygon polygon;
        for (const auto& pt : obs.points) {
            geometry_msgs::Point32 p;
            p.x = pt.x;
            p.y = pt.y;
            p.z = 0.0;   // 默认高度
            polygon.points.push_back(p);
        }
        obj.shape.footprint = polygon;
        obj.semantic.type = 0;//静态0
        // 其他字段（semantic, state等）保持默认，不填充
        PaintObstaclemsg.objects.push_back(obj);
    }

    paint_obstacle_pub.publish(PaintObstaclemsg);
    ROS_INFO("Published paint obstacle to /planning_mqtt_detour_obstacles");
    logger->info("ROS,Publish,Paint Obstacle");
}

/* 把 PlanningData -> VehicleType 的转换函数 */
common::VehicleType toRosMsg(const PlanningData &pd)
{
    common::VehicleType vt;
    vt.header.seq = pd.seq;
    vt.header.stamp = ros::Time::now();
    vt.header.frame_id = pd.frame_id;

    vt.frame_id = pd.vehicle.frame_id;

    vt.vehicle_pose.position_x = pd.vehicle.pose.position_x;
    vt.vehicle_pose.position_y = pd.vehicle.pose.position_y;
    vt.vehicle_pose.heading = pd.vehicle.pose.heading;

    vt.vel = pd.vehicle.vel;
    vt.acc = pd.vehicle.acc;
    vt.angle = pd.vehicle.angle;

    vt.unreached_trajectory.clear();
    for (const auto &tp : pd.vehicle.trajectory)
    {
        common::TrajectoryPoint ros_tp;
        ros_tp.x = tp.x;
        ros_tp.y = tp.y;
        ros_tp.yaw = tp.yaw;
        ros_tp.kappa = tp.kappa;
        ros_tp.s = tp.s;
        ros_tp.dkappa = tp.dkappa;
        ros_tp.ddkappa = tp.ddkappa;
        ros_tp.x_derivative = tp.x_derivative;
        ros_tp.y_derivative = tp.y_derivative;
        ros_tp.speed = tp.speed;
        ros_tp.a = tp.a;
        ros_tp.relative_time = tp.relative_time;
        ros_tp.da = tp.da;
        ros_tp.angle = tp.angle;
        ros_tp.d = tp.d;
        ros_tp.type = tp.type;
        ros_tp.direction = tp.direction;
        vt.unreached_trajectory.emplace_back(ros_tp);
    }
    return vt;
}

/* 定时把 3 台车打包发布 */
// 新增 mqtt发送给plan模块其余3台车的实时数据消息
void MsgMqtt2Plan()
{
    MqttToPlanMsg.header.stamp = ros::Time::now();
    MqttToPlanMsg.header.frame_id = "map";
    MqttToPlanMsg.sub_vehicle.clear();

    double timeout = 1.0;  // 1秒内没收到消息就认为离线

    //ROS_INFO("g_truck1 Time =  %.3f s",(ros::Time::now() - mqtt_client_->cb->last_traj_time[0]).toSec());
    //ROS_INFO("g_truck1 Time =  %.3f s",(ros::Time::now() - mqtt_client_->cb->last_traj_time[1]).toSec());
    //ROS_INFO("g_truck1 Time =  %.3f s",(ros::Time::now() - mqtt_client_->cb->last_traj_time[2]).toSec());
    if (ros::Time::now() - mqtt_client_->cb->last_traj_time[0] < ros::Duration(timeout)) {
        MqttToPlanMsg.sub_vehicle.push_back(toRosMsg(g_truck1));
    }
    if (ros::Time::now() - mqtt_client_->cb->last_traj_time[1] < ros::Duration(timeout)) {
        MqttToPlanMsg.sub_vehicle.push_back(toRosMsg(g_truck2));
    }
    if (ros::Time::now() - mqtt_client_->cb->last_traj_time[2] < ros::Duration(timeout)) {
        MqttToPlanMsg.sub_vehicle.push_back(toRosMsg(g_truck3));
    }
    if (ros::Time::now() - mqtt_client_->cb->last_traj_time[3] < ros::Duration(timeout)) {
        MqttToPlanMsg.sub_vehicle.push_back(toRosMsg(g_truck4));
    }
    if (ros::Time::now() - mqtt_client_->cb->last_traj_time[4] < ros::Duration(timeout)) {
        MqttToPlanMsg.sub_vehicle.push_back(toRosMsg(g_truck5));
    }
    if (ros::Time::now() - mqtt_client_->cb->last_traj_time[5] < ros::Duration(timeout)) {
        MqttToPlanMsg.sub_vehicle.push_back(toRosMsg(g_truck6));
    }
    if (ros::Time::now() - mqtt_client_->cb->last_traj_time[6] < ros::Duration(timeout)) {
        MqttToPlanMsg.sub_vehicle.push_back(toRosMsg(g_truck7));
    }
    if (ros::Time::now() - mqtt_client_->cb->last_traj_time[7] < ros::Duration(timeout)) {
        MqttToPlanMsg.sub_vehicle.push_back(toRosMsg(g_truck8));
    }
    if (ros::Time::now() - mqtt_client_->cb->last_traj_time[8] < ros::Duration(timeout)) {
        MqttToPlanMsg.sub_vehicle.push_back(toRosMsg(g_truck9));
    }
    mqtt_to_plan_pub.publish(MqttToPlanMsg);
}
/*
void MsgMqtt2Plan()
{
    MqttToPlanMsg.header.stamp = ros::Time::now();
    MqttToPlanMsg.header.frame_id = "map";

    // 依次把 3 台车塞进数组
    if (mqtt_client_->cb->traj1_flag == 1 || mqtt_client_->cb->traj2_flag == 1 || mqtt_client_->cb->traj3_flag == 1)
    {
        //ROS_INFO("traj1_flag = %d,traj2_flag = %d,traj3_flag = %d",mqtt_client_->cb->traj1_flag,mqtt_client_->cb->traj2_flag,mqtt_client_->cb->traj3_flag);
        MqttToPlanMsg.sub_vehicle.clear();
        if (mqtt_client_->cb->traj1_flag == 1)
        {
            MqttToPlanMsg.sub_vehicle.push_back(toRosMsg(g_truck1));
            mqtt_client_->cb->traj1_flag = 0;
        }
        if (mqtt_client_->cb->traj2_flag == 1)
        {
            MqttToPlanMsg.sub_vehicle.push_back(toRosMsg(g_truck2));
            mqtt_client_->cb->traj2_flag = 0;
        }
        if (mqtt_client_->cb->traj3_flag == 1)
        {
            MqttToPlanMsg.sub_vehicle.push_back(toRosMsg(g_truck3));
            mqtt_client_->cb->traj3_flag = 0;
        }
    }
    mqtt_to_plan_pub.publish(MqttToPlanMsg);
}
*/

void RosPubUpload()
{
    UploadMsg.path = mqtt_client_->cb->upload_path;
    upload_pub.publish(UploadMsg);

    ROS_INFO("ROS Publish Upload Path.\n");
    logger->info("ROS,Publish,Upload Path");
}

int main(int argc, char **argv)
{

    ros::init(argc, argv, "mqtt");
    ros::NodeHandle n;

    printf("%s", version);

    std::time_t now = std::time(nullptr);
    std::tm *ptm = std::localtime(&now);

    // 创建一个包含日期和时间的文件名
    std::stringstream ss;
    ss << std::put_time(ptm, "%Y-%m-%d_%H-%M-%S");
    std::string filename = std::string(get_current_dir_name()) + "/logs/mqtt/" + "log_" + ss.str() + ".csv";

    spdlog::set_level(spdlog::level::info);
    spdlog::flush_every(std::chrono::seconds(30));
    // 创建一个spdlog的logger，输出到CSV文件
    logger = spdlog::basic_logger_mt("csv_logger", filename);

    // 设置日志格式，使其符合CSV格式
    logger->set_pattern("%Y-%m-%d %H:%M:%S,%L,%v");

    std::ofstream logFile(filename);
    if (logFile.is_open())
    {
        logFile << "Time,Level,Client,Action,Content" << std::endl;
        logFile.close();
    }
    // logger->info("{}",version);

    // mqtt_client_ = new mqtt_client(cfgID.SERVER_ADDRESS);
    mqtt_client_ = new mqtt_client();
    // LOG(INFO) << "MQTT CLIENT STARTS";

    const std::string key_grid1 = mqtt_client_->cb->grid_key;
    ROS_INFO("MQTT Receive map grid key file. grid_key: [%s]", key_grid1.c_str());
    truck_state_sub = n.subscribe<decision::TruckState>("truck_state", 1000, TruckStateCallBack);
    truck_avoid_sub = n.subscribe<decision::TruckAvoid>("truck_avoid", 1, TruckAvoidCallBack);
    truck_ack_sub = n.subscribe<decision::TruckAck>("truck_ack", 1, TruckAckCallBack);
    truck_traj_sub = n.subscribe<common::Planning2Mqtt>("/mqtt_status_info", 1000, TruckTrajCallBack); // 1000
    //truck_Min_dis_sub = n.subscribe<common::PlanInfo>("/des_status_info", 1000, TruckMinDisCallBack);
    truck_Min_dis_sub = n.subscribe<common::Planning2Decision>("/des_status_info", 1000, TruckMinDisCallBack);
    truck_ctrl_sub = n.subscribe<model_predictive_control::tracking_control>("Data_test", 1000, TruckCtrlCallBack);
    chassis_state_sub = n.subscribe<cansensor::chassis_state>("/chassis_state", 1000, TruckChassisStateCallBack);
    gateway_state_sub = n.subscribe<cansensor::gateway>("gateway_state", 1000, TruckGatewayStateCallBack);
    chassis_ctrl_sub = n.subscribe<cansensor::chassis_control>("/mpc_control", 1000, TruckChassisCtrlCallBack);
    decision_2_ctrl_sub = n.subscribe<decision::msg_Decision2Ctrl>("msg_decision2ctrl", 1, TruckDecision2CtrlCallBack);
    behavior_sub = n.subscribe<behavior::BehaviorInfo>("/behavior_info", 1000, TruckBehaviorInfoCallBack);
    //perception_sub = n.subscribe<common::ObsInfo>("/stop_obs", 100, ObstaclesInfoCallBack);
    perception_sub = n.subscribe<vehicle_plan::stop_obs>("/stop_obs", 100, ObstaclesInfoCallBack);
    cross_perception_sub = n.subscribe<vehicle_plan::DetourObs>("/planning/detour_obs", 100, CrossObstaclesInfoCallBack);//绕障过程障碍物显示
    can_state_sub = n.subscribe<cansensor::can_state>("can_state", 100, CanStateInfoCallBack);
    map_sub = n.subscribe<obstacle_msg::mapping_status>("/mapping/status", 100, MapStateInfoCallBack);
    wall_sub = n.subscribe<obstacle_msg::wall_status>("/wall/status", 100, WallStateInfoCallBack);
    boundary_points_sub = n.subscribe<obstacle_msg::Point2DArray>("/perception/boundary_points", 100, BoundaryPointsCallBack);

    brain_command_pub = n.advertise<mqtt::BrainCommand>("brain_command", 1);
    brain_task_pub = n.advertise<mqtt::BrainTask>("brain_task", 1);
    brain_switch_pub = n.advertise<mqtt::BrainSwitch>("brain_switch", 1);
    brain_detour_pub = n.advertise<mqtt::Detour>("brain_detour", 1);
    //load_task_pub = n.advertise<mqtt::LoadTask>("brain_load_task", 1);
    // brain_unload_pub = n.advertise<mqtt::BrainUnload>("brain_unload",1);
    brain_vel_pub = n.advertise<mqtt::BrainTempVel>("brain_temp_vel", 1);
    brain_light_pub = n.advertise<mqtt::BrainLight>("brain_light", 1);
    brain_horn_pub = n.advertise<mqtt::BrainHorn>("brain_horn", 1);

    comm_pub = n.advertise<mqtt::Comm>("mqtt_comm", 1000);

    truck1_pos_pub = n.advertise<mqtt::GPSData>("truck1_pos", 1000);
    truck2_pos_pub = n.advertise<mqtt::GPSData>("truck2_pos", 1000);
    truck3_pos_pub = n.advertise<mqtt::GPSData>("truck3_pos", 1000);
    truck4_pos_pub = n.advertise<mqtt::GPSData>("truck4_pos", 1000);
    truck5_pos_pub = n.advertise<mqtt::GPSData>("truck5_pos", 1000);
    truck6_pos_pub = n.advertise<mqtt::GPSData>("truck6_pos", 1000);
    truck7_pos_pub = n.advertise<mqtt::GPSData>("truck7_pos", 1000);
    truck8_pos_pub = n.advertise<mqtt::GPSData>("truck8_pos", 1000);
    truck9_pos_pub = n.advertise<mqtt::GPSData>("truck9_pos", 1000);

    digger1_pos_pub = n.advertise<mqtt::GPSData>("digger1_pos", 1000);
    digger2_pos_pub = n.advertise<mqtt::GPSData>("digger2_pos", 1000);

    vision_pos_pub = n.advertise<mqtt::GPSData>("vision_pos", 1000);
    // mqtt发布给plan模块多个车辆数据的话题。
    mqtt_to_plan_pub = n.advertise<common::Mqtt2Planning>("planning_mqtt_info", 50); // 1000

    upload_pub = n.advertise<mqtt::UploadData>("png_upload", 1);
    backend_pub = n.advertise<mqtt::BackendReply>("backend_reply", 1);

    truck1_info_pub = n.advertise<behavior::ObjectInfo>("object1_info", 1);
    truck2_info_pub = n.advertise<behavior::ObjectInfo>("object2_info", 1);
    truck3_info_pub = n.advertise<behavior::ObjectInfo>("object3_info", 1);
    truck4_info_pub = n.advertise<behavior::ObjectInfo>("object4_info", 1);
    truck5_info_pub = n.advertise<behavior::ObjectInfo>("object5_info", 1);
    truck6_info_pub = n.advertise<behavior::ObjectInfo>("object6_info", 1);
    truck7_info_pub = n.advertise<behavior::ObjectInfo>("object7_info", 1);
    truck8_info_pub = n.advertise<behavior::ObjectInfo>("object8_info", 1);
    truck9_info_pub = n.advertise<behavior::ObjectInfo>("object9_info", 1);

    is_continue_pub = n.advertise<mqtt::IsContinue>("isContinue_info", 1);
    park_pot_park_pub = n.advertise<mqtt::ParkPotPark>("parkSpotPark_info", 1);

    follow_distance_pub = n.advertise<mqtt::FollowDistance>("followDistance_info", 1);
    over_taking_pub = n.advertise<mqtt::OverTaking>("overTaking_info", 1);
    paint_obstacle_pub = n.advertise<common::DynamicObjectArray>("/planning_mqtt_detour_obstacles", 1);

    ros::Timer timer = n.createTimer(ros::Duration(0.05),[](const ros::TimerEvent&){MsgMqtt2Plan();},false,true);//20ms的频率

    if (mqtt_client_->client->is_connected())
    {
        MqttPubTruckAccess();
    }

    ros::Rate loop_rate(20);

    std::thread pthread(loop);

    while (ros::ok())
    {
        temp += 1;

        if (mqtt_client_->client->is_connected())
        {
            //MqttPubTruckTraj();
            //MsgMqtt2Plan();
            if (mqtt_client_->cb->task_flag == 1)
            {
                mqtt_client_->cb->task_flag = 0;
                RosPubBrainTask();
                MqttPubTruckReply(1);
            }

            if (mqtt_client_->cb->command_flag == 1)
            {
                mqtt_client_->cb->command_flag = 0;
                RosPubBrainCommand();
                MqttPubTruckReply(2);
            }

            if (mqtt_client_->cb->switch_flag == 1)
            {
                mqtt_client_->cb->switch_flag = 0;
                RosPubBrainSwitch();
                MqttPubTruckReply(3);
            }

            if (mqtt_client_->cb->detour_flag == 1)
            {
                mqtt_client_->cb->detour_flag = 0;
                RosPubDetour();
                MqttPubTruckReply(4);
            }

            if (mqtt_client_->cb->tempVel_flag == 1)
            {
                mqtt_client_->cb->tempVel_flag = 0;
                RosPubBrainVel();
                MqttPubTruckReply(5);
            }

            if (mqtt_client_->cb->light_flag == 1)
            {
                mqtt_client_->cb->light_flag = 0;
                RosPubBrainLight();
                MqttPubTruckReply(6);
            }

            if (mqtt_client_->cb->horn_flag == 1)
            {
                mqtt_client_->cb->horn_flag = 0;
                RosPubBrainHorn();
                MqttPubTruckReply(7);
            }

            if (mqtt_client_->cb->is_parkpotpark_flag == 1)
            {
                RosPubParkPotParkInfo();
                mqtt_client_->cb->is_parkpotpark_flag = 0;
                MqttPubTruckReply(8);
            }

            // 20250820新增
            if (mqtt_client_->cb->is_continue_flag == 1)
            {
                RosPubIsContinueInfo();
                mqtt_client_->cb->is_continue_flag = 0;
                MqttPubTruckReply(9);
            }

            if (mqtt_client_->cb->is_overTaking_flag == 1)
            {
                RosPubOverTakingInfo();
                mqtt_client_->cb->is_overTaking_flag = 0;
                MqttPubTruckReply(10);
            }
            // 20260820新增
            if (mqtt_client_->cb->is_distance_flag == 1)
            {
                RosPubFollowDistanceInfo();
                mqtt_client_->cb->is_distance_flag = 0;
                MqttPubTruckReply(11);
            }
            //调度系统装载操作通知无人矿卡的任务（矿卡无需任务操作）
//            if (mqtt_client_->cb->loadtask_flag == 1)
//            {
//                mqtt_client_->cb->loadtask_flag = 0;
//                RosPubLoadTask();
//                MqttPubTruckReply(12);
//            }

            if (mqtt_client_->cb->truck1_flag == 1)
            {
                RosPubTruck1Pos();
                mqtt_client_->cb->truck1_flag = 0;
            }

            if (mqtt_client_->cb->truck2_flag == 1)
            {
                RosPubTruck2Pos();
                mqtt_client_->cb->truck2_flag = 0;
            }

            if (mqtt_client_->cb->truck3_flag == 1)
            {
                RosPubTruck3Pos();
                mqtt_client_->cb->truck3_flag = 0;
            }

            if (mqtt_client_->cb->truck4_flag == 1)
            {
                RosPubTruck4Pos();
                mqtt_client_->cb->truck4_flag = 0;
            }

            if (mqtt_client_->cb->truck5_flag == 1)
            {
                RosPubTruck5Pos();
                mqtt_client_->cb->truck5_flag = 0;
            }

            if (mqtt_client_->cb->truck6_flag == 1)
            {
                RosPubTruck6Pos();
                mqtt_client_->cb->truck6_flag = 0;
            }

            if (mqtt_client_->cb->truck7_flag == 1)
            {
                RosPubTruck7Pos();
                mqtt_client_->cb->truck7_flag = 0;
            }

            if (mqtt_client_->cb->truck8_flag == 1)
            {
                RosPubTruck8Pos();
                mqtt_client_->cb->truck8_flag = 0;
            }

            if (mqtt_client_->cb->truck9_flag == 1)
            {
                RosPubTruck9Pos();
                mqtt_client_->cb->truck9_flag = 0;
            }

            if (mqtt_client_->cb->digger1_flag == 1)
            {
                RosPubDigger1Pos();
                mqtt_client_->cb->digger1_flag = 0;
            }

            if (mqtt_client_->cb->digger2_flag == 1)
            {
                RosPubDigger2Pos();
                mqtt_client_->cb->digger2_flag = 0;
            }
            //
            if (mqtt_client_->cb->visionvehicle_flag == 1)
            {
                RosPubVisionPos();
                mqtt_client_->cb->visionvehicle_flag = 0;
            }

            //20260908新增调度系统指定障碍物
            if (mqtt_client_->cb->is_paint_obstacle_flag == 1)
            {
                RosPubPaintObstacleInfo();
                mqtt_client_->cb->is_paint_obstacle_flag = 0;
            }
            //
            if (mqtt_client_->cb->upload_flag == 1)
            {
                RosPubUpload();
                mqtt_client_->cb->upload_flag = 0;
            }

            if (mqtt_client_->cb->behavior_flag1 == 1)
            {
                RosPubTruck1Info();
                mqtt_client_->cb->behavior_flag1 = 0;
            }

            if (mqtt_client_->cb->behavior_flag2 == 1)
            {
                RosPubTruck2Info();
                mqtt_client_->cb->behavior_flag2 = 0;
            }

            if (mqtt_client_->cb->behavior_flag3 == 1)
            {
                RosPubTruck3Info();
                mqtt_client_->cb->behavior_flag3 = 0;
            }

            if (mqtt_client_->cb->behavior_flag4 == 1)
            {
                RosPubTruck4Info();
                mqtt_client_->cb->behavior_flag4 = 0;
            }

            if (mqtt_client_->cb->behavior_flag5 == 1)
            {
                RosPubTruck5Info();
                mqtt_client_->cb->behavior_flag5 = 0;
            }

            if (mqtt_client_->cb->behavior_flag6 == 1)
            {
                RosPubTruck6Info();
                mqtt_client_->cb->behavior_flag6 = 0;
            }

            if (mqtt_client_->cb->behavior_flag7 == 1)
            {
                RosPubTruck7Info();
                mqtt_client_->cb->behavior_flag7 = 0;
            }

            if (mqtt_client_->cb->behavior_flag8 == 1)
            {
                RosPubTruck8Info();
                mqtt_client_->cb->behavior_flag8 = 0;
            }

            if (mqtt_client_->cb->behavior_flag9 == 1)
            {
                RosPubTruck9Info();
                mqtt_client_->cb->behavior_flag9 = 0;
            }

            //            if(mqtt_client_->cb->road_key_flag == 1)
            //            {
            //                mqtt_client_->cb->road_key_flag = 0;
            //                //RosPubBrainTask();
            //            }

            //            if(mqtt_client_->cb->grid_key_flag == 1)
            //            {
            //                mqtt_client_->cb->grid_key_flag = 0;
            //                //RosPubBrainTask();
            //            }
            std::string map_grid_key, map_road_key;
            bool want_grid = false, want_road = false;
            {
                std::lock_guard<std::mutex> lk(mqtt_client_->cb->map_key_mutex);
                want_grid = mqtt_client_->cb->grid_key_flag == 1;
                want_road = mqtt_client_->cb->road_key_flag == 1;
                map_grid_key = mqtt_client_->cb->grid_key;
                map_road_key = mqtt_client_->cb->road_key;
                mqtt_client_->cb->grid_key_flag = 0;
                mqtt_client_->cb->road_key_flag = 0;
            }
            if (want_grid || want_road)
                receive_map(map_grid_key, map_road_key, want_grid, want_road);
        }

        if (temp % 4 == 0)
        {
            MqttPubTruckTraj();// 5hz 200ms
        }

        if (temp % 10 == 0)
        {
            if (reconnect_flag == 1 && connect_success == 1)
            {
                // 订阅由 callback::connected() 统一恢复，避免重复订阅
                reconnect_flag = 0;
                MqttPubTruckAccess();
                // logger->info("MQTT Reconnect!");
            }

            if (mqtt_client_->client->is_connected())
            {
                MqttPubTruckInfo();
                MqttPubTruckState(); //2hz  500ms
                // MqttPubTruckObstacle();

                if (temp % 20 == 0)
                {

                    MqttPubTruckExtra();  // 1hz  1s
                    MqttPubTruckADCU();   // 1hz  1s
                    MqttPubTruckIC();     //
                    MqttPubTruckLCC();
                }
            }
        }

        ros::spinOnce();
        loop_rate.sleep();
    }

    pthread.join();

    return 0;
}
