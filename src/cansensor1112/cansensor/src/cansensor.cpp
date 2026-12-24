// 从CAN接口读取真实传感器值
#include <cstdio>
#include <sstream>
#include "ros/ros.h"
// #include "std_msgs/String.h"
//  //大部分的数据结构和函数;

#include <sys/stat.h>
#include <arpa/inet.h>

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <net/if.h>
#include <linux/can/raw.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <linux/can.h>

#include <sys/types.h>
#include <sys/uio.h>

#include <fcntl.h>
#include <cwchar>
#include <clocale> //显示和打印中文字符

#include <signal.h>
#include <ctype.h>
#include <getopt.h>
#include <libgen.h>
#include <limits.h>

#include <cansensor/chassis_state.h>
#include <cansensor/chassis_control.h>
#include <cansensor/live_state.h>
#include <cansensor/fault_code.h>
#include <cansensor/can_state.h>
#include <decision/msg_Decision2Ctrl.h>
#include <decision/msg_Ctrl2Decision.h>
#include <common/Planning2Decision.h>
#include <cansensor/gateway.h>

#include <std_msgs/Int64.h>
#include <std_msgs/Float64.h>
#include <iostream>
#include <vector>
#include <fstream>
#include <cmath>
#include "logfile.h"

#define PI 3.1415926
#define RAD (PI / 180.0)

cansensor::chassis_state chassis_state;
cansensor::chassis_control chassis_control;
cansensor::fault_code fault_code;
cansensor::can_state can_state;
cansensor::gateway gateway_state;

cansensor::live_state gui_data;
decision::msg_Decision2Ctrl decision_data;
decision::msg_Ctrl2Decision ctrl_data;
// common::Planning2Decision plan_data;

int d_cur_life_count = 0;
int d_last_life_count = 0;
int d_stop_count = 0;
int d_state = 0;

int c_cur_life_count = 0;
int c_last_life_count = 0;
int c_stop_count = 0;
int c_state = 0;

int gui_cur_life_count = 0;
int gui_last_life_count = 0;
int gui_stop_count = 0;
int gui_state = 0;

// int plan_cur_life_count = 0;
// int plan_last_life_count = 0;
// int plan_stop_count = 0;
// int plan_state = 0;
ros::Time common_last_stamp; // 最后一次收到 common plan模块心跳的时间
int plan_task_status;        // 规划任务状态（1表示行驶中，1s没收到数据即判断规划模块失联；其它情况，5s没收到数据即判断规划模块失联）
bool common_lost = false;    // true：已失联

int EBS_data_frame[8];
int EPB_data_frame[8];
int EHI_data_frame[8];
int engine_data_frame[8];
int TCU_data_frame[8];

void mpcCallBack(const cansensor::chassis_control::ConstPtr &msg)
{
    chassis_control.TargetThrottle = msg->TargetThrottle;
    chassis_control.TargetDec = msg->TargetDec;
    chassis_control.TargetGear = msg->TargetGear;
    chassis_control.TargetCurverature = msg->TargetCurverature;
    chassis_control.Parkcmd = msg->Parkcmd;
    chassis_control.IPC_RedunBrkReq = msg->IPC_RedunBrkReq;
    chassis_control.IPC_VehStartReq = msg->IPC_VehStartReq;
    chassis_control.auto_driving_enable = msg->auto_driving_enable;
    chassis_control.IPC_live_count = msg->IPC_live_count;
    chassis_control.IPC_BrkCtrlMode = msg->IPC_BrkCtrlMode;
    chassis_control.IPC_EBSDeceReq = msg->IPC_EBSDeceReq;
    chassis_control.IPC_ElecTqPctReq = msg->IPC_ElecTqPctReq;
    chassis_control.IPC_RtdTqPctReq = msg->IPC_RtdTqPctReq;
    chassis_control.IPC_WireCalibReq = msg->IPC_WireCalibReq;
    chassis_control.IPC_WireCalibGearEna = msg->IPC_WireCalibGearEna;
    chassis_control.IPC_WireCalibThroEna = msg->IPC_WireCalibThroEna;
    chassis_control.IPC_WireCalibBrkEna = msg->IPC_WireCalibBrkEna;
    chassis_control.IPC_WireCalibParkEna = msg->IPC_WireCalibParkEna;
    chassis_control.IPC_WireCalibSteerEna = msg->IPC_WireCalibSteerEna;
    chassis_control.IPC_AutoDrvSwSta = msg->IPC_AutoDrvSwSta;
    chassis_control.turn_light_enable = msg->turn_light_enable;
    chassis_control.LowBeamReq = msg->LowBeamReq;
    chassis_control.HighBeamReq = msg->HighBeamReq;
    chassis_control.BlindLampReq = msg->BlindLampReq;
    chassis_control.FrontWorkLampReq = msg->FrontWorkLampReq;
    chassis_control.PlatWorkLampReq = msg->PlatWorkLampReq;
    chassis_control.FogLampReq = msg->FogLampReq;
    chassis_control.HornReq = msg->HornReq;
    chassis_control.IPC_PositionLampReq = msg->IPC_PositionLampReq;
    chassis_control.IPC_RotWarnLampSta = msg->IPC_RotWarnLampSta;
    chassis_control.IPC_AxleDiffValveSta = msg->IPC_AxleDiffValveSta;
    chassis_control.IPC_WiperReq = msg->IPC_WiperReq;
    chassis_control.IPC_EACReq = msg->IPC_EACReq;
    chassis_control.unload_request = msg->unload_request;
    chassis_control.load_status = msg->load_status;
    chassis_control.IPC_VehMode = msg->IPC_VehMode;
    chassis_control.IPC_OilTankChangCmd = msg->IPC_OilTankChangCmd;
}

void Dec_to_Ctrl_CallBack(const decision::msg_Decision2Ctrl::ConstPtr &msg)
{
    decision_data.life_count = msg->life_count;
    d_cur_life_count = decision_data.life_count;
}

void Ctrl_to_Dec_CallBack(const decision::msg_Ctrl2Decision::ConstPtr &msg)
{
    ctrl_data.life_count = msg->life_count;
    c_cur_life_count = ctrl_data.life_count;
}

void gui_CallBack(const cansensor::live_state::ConstPtr &msg)
{
    gui_data.gui_live_count = msg->gui_live_count;
    gui_cur_life_count = gui_data.gui_live_count;
}

void plan_CallBack(const common::Planning2Decision::ConstPtr &msg)
{
    common_last_stamp = msg->header.stamp;
    plan_task_status = msg->task_status;
}

void sendHeartbeat(int s)
{
    static int live_count_send = 0;
    live_count_send = (live_count_send + 1) % 15; // 0-14
    struct can_frame write_frame[4] = {{0}};

    write_frame[1].can_id = 0x106; // 20ms
    write_frame[1].can_dlc = 8;
    write_frame[1].data[0] = int(chassis_control.TargetThrottle * 2.5);
    write_frame[1].data[1] = int(chassis_control.TargetDec * 100 + 20.47 * 100) & 0x0FF;
    write_frame[1].data[2] = (int(chassis_control.TargetDec * 100 + 20.47 * 100) >> 8) + (int(chassis_control.TargetGear) << 4);
    write_frame[1].data[3] = int(chassis_control.TargetCurverature * 4 + 8032 * 4) & 0x00FF;
    write_frame[1].data[4] = ((int(chassis_control.TargetCurverature * 4 + 8032 * 4) & 0xFF00) >> 8);
    write_frame[1].data[5] = int(chassis_control.Parkcmd + chassis_control.IPC_RedunBrkReq * 4 + chassis_control.IPC_VehStartReq * 16 + chassis_control.auto_driving_enable * 64);
    // write_frame[1].data[7] = int(live_count_send) << 4;
    if ((d_state == 1) || (c_state == 1) || (common_lost == true))
    {
        write_frame[1].data[7] = int(15) << 4;
    }
    else
    {
        write_frame[1].data[7] = int(live_count_send) << 4;
    }
    // ROS_INFO("live_count_send = %d",live_count_send);
    int nbytes_1 = write(s, &write_frame[1], sizeof(write_frame[1]));
}
void sendHeartbeat1(int s)
{
    struct can_frame write_frame[4] = {{0}};
    // 当前坡道,当前车辆加速度，目标车辆加速度，目标曲率，目标车速
    write_frame[2].can_id = 0x116; // 20ms
    write_frame[2].can_dlc = 8;
    write_frame[2].data[0] = int(chassis_control.IPC_BrkCtrlMode * 4) + ((int(chassis_control.IPC_EBSDeceReq * 100 + 20.47 * 100) & 0x00F) << 4);
    write_frame[2].data[1] = ((int(chassis_control.IPC_EBSDeceReq * 100 + 20.47 * 100) & 0xFF0) >> 4);
    write_frame[2].data[2] = int(chassis_control.IPC_ElecTqPctReq * 2.5);
    write_frame[2].data[3] = int(chassis_control.IPC_RtdTqPctReq);
    write_frame[2].data[4] = int(chassis_control.IPC_WireCalibReq + chassis_control.IPC_WireCalibGearEna * 4 + chassis_control.IPC_WireCalibThroEna * 8 + chassis_control.IPC_WireCalibBrkEna * 16 + chassis_control.IPC_WireCalibParkEna * 32 + chassis_control.IPC_WireCalibSteerEna * 64 + chassis_control.IPC_AutoDrvSwSta * 128);
    int nbytes_2 = write(s, &write_frame[2], sizeof(write_frame[2]));
}
void sendHeartbeat2(int s)
{
    struct can_frame write_frame[4] = {{0}};
    // 当前坡道,当前车辆加速度，目标车辆加速度，目标曲率，目标车速
    write_frame[3].can_id = 0x126; // 100ms
    write_frame[3].can_dlc = 8;
    write_frame[3].data[0] = int(chassis_control.turn_light_enable + chassis_control.LowBeamReq * 4 + chassis_control.HighBeamReq * 8 + chassis_control.BlindLampReq * 16 + chassis_control.FrontWorkLampReq * 32 + chassis_control.PlatWorkLampReq * 64 + chassis_control.FogLampReq * 128);
    write_frame[3].data[1] = int(chassis_control.HornReq + chassis_control.IPC_PositionLampReq * 2 + chassis_control.IPC_RotWarnLampSta * 4 + chassis_control.IPC_AxleDiffValveSta * 8 + chassis_control.IPC_WiperReq * 16);
    write_frame[3].data[2] = int(chassis_control.IPC_EACReq + chassis_control.unload_request * 16 + chassis_control.load_status * 64);
    write_frame[3].data[3] = int(chassis_control.IPC_VehMode + chassis_control.IPC_OilTankChangCmd * 4);
    int nbytes_3 = write(s, &write_frame[3], sizeof(write_frame[3]));
}

int main(int argc, char **argv)
{
    logfile log_;
    ros::init(argc, argv, "cansensor"); // ros节点初始化。
    ros::NodeHandle n;                  // 创建节点句柄。
    ros::AsyncSpinner spinner(1);       // ros多线程订阅消息,一个线程订阅多个消息. 使用1个线程。
    spinner.start();
    int nt = 0, live_count_send = 0, can_live_count = 0;
    // 订阅话题。
    // ros::Subscriber decision_sub = n.subscribe("decision_info" ,1000, DecisionCallBack);  //订阅decision_info话题发布的决策消息。
    // ros::Subscriber canmsg_sub = n.subscribe("vehicle_can_info" ,1000, CanmsgCallBack);   //订阅vehicle_can_info话题发布的CAN消息。
    ros::Subscriber mpc_sub = n.subscribe("mpc_control", 1000, mpcCallBack);                             // 订阅mpc话题发布的CAN消息。
    ros::Subscriber decision_to_ctrl_sub = n.subscribe("msg_decision2ctrl", 1000, Dec_to_Ctrl_CallBack); // 订阅decision发给control模块话题发布的心跳消息。
    ros::Subscriber ctrl_to_decision_sub = n.subscribe("msg_ctrl2decision", 1000, Ctrl_to_Dec_CallBack); // 订阅control发给decision模块话题发布的心跳消息。
    ros::Subscriber gui_live_sub = n.subscribe("gui_live_count", 1000, gui_CallBack);                    // 订阅gui模块话题发布的心跳消息。
    ros::Subscriber plan_live_sub = n.subscribe("/des_status_info", 1000, plan_CallBack);                // 订阅plan模块话题发布的心跳消息。
    // 发布线控底盘状态话题。
    ros::Publisher chassis_state_pub = n.advertise<cansensor::chassis_state>("chassis_state", 1000); // 创建一个publisher,发布名为chassis_state的topic。
    // 发布故障码话题
    // ros::Publisher fault_code_publisher = n.advertise<cansensor::fault_code>("fault_code_topic", 1); //创建故障码话题
    // 发布cansensor模块心跳话题及检测到的plan、decision和control心跳异常话题。
    ros::Publisher can_state_pub = n.advertise<cansensor::can_state>("can_state", 1000);
    // 发布814网关信号话题。
    ros::Publisher gateway_state_pub = n.advertise<cansensor::gateway>("gateway_state", 1000);

    // SCOKETCAN   can0    CAN通信的波特率为500kbps
    struct ifreq ifr;
    struct sockaddr_can addr;
    int s, i = 0;
    struct can_frame frame;
    struct can_frame write_frame[4] = {{0}};
    struct can_filter rfilter[41];

    s = socket(PF_CAN, SOCK_RAW, CAN_RAW); // 创建SocketCAN套接字.
    strcpy(ifr.ifr_name, "can0");
    ioctl(s, SIOCGIFINDEX, &ifr); // 指定can0设备.
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    bind(s, (struct sockaddr *)&addr, sizeof(addr)); // 将套接字与can0绑定.   原先的

    rfilter[0].can_id = 0x306;
    rfilter[0].can_mask = CAN_SFF_MASK;
    rfilter[1].can_id = 0x316;
    rfilter[1].can_mask = CAN_SFF_MASK;
    rfilter[2].can_id = 0x326;
    rfilter[2].can_mask = CAN_SFF_MASK;
    rfilter[3].can_id = 0x336;
    rfilter[3].can_mask = CAN_SFF_MASK;
    rfilter[4].can_id = 0x346;
    rfilter[4].can_mask = CAN_SFF_MASK;
    rfilter[5].can_id = 0x18FA0FE0;
    rfilter[5].can_mask = CAN_EFF_MASK;
    rfilter[6].can_id = 0x18FA11E0;
    rfilter[6].can_mask = CAN_EFF_MASK;
    rfilter[7].can_id = 0x0C01E0EF;
    rfilter[7].can_mask = CAN_EFF_MASK;
    rfilter[8].can_id = 0x0C02E0EF;
    rfilter[8].can_mask = CAN_EFF_MASK;

    rfilter[9].can_id = 0x18FE09D0;
    rfilter[9].can_mask = CAN_EFF_MASK;
    rfilter[10].can_id = 0x18FE0CD0;
    rfilter[10].can_mask = CAN_EFF_MASK;
    rfilter[11].can_id = 0x180005D0;
    rfilter[11].can_mask = CAN_EFF_MASK;

    rfilter[12].can_id = 0x180006D0;
    rfilter[12].can_mask = CAN_EFF_MASK;
    rfilter[13].can_id = 0x180007D0;
    rfilter[13].can_mask = CAN_EFF_MASK;
    rfilter[14].can_id = 0x180017D0;
    rfilter[14].can_mask = CAN_EFF_MASK;

    rfilter[15].can_id = 0x180018D0;
    rfilter[15].can_mask = CAN_EFF_MASK;
    rfilter[16].can_id = 0x1803E0EF;
    rfilter[16].can_mask = CAN_EFF_MASK;
    rfilter[17].can_id = 0x18FE04D0;
    rfilter[17].can_mask = CAN_EFF_MASK;
    rfilter[18].can_id = 0x18F00317;
    rfilter[18].can_mask = CAN_EFF_MASK;

    rfilter[19].can_id = 0x18FEAE17;
    rfilter[19].can_mask = CAN_EFF_MASK;
    rfilter[20].can_id = 0x18FEE017;
    rfilter[20].can_mask = CAN_EFF_MASK;
    rfilter[21].can_id = 0x18FE5017;
    rfilter[21].can_mask = CAN_EFF_MASK;
    rfilter[22].can_id = 0x00022321;
    rfilter[22].can_mask = CAN_EFF_MASK;

    rfilter[23].can_id = 0x18FEBF0B;
    rfilter[23].can_mask = CAN_EFF_MASK;
    rfilter[24].can_id = 0x18FEAD0B;
    rfilter[24].can_mask = CAN_EFF_MASK;
    rfilter[25].can_id = 0x08FE6E0B;
    rfilter[25].can_mask = CAN_EFF_MASK;
    rfilter[26].can_id = 0x18F00010;
    rfilter[26].can_mask = CAN_EFF_MASK;
    rfilter[27].can_id = 0x18FEF433;
    rfilter[27].can_mask = CAN_EFF_MASK;
    rfilter[28].can_id = 0x18FF60A2;
    rfilter[28].can_mask = CAN_EFF_MASK;
    rfilter[29].can_id = 0x18FE1264;
    rfilter[29].can_mask = CAN_EFF_MASK;
    rfilter[30].can_id = 0x18F1D0F3;
    rfilter[30].can_mask = CAN_EFF_MASK;
    rfilter[31].can_id = 0x1885D0F3;
    rfilter[31].can_mask = CAN_EFF_MASK;
    rfilter[32].can_id = 0x0DFDFF50;
    rfilter[32].can_mask = CAN_EFF_MASK;
    rfilter[33].can_id = 0x18FF2113;
    rfilter[33].can_mask = CAN_EFF_MASK;
    rfilter[34].can_id = 0x18F00110;
    rfilter[34].can_mask = CAN_EFF_MASK;
    rfilter[35].can_id = 0x18FF2010;
    rfilter[35].can_mask = CAN_EFF_MASK;
    rfilter[36].can_id = 0x18FF2113;
    rfilter[36].can_mask = CAN_EFF_MASK;


    rfilter[37].can_id = 0x181;
    rfilter[37].can_mask = CAN_SFF_MASK;
    rfilter[38].can_id = 0x315;
    rfilter[38].can_mask = CAN_SFF_MASK;
    rfilter[39].can_id = 0x405;
    rfilter[39].can_mask = CAN_SFF_MASK;
    rfilter[40].can_id = 0x406;
    rfilter[40].can_mask = CAN_SFF_MASK;

    setsockopt(s, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter, sizeof(rfilter));

    timeval tv;
    tv.tv_sec = 0;
    tv.tv_usec = 5000;
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    ros::Timer timer = n.createTimer(ros::Duration(0.02), boost::bind(&sendHeartbeat, s));
    ros::Timer timer1 = n.createTimer(ros::Duration(0.02), boost::bind(&sendHeartbeat1, s));
    ros::Timer timer2 = n.createTimer(ros::Duration(0.1), boost::bind(&sendHeartbeat2, s));

    ros::Rate loop_rate(1000);                         // 1000hz,1ms  //设置发布频率
    ROS_INFO("ZL-DQ-KK-118EV-000-CanSensor-0.1.0"); // 20260407
    std::setlocale(LC_ALL, "en_US.UTF-8");             // 显示和打印中文字符

    while (ros::ok()) // //循环发布
    {
        can_live_count = can_live_count + 1;
        if (can_live_count > 15)
        {
            can_live_count = 0;
        }
        can_state.can_live_count = can_live_count;
        // gui模块心跳信号判断
        if ((gui_cur_life_count == gui_last_life_count) || (0 == gui_cur_life_count))
        {
            gui_stop_count++;
            /*连续500个周期，生命信号没有变化，判定节点不在线*/
            if (gui_stop_count > 500)
            {
                gui_stop_count = 500;
                gui_last_life_count = gui_cur_life_count;
                gui_state = 1;
            }
            else
            {
                gui_last_life_count = gui_cur_life_count;
                gui_state = 0;
            }
        }
        else
        {
            gui_stop_count = 0;
            gui_last_life_count = gui_cur_life_count;
            gui_state = 0;
        }
        // 决策模块心跳信号判断
        if ((d_cur_life_count == d_last_life_count) || (0 == d_cur_life_count))
        {
            d_stop_count++;
            if (d_stop_count > 500)
            {
                d_stop_count = 500;
                d_last_life_count = d_cur_life_count;
                d_state = 1;
                can_state.decision_live_state = 1;
            }
            else
            {
                d_last_life_count = d_cur_life_count;
                d_state = 0;
                can_state.decision_live_state = 0;
            }
        }
        else
        {
            d_stop_count = 0;
            d_last_life_count = d_cur_life_count;
            d_state = 0;
            can_state.decision_live_state = 0;
        }
        // 规划模块心跳信号判断
        //  common plan模块心跳失联检测
        static ros::Time last_check = ros::Time::now();
        //if (plan_task_status == 1)
        if (chassis_state.ActualGear != 0)
        {
            if ((ros::Time::now() - last_check).toSec() >= 1) // 每1s 检查一次
            {
                last_check = ros::Time::now();
                if (common_last_stamp.isZero())
                {
                    common_lost = true; // 从未收到
                }
                else
                {
                    double dt = (ros::Time::now() - common_last_stamp).toSec();
                    ROS_INFO("dt1 = %f", dt);
                    common_lost = dt > 1; // 1s 超时
                }

                can_state.plan_live_state = common_lost ? 1 : 0;
            }
        }
        else
        {
            if ((ros::Time::now() - last_check).toSec() >= 15) // 每10s 检查一次
            {
                last_check = ros::Time::now();
                if (common_last_stamp.isZero())
                {
                    common_lost = true; // 从未收到
                }
                else
                {
                    double dt = (ros::Time::now() - common_last_stamp).toSec();
                    ROS_INFO("dt2 = %f", dt);
                    common_lost = dt > 15; // 10s 超时
                }

                can_state.plan_live_state = common_lost ? 1 : 0;
            }
        }

        // 控制模块心跳信号判断
        if ((c_cur_life_count == c_last_life_count) || (0 == c_cur_life_count))
        {
            if ((c_last_life_count != c_cur_life_count))
            {
                c_stop_count = 0;
            }
            c_stop_count++;
            if (c_stop_count > 1000) // 500(7~8s)  1000(15~16s)  2000(30s)
            {
                c_stop_count = 1000;
                c_last_life_count = c_cur_life_count;
                c_state = 1;
                can_state.control_live_state = 1;
            }
            else
            {
                c_last_life_count = c_cur_life_count;
                c_state = 0;
                can_state.control_live_state = 0;
            }
        }
        else
        {
            c_stop_count = 0;
            c_last_life_count = c_cur_life_count;
            c_state = 0;
            can_state.control_live_state = 0;
        }
        // 发布cansensor模块心跳话题及检测到的plan、decision和control心跳异常话题。
        can_state_pub.publish(can_state);
        /*为了测试日志记录，临时仿真用的，后续需要删除*/

        // 读取can0数据
        int nbytes = read(s, &frame, sizeof(frame));
        if (nbytes > 0)
        {
            // 加速度限制,当前档位，当前车速，当前曲率，当前车轮转角
            if (frame.can_id == 0x306)
            {
                chassis_state.Auto_Drive_Ready = frame.data[0] & 0x01;
                chassis_state.ADCU_Drive_Mode = (frame.data[0] & 0x0E) >> 1;
                chassis_state.park_status = (frame.data[0] & 0x30) >> 4;
                chassis_state.ADCU_KeyOnSta = (frame.data[0] & 0x40) >> 6;
                chassis_state.ADCU_EmergStopSwSta = (frame.data[0] & 0x80) >> 7;
                chassis_state.ADCU_BrkPedPos = frame.data[1] * 0.4;
                chassis_state.ActualCurverature = (frame.data[2] + frame.data[3] * 256) * 0.25 - 8032;
                chassis_state.EHPS_Operation_State = frame.data[4];
                chassis_state.ADCU_CurrPwr = (frame.data[5] + (frame.data[6] & 0x0F) * 256) - 2000;
                chassis_state.live_count = (frame.data[7] & 0xF0) >> 4;
            }
            // 驾驶模式,卸货状态,驻车状态,取力状态,车斗状态,基础制动（刹车）,生命信号
            if (frame.can_id == 0x316)
            {
                chassis_state.ADCU_OutShaftTq = (frame.data[0] + frame.data[1] * 256) - 25000;
                chassis_state.ADCU_OutShiftSpd = (frame.data[2] + frame.data[3] * 256) * 0.125;
                chassis_state.ActualSpeed = (frame.data[4] + frame.data[5] * 256) * 0.01;
                chassis_state.ADCU_ActAccPedPos = frame.data[6] * 0.4;
                chassis_state.ActualGear = frame.data[7] & 0x03;
            }
            if (frame.can_id == 0x326)
            {
                chassis_state.ADCU_THCU_CurrentGear = frame.data[0] - 125;
                chassis_state.ADCU_SCU_ReqGear = frame.data[1];
                chassis_state.ADCU_AMTSpd = (frame.data[2] + frame.data[3] * 256) - 30000;
                chassis_state.ADCU_AMTActTq = (frame.data[4] + frame.data[5] * 256) - 30000;
            }
            if (frame.can_id == 0x336)
            {
                chassis_state.wagon_status = frame.data[0] & 0x07;
                chassis_state.ADCU_WagonBoxPos = (frame.data[0] & 0x18) >> 3;//20251225
                chassis_state.ADCU_AxleDiffValveSw = (frame.data[0] & 0x20) >> 5;
                chassis_state.ADCU_EBS_ABS_Actv = (frame.data[0] & 0xC0) >> 6;
                chassis_state.foundation_brake = frame.data[1] & 0x03;
                chassis_state.ADCU_EBS_XBRSystemSta = (frame.data[1] & 0x0C) >> 2;
                chassis_state.ADCU_EBS_XBRActiveCtrlMode = (frame.data[1] & 0xF0) >> 4;
                chassis_state.EPB_System_State = frame.data[2] & 0x03;
                chassis_state.ADCU_EPB_ParkBtSwSta = (frame.data[2] & 0x04) >> 2;
                chassis_state.ADCU_EPB_RelsBtSwSta = (frame.data[2] & 0x08) >> 3;
                chassis_state.ADCU_SteerOilPress_Mpa = (((frame.data[2] & 0xF0) >> 4) + frame.data[3] * 16) * 0.01; // ///////////////
                chassis_state.ADCU_OilTemp_deg = frame.data[4] - 40;
                chassis_state.ADCU_FaultLvl_EBS = frame.data[5] & 0x03;
                chassis_state.ADCU_FaultLvl_EPB = (frame.data[5] & 0x0C) >> 2;
                chassis_state.ADCU_FaultLvl_EHI = (frame.data[5] & 0x30) >> 4;
                chassis_state.ADCU_FaultLvl_Rtd = (frame.data[5] & 0xC0) >> 6;
                chassis_state.ADCU_FaultCode = frame.data[6];
                chassis_state.ADCU_FaultLvl = frame.data[7] & 0x03;
                chassis_state.ADCU_Z_OilTankSta = (frame.data[7] & 0x0C) >> 2;
                chassis_state.ADCU_Z_Rtd_WorkCondition = (frame.data[7] & 0x10) >> 4;
                chassis_state.ADCU_EmergencySteeringSta = (frame.data[7] & 0x20) >> 5;
            }
            if (frame.can_id == 0x346)
            {
                chassis_state.ADCU_LowBatVolt = frame.data[0] * 0.2;
                chassis_state.ADCU_WireSysFaultDevice = frame.data[1];
                chassis_state.ADCU_WireSysFaultCode = frame.data[2];
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18FA0FE0))
            {
                chassis_state.ADCU_HwVerNum = frame.data[0] & 0x3F;
                chassis_state.ADCU_MajVerNum = ((frame.data[0] & 0xC0) >> 6) + (frame.data[1] & 0x0F) * 4; // /////
                chassis_state.ADCU_MinVerNum = ((frame.data[1] & 0xF0) >> 4) + (frame.data[2] & 0x03) * 16;
                chassis_state.ADCU_ReVerNum = (frame.data[2] & 0xFC) >> 2;
                chassis_state.ADCU_DevelopStageNum = frame.data[3] & 0x03;
                chassis_state.ADCU_VerIteraNum = ((frame.data[3] & 0xF8) >> 3) + (frame.data[4]) * 32;
                chassis_state.ADCU_YearNum = frame.data[5] & 0x3F;
                chassis_state.ADCU_MonthNum = ((frame.data[5] & 0xC0) >> 6) + (frame.data[6] & 0x03) * 4;
                chassis_state.ADCU_DayNum = (frame.data[6] & 0xFC) >> 2;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18FA11E0))
            {
                chassis_state.ADCU_AutoDrvNotRdyReason = frame.data[0];
                chassis_state.ADCU_AutoDrvExistReason = frame.data[1];
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x0C01E0EF))
            {
                chassis_state.THCU_SysAvaiDrvTq = (frame.data[0] + frame.data[1] * 256);
                chassis_state.THCU_SysAvaiBrkTq = (frame.data[2] + frame.data[3] * 256);
                chassis_state.ADCU_AccPedPos = frame.data[4] * 0.4;
                chassis_state.THCU_VehReadySta = frame.data[5] & 0x03;
                chassis_state.THCU_VehFaultSta = (frame.data[5] & 0x0C) >> 2;
                chassis_state.THCU_WireCtrlGearMode = frame.data[6] & 0x03;
                chassis_state.THCU_WireCtrlDrvMode = (frame.data[6] & 0x0C) >> 2;
                chassis_state.THCU_WireCtrlBrkMode = (frame.data[6] & 0x30) >> 4;
                chassis_state.THCU_VehMode = (frame.data[6] & 0xC0) >> 6;
                chassis_state.THCU_LiveCnt = (frame.data[7] & 0xF0) >> 4;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x0C02E0EF))
            {
                chassis_state.THCU_IM_MotSpd = (frame.data[0] + frame.data[1] * 256) - 30000;
                chassis_state.THCU_TM_MotSpd = (frame.data[2] + frame.data[3] * 256) - 30000;
                chassis_state.THCU_IM_MotTq = (frame.data[4] + frame.data[5] * 256) - 30000;
                chassis_state.THCU_TM_MotTq = (frame.data[6] + frame.data[7] * 256) - 30000;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18FE09D0))
            {
                chassis_state.VCU_MCU1_MotTrq = (frame.data[0] + frame.data[1] * 256) - 30000;
                chassis_state.VCU_MCU1_MotSpd = (frame.data[2] + frame.data[3] * 256) - 12000;
                chassis_state.VCU_MCU2_MotTrq = (frame.data[4] + frame.data[5] * 256) - 30000;
                chassis_state.VCU_MCU2_MotSpd = (frame.data[6] + frame.data[7] * 256) - 30000;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18FE0CD0))
            {
                chassis_state.VCU_MCU1_MCUTemp = frame.data[0] - 40;
                chassis_state.VCU_MCU1_MotTemp = frame.data[1] - 40;
                chassis_state.VCU_MCU2_MCUTemp = frame.data[2] - 40;
                chassis_state.VCU_MCU2_MotTemp = frame.data[3] - 40;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x180005D0))
            {
                chassis_state.BMS_LowInsRes = frame.data[0] & 0x03;
                chassis_state.BMS_ChrgMode1 = (frame.data[0] & 0x0C) >> 2;
                chassis_state.BMS_ChrgMode2 = (frame.data[0] & 0x30) >> 4;
                chassis_state.BMS_DCGunConectSta1 = (frame.data[0] & 0x40) >> 6;
                chassis_state.BMS_DCGunConectSta2 = (frame.data[0] & 0x80) >> 7;
                chassis_state.BMS_LowSOC = frame.data[1] & 0x03;
                chassis_state.BMS_PackFireWarn = (frame.data[1] & 0x04) >> 2;
                chassis_state.BMS_OverTemp = (frame.data[1] & 0x18) >> 3;
                chassis_state.BMS_PackInsideVolt = (frame.data[2] + frame.data[3] * 256) * 0.1;
                chassis_state.Total_current_of_battery_pack1 = (frame.data[4] + frame.data[5] * 256) * 0.1 - 3200;
                chassis_state.Total_current_of_battery_pack2 = (frame.data[6] + frame.data[7] * 256) * 0.1 - 3200;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x180006D0))
            {
                chassis_state.BMS_AvgTemp1 = frame.data[0] - 50;
                chassis_state.BMS_AvgTemp2 = frame.data[1] - 50;
                chassis_state.BMS_MaxTemp1 = frame.data[2] - 50;
                chassis_state.BMS_MinTemp1 = frame.data[3] - 50;
                chassis_state.BMS_MaxTemp2 = frame.data[4] - 50;
                chassis_state.BMS_MinTemp2 = frame.data[5] - 50;
                chassis_state.BMS1_SOC = frame.data[6]*0.4;
                chassis_state.BMS2_SOC = frame.data[7]*0.4;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x180007D0))
            {
                chassis_state.BMS_PsvInsRes1 =  (frame.data[0] + frame.data[1] * 256);
                chassis_state.BMS_NegInsRes1 =  (frame.data[2] + frame.data[3] * 256);
                chassis_state.BMS_PsvInsRes2 =  (frame.data[4] + frame.data[5] * 256);
                chassis_state.BMS_NegInsRes2 =  (frame.data[6] + frame.data[7] * 256);
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x180017D0))
            {
                chassis_state.B2V_AvailInpulseDischrgCurr = (frame.data[0] + frame.data[1] * 256)*0.1;
                chassis_state.B2V_AvailInpulseChrgCurr = (frame.data[2] + frame.data[3] * 256)*0.1;
                chassis_state.B2V_AvailFollowChrgCurr =(frame.data[4] + frame.data[5] * 256)*0.1;
                chassis_state.B2V_AvailFollowDishrgCurr =(frame.data[6] + frame.data[7] * 256)*0.1;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x180018D0))
            {
                chassis_state.BMS_MainPos1Rlysta = frame.data[0] - 50;
                chassis_state.BMS_MainPos2Rlysta = frame.data[1] - 50;
                chassis_state.BMS_MainNeg1Rlysta = frame.data[2] - 50;
                chassis_state.BMS_MainNeg2Rlysta = frame.data[3] - 50;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x1803E0EF))
            {
                chassis_state.THCU_PTOSwSta = (frame.data[0] & 0x0C) >> 2;
                chassis_state.THCU_PTOReq = (frame.data[0] & 0x30) >> 4;
                chassis_state.THCU_PTOSta = (frame.data[0] & 0xC0) >> 6;
                chassis_state.THCU_FaultLvl_BMS = frame.data[1] & 0x03;
                chassis_state.THCU_FaultLvl_IMMot = (frame.data[1] & 0x0C) >> 2;
                chassis_state.THCU_FaultLvl_TMMot = (frame.data[1] & 0x30) >> 4;
                chassis_state.THCU_FaultLvl_TCU = (frame.data[1] & 0xC0) >> 6;
                chassis_state.THCU_FaultLvl_HCU = frame.data[2] & 0x03;
                chassis_state.THCU_FaultLvl_CCU = (frame.data[2] & 0x0C) >> 2;
                chassis_state.THCU_FaultLvl_Eng = (frame.data[2] & 0x30) >> 4;
                chassis_state.THCU_VehSpd = (frame.data[4] + frame.data[5] * 256) * 0.01;
                chassis_state.THCU_VehFaultCode = (frame.data[6] + frame.data[7] * 256);

                //std::printf("0x%02X\n", static_cast<unsigned char>(frame.data[2]));
                //ROS_INFO("THCU_FaultLvl_CCU = %d",chassis_state.THCU_FaultLvl_CCU);
            }

            if (frame.can_id == (CAN_EFF_FLAG | 0x18FE04D0))
            {
                chassis_state.VCU_PwrLmt = (frame.data[0] + (frame.data[1] & 0x0F)*256) - 2000;
                chassis_state.VCU_CurrPwr = (frame.data[2]*16 + ((frame.data[1] & 0xF0) >> 4)) - 2000;
                chassis_state.VCU_AvgEleConsp = frame.data[3]*0.1 - 10;
                chassis_state.VCU_DrvRange = (frame.data[4] + frame.data[5] * 256) * 0.1;
                chassis_state.VCU_RtdOilTemp = frame.data[6] - 40;
                chassis_state.VCU_RtdWaterTemp = frame.data[7] - 40;
            }

            if (frame.can_id == (CAN_EFF_FLAG | 0x18F00317))
            {
                chassis_state.IC_BatSOC = frame.data[0];
                chassis_state.IC_FuelLevel = frame.data[1];
                chassis_state.IC_VehSpd = (frame.data[2] + (frame.data[3] & 0x0F) * 256) * 0.05; //  ////////
                chassis_state.IC_BrkPressLowWarn = (frame.data[3] & 0x10) >> 4;
                chassis_state.IC_UpGradeCmd = (frame.data[3] & 0xC0) >> 6;
                chassis_state.IC_EngOilPress = frame.data[4] * 4;
                chassis_state.IC_EngWaterTemp = frame.data[5] - 40;
                chassis_state.IC_BatTemp = frame.data[6] - 40;
                chassis_state.IC_FuelLevel_Aux = frame.data[7];
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18FEAE17))
            {
                chassis_state.IC_FrontPress = frame.data[2] * 8;
                chassis_state.IC_RearPress = frame.data[3] * 8;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18FEE017))
            {
                chassis_state.IC_TripDistance = (frame.data[0] + frame.data[1] * 256 + frame.data[2] * 256 * 256 + frame.data[3] * 256 * 256 * 256) * 0.125;
                chassis_state.IC_TotalDistance = (frame.data[4] + frame.data[5] * 256 + frame.data[6] * 256 * 256 + frame.data[7] * 256 * 256 * 256) * 0.125;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18FE5017))
            {
                chassis_state.IC_TotalHours = (frame.data[0] + frame.data[1] * 256 + frame.data[2] * 256 * 256 + frame.data[3] * 256 * 256 * 256) * 0.05;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x00022321))
            {
                chassis_state.ADCU_HighBeamSta = frame.data[0] & 0x01;
                chassis_state.ADCU_LowBeamSta = (frame.data[0] & 0x02) >> 1;
                chassis_state.LCC_PositionLampSta = (frame.data[0] & 0x04) >> 1;
                chassis_state.ADCU_FogLampSta = (frame.data[0] & 0x08) >> 3;
                chassis_state.ADCU_BlindLampSta = (frame.data[0] & 0x10) >> 4;
                chassis_state.ADCU_FrontWorkLampSta = (frame.data[0] & 0x20) >> 5;
                chassis_state.LCC_HornAirSta = (frame.data[0] & 0x40) >> 6;
                chassis_state.LCC_LeftTurnSta = (frame.data[1] & 0x01);
                chassis_state.LCC_RightTurnSta = (frame.data[1] & 0x02) >> 1;
                chassis_state.LCC_BrkLampSta = (frame.data[1] & 0x04) >> 2;
                chassis_state.LCC_PlatWorkLampSta = (frame.data[1] & 0x08) >> 3;
                chassis_state.LCC_BackupLampSta = (frame.data[1] & 0x10) >> 4;
                chassis_state.LCC_WagonBoxUpWorkSta = (frame.data[1] & 0x20) >> 5;
                chassis_state.LCC_WagonBoxDownWorkSta = (frame.data[1] & 0x40) >> 6;
                chassis_state.LCC_RotWarnLampSta = (frame.data[1] & 0x80) >> 7;
                chassis_state.LCC_AxleDiffValveSta = frame.data[2] & 0x01;
                chassis_state.LCC_HornElcSta = (frame.data[2] & 0x04) >> 2;
                chassis_state.LCC_PTOValveSta = (frame.data[2] & 0x08) >> 3;
                chassis_state.LCC_EACWorkSta = (frame.data[2] & 0xF0) >> 4;
                chassis_state.LCC_RedunBrkSta = frame.data[3] & 0x03;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18FEBF0B))
            {
                chassis_state.EBS_FrontAxle_AvgSpd = (frame.data[0] + frame.data[1] * 256) * 0.0039062;
                chassis_state.EBS_FrontAxleLeft_RelSpd = frame.data[2] * 0.0625 - 7.8125;
                chassis_state.EBS_FrontAxleRight_RelSpd = frame.data[3] * 0.0625 - 7.8125;
                chassis_state.EBS_RearAxle1Left_RelSpd = frame.data[4] * 0.0625 - 7.8125;
                chassis_state.EBS_RearAxle1Right_RelSpd = frame.data[5] * 0.0625 - 7.8125;
                chassis_state.EBS_RearAxle2Left_RelSpd = frame.data[6] * 0.0625 - 7.8125;
                chassis_state.EBS_RearAxle2Right_RelSpd = frame.data[7] * 0.0625 - 7.8125;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18FEAD0B))
            {
                chassis_state.EBS_FrontAxleLeft_BrkPress = frame.data[0] * 5;
                chassis_state.EBS_FrontAxleRight_BrkPress = frame.data[1] * 5;
                chassis_state.EBS_RearAxle1Left_BrkPress = frame.data[2] * 5;
                chassis_state.EBS_RearAxle1Right_BrkPress = frame.data[3] * 5;
                chassis_state.EBS_RearAxle2Left_BrkPress = frame.data[4] * 5;
                chassis_state.EBS_RearAxle2Right_BrkPress = frame.data[5] * 5;
                chassis_state.EBS_RearAxle3Left_BrkPress = frame.data[6] * 5;
                chassis_state.EBS_RearAxle3Right_BrkPress = frame.data[7] * 5;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x08FE6E0B))
            {
                chassis_state.EBS_FrontLeftWheelSpeed = (frame.data[0] + frame.data[1]*256) * 0.00390625;
                chassis_state.EBS_FrontRightWheelSpeed = (frame.data[2] + frame.data[3]*256) * 0.00390625;
                chassis_state.EBS_RearLeftWheelSpeed = (frame.data[4] + frame.data[5]*256) * 0.00390625;
                chassis_state.EBS_RearRightWheelSpeed = (frame.data[6] + frame.data[7]*256) * 0.00390625;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18F00010))
            {
//                chassis_state.Rtd_TqMode = frame.data[0] & 0x0F;
//                chassis_state.Rtd_BrkAssistSwEna = (frame.data[0] & 0x30) >> 4;
//                chassis_state.Rtd_ShiftAssistSwEna = (frame.data[0] & 0xC0) >> 6;
//                chassis_state.ADCU_RtdActTqPct = frame.data[1] - 125;
//                chassis_state.ADCU_RtdTgtTqPct = frame.data[2] - 125;
//                chassis_state.Rtd_EngCoolantloadIncrease = frame.data[3] & 0x03;
//                chassis_state.Rtd_ReqBrkLight = (frame.data[3] & 0x0C) >> 2;
//                chassis_state.Rtd_RoadSpeedLimitSw = (frame.data[3] & 0x30) >> 4;
//                chassis_state.Rtd_RoadSpeedExceededSta = (frame.data[3] & 0xC0) >> 6;
//                chassis_state.Rtd_SourceAddressCtrl = frame.data[4];
//                chassis_state.Rtd_DrverDemandTqPct = frame.data[5] - 125;
//                chassis_state.Rtd_SelectionTqPct = frame.data[6] * 0.4;
//                chassis_state.Rtd_MaxAvaiTqPct = frame.data[7] - 125;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18FEF433))
            {
                chassis_state.TPMS_TireLocation = frame.data[0];
                chassis_state.TPMS_TirePress = frame.data[1] * 8;
                chassis_state.TPMS_TireTemp = (frame.data[2] + frame.data[3] * 256) * 0.03125 - 273;
                chassis_state.TPMS_TireSensorVoltFault = (frame.data[4] & 0x0C) >> 2;
                chassis_state.TPMS_TireSta = (frame.data[4] & 0x30) >> 4;
                if (chassis_state.TPMS_TireSensorVoltFault == 2){
                    std::printf("0x%02X\n", static_cast<unsigned char>(frame.data[4]));
                    ROS_INFO("TPMS_TireSensorVoltFault = %d",chassis_state.TPMS_TireSensorVoltFault);
                }
                chassis_state.TPMS_TireSensorSta = (frame.data[4] & 0xC0) >> 6;
                chassis_state.TPMS_TireAirLeakageRate = (frame.data[5] + frame.data[6] * 256) * 0.1;
                chassis_state.TPMS_TirePressWarn = frame.data[7] & 0x07;
                chassis_state.TPMS_TireTempWarn = (frame.data[7] & 0x38) >> 3;
                chassis_state.TPMS_TireProofSta = (frame.data[7] & 0xC0) >> 6;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18FF60A2))
            {
                chassis_state.ACC_ZeroCorSta = frame.data[0] & 0x03;
                chassis_state.ACC_TurnFlag = (frame.data[0] & 0xC0) >> 6;
                chassis_state.ACC_AccsrAxisX = (frame.data[1] + frame.data[2] * 256) * 0.0025 - 25;
                chassis_state.ACC_AccsrAxisZ = (frame.data[3] + frame.data[4] * 256) * 0.0025 - 25;
                chassis_state.ACC_AccsrAxisY = (frame.data[5] + frame.data[6] * 256) * 0.0025 - 25;
                chassis_state.ACC_Error = frame.data[7];
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18FE1264))
            {
                chassis_state.EPB_ParkBrkSta = frame.data[0] & 0x03;
                chassis_state.EPB_AHBrkStatus = (frame.data[0] & 0x0C) >> 2;
                chassis_state.EPB_AHParkActive = (frame.data[0] & 0x30) >> 4;
                chassis_state.EPB_WorkMode = (frame.data[0] & 0xC0) >> 6;
                chassis_state.EPB_ErrCode = frame.data[1];
                chassis_state.EPB_ChildLockActive = frame.data[2] & 0x03;
                chassis_state.EPB_LowPressUnparkLmt = (frame.data[2] & 0x0C) >> 2;
                chassis_state.EPB_ResponsePriority = (frame.data[2] & 0xC0) >> 6;
                chassis_state.EPB_IdepedtBraOly = frame.data[3] & 0x03;
                chassis_state.EPB_PrakBraForcTest = (frame.data[3] & 0x0C) >> 2;
                chassis_state.EPB_DriveHillStatus = (frame.data[3] & 0x30) >> 4;
                chassis_state.EPB_BrkSwitch = (frame.data[3] & 0xC0) >> 6;
                chassis_state.EPB_ParkBtSwitch = frame.data[4] & 0x03;
                chassis_state.EPB_RelsBtSwitch = (frame.data[4] & 0x0C) >> 2;
                chassis_state.EPB_AHBtSwitch = (frame.data[4] & 0x30) >> 4;
                chassis_state.EPB_IdepedtBtSwitch = (frame.data[4] & 0xC0) >> 6;
                chassis_state.EPB_ForcTestBtSwitch = frame.data[5] & 0x03;
                chassis_state.EPB_DriverlessSysSta = (frame.data[5] & 0x0C) >> 2;
                chassis_state.EPB_WarningStatus = (frame.data[5] & 0x30) >> 4;
                chassis_state.EPB_ParkBrkPress = frame.data[6];
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18F1D0F3))
            {
                chassis_state.BMS_TotChrgEngy = (frame.data[0] + frame.data[1] * 256 + frame.data[2] * 256 * 256)*0.1;
                chassis_state.BMS_TotDchrgEngy = (frame.data[3] + frame.data[4] * 256 + frame.data[5] * 256 * 256)*0.1;
                chassis_state.BMS_SnglChrgEngy = (frame.data[6] + frame.data[7] * 256) * 0.1;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x1885D0F3))
            {
                chassis_state.BMS_MaxUcell = (frame.data[0] + frame.data[1] * 256)*0.001;
                chassis_state.BMS_MaxUcellCSCNo = frame.data[2];
                chassis_state.BMS_MaxUcellPos = frame.data[3];
                chassis_state.BMS_AvgUcell = (frame.data[4] + frame.data[5] * 256)*0.001;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x0DFDFF50))
            {
                chassis_state.BCM_Oilpressure = frame.data[0] + frame.data[1] * 256;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18FF2113))
            {
                chassis_state.EHI_ReqSpoolPos = frame.data[0] + frame.data[1] * 256;
                chassis_state.EHI_ActSpoolPos = frame.data[2] + frame.data[3] * 256;
                chassis_state.EHI_WheelAngle1Volt = frame.data[4] + frame.data[5] * 256;
                chassis_state.EHI_WheelAngle2Volt = frame.data[6] + frame.data[7] * 256;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18F00110))
            {
                chassis_state.Rtd_CtrlSta = frame.data[0] & 0x0F;
                chassis_state.Rtd_ActTq = frame.data[1] - 125;
                chassis_state.Rtd_DrvReqTq = frame.data[6] * 0.4;
                chassis_state.Rtd_MaxAvaiTq = frame.data[7] - 125;
            }
            if (frame.can_id == (CAN_EFF_FLAG | 0x18FF2010))
            {
                chassis_state.Rtd_HighTempSta = frame.data[0] & 0x03;
            }

            if (frame.can_id == (CAN_EFF_FLAG | 0x18FF2113))
            {
//                chassis_state.EHI_ReqSpoolPos = frame.data[0] + frame.data[1] * 256;
//                chassis_state.EHI_ActSpoolPos = frame.data[2] + frame.data[3] * 256;
//                chassis_state.EHI_WheelAngle1Volt = frame.data[4] + frame.data[5] * 256;
//                chassis_state.EHI_WheelAngle2Volt = frame.data[6] + frame.data[7] * 256;
            }
            if (frame.can_id == 0x181)
            {
                chassis_state.WS_TotalWeight = (frame.data[0] + frame.data[1] * 256) * 0.01;//货物、货箱总重量
            }
            if (frame.can_id == 0x315)
            {
                chassis_state.remote_cabine_feedback = frame.data[0] & 0x01;//远程座舱模式反馈
                chassis_state.vehicle_in_press_button_feedback = (frame.data[0] & 0x02) >> 1;
                chassis_state.vehicle_out_press_button_feedback = (frame.data[0] & 0x04) >> 2;
                chassis_state.unmanned_mode_command_response = (frame.data[0] & 0x08) >> 3;
                chassis_state.vehicle_out_keyOn_electric_state = (frame.data[0] & 0x10) >> 4;
                chassis_state.vehicle_out_electric_output_feedback = (frame.data[0] & 0x20) >> 5;
                chassis_state.red_mode_light_state = (frame.data[0] & 0x40) >> 6;
                chassis_state.green_mode_light_state = (frame.data[0] & 0x80) >> 7;
                chassis_state.yellow_mode_light_state = frame.data[1] & 0x01;
            }

            if (frame.can_id == 0x405)
            {
                gateway_state.GW_Rssi = (int16_t)(frame.data[0] + frame.data[1] * 256) * 0.01;
                gateway_state.GW_Rsrp = (int16_t)(frame.data[2] + frame.data[3] * 256) * 0.01;
                gateway_state.GW_Rsrq = (int16_t)(frame.data[4] + frame.data[5] * 256) * 0.01;
                gateway_state.GW_Sinr = (int16_t)(frame.data[6] + frame.data[7] * 256) * 0.01;
            }
            if (frame.can_id == 0x406)
            {
                gateway_state.Error_Data = (int16_t)(frame.data[0] & 0x0F);
            }
            chassis_state.header.frame_id = "map";
            chassis_state.header.stamp = ros::Time::now();
            chassis_state_pub.publish(chassis_state); // 发布底盘状态话题
            // fault_code_publisher.publish(fault_code);         //发布故障码话题
            gateway_state_pub.publish(gateway_state); // 发布814网关信号话题
            // log_.msg2log(chassis_state);
            // log_.run_rm();
        }
        //        log_.msg2log(chassis_state);
        //        log_.run_rm();

        ros::spinOnce();   //  //消息回调处理函数,调用后还可以继续执行下面的程序.
        loop_rate.sleep(); //  //休眠
    }
    ros::waitForShutdown();
    // close(s);
    return 0;
}
