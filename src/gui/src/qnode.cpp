/**
 * @file /src/qnode.cpp
 *
 * @brief Ros communication central!
 *
 * @date February 2011
 **/

/*****************************************************************************
** Includes
*****************************************************************************/

#include <ros/ros.h>
#include <ros/network.h>
#include <string>
#include <std_msgs/String.h>
#include <std_msgs/Int8.h>
#include <sstream>
#include "../include/gui/qnode.hpp"
#include "QDebug"
#include <fstream>
#include "sensor_msgs/image_encodings.h"
#include<sstream>

/*****************************************************************************
** Namespaces
*****************************************************************************/

namespace gui {

/*****************************************************************************
** Implementation
*****************************************************************************/

QNode::QNode(int argc, char** argv ) :
	init_argc(argc),
    init_argv(argv),
    last_autodrvnotRdyReason_(0xFFFFFFFF),   // 保证首次必定不同
    last_autoDrvExistReason_(0xFFFFFFFF),
    last_fullStateCode_(0xFFFFFFFF)          // 保证首次必定显示
    {
        // 读取topic的设置
        QSettings topic_setting("topic_setting","gui");
        //joint_state_topic = topic_setting.value("joint_state","amcl_pose").toString();
}

QNode::~QNode() {
    if(ros::isStarted()) {
      ros::shutdown(); // explicitly needed since we use ros::start();
      ros::waitForShutdown();
    }
	wait();
}

bool QNode::init() {
	ros::init(init_argc,init_argv,"gui");
	if ( ! ros::master::check() ) {
		return false;
	}
	ros::start(); // explicitly needed since our nodehandle is going out of scope.
	ros::NodeHandle n;
	// Add your ros communications here.
    last_operate_state_.clear();
    //实例化订阅者
	start();
	return true;
}

bool QNode::init(const std::string &master_url, const std::string &host_url) {
	std::map<std::string,std::string> remappings;
	remappings["__master"] = master_url;
	remappings["__hostname"] = host_url;
	ros::init(remappings,"gui");
	if ( ! ros::master::check() ) {
		return false;
	}
    ros::start(); // explicitly needed since our nodehandle is going out of s ROS_INFcope.
	ros::NodeHandle n;


	// Add your ros communications here.
    //image_transport::ImageTransport it(n);

    //qRegisterMetaType<decision::msg_Decision2UI>("msg_Decision2UI");
    //调度任务
    brain_task_sub = n.subscribe("brain_task",1,&QNode::braintaskCallback, this);
    brain_command_sub = n.subscribe("brain_command",1,&QNode::braincommandCallback, this);

    //实例化订阅者
    //MPC控制信息话题订阅
    MPC_control_sub = n.subscribe("mpc_control",100,&QNode::MPCDataCallBack, this);
    //can话题订阅
    can_state_sub1 = n.subscribe("chassis_state",100,&QNode::canCallback1, this);
    can_state_sub2 = n.subscribe("chassis_state",100,&QNode::canCallback2, this);
    //can_state_sub3 = n.subscribe("perception_state",100,&QNode::canCallback3, this);
    //can_state_sub4 = n.subscribe("chassis_state",100,&QNode::canCallback4, this);
//    //GPS话题订阅
    gps_state_sub = n.subscribe("gps_data",100,&QNode::gpsCallback, this);
    perception_data_sub = n.subscribe("/des_status_info",100,&QNode::perceptionCallback, this);

//    //驾驶模式及操作状态订阅

    state_operate_sub = n.subscribe("msg_decision2UI",100,&QNode::operate_state_Callback, this);
    //故障状态显示0
    fault_state_sub = n.subscribe("msg_decision2UI",100,&QNode::fault_state_Callback, this);
    //故障状态显示1
    //fault_state_sub1 = n.subscribe("msg_decision2UI",100,&QNode::fault_state_Callback1, this);
    //故障状态显示2
    //fault_state_sub2 = n.subscribe("msg_decision2UI",100,&QNode::fault_state_Callback2, this);
    //故障状态显示3
    //fault_state_sub3 = n.subscribe("msg_decision2UI",100,&QNode::fault_state_Callback3, this);
    //决策节点失联状态显示
    //decision_node_loss_sub = n.subscribe("can_state",100,&QNode::decision_loss_state_Callback, this);
    //决策状态显示
    decision_state_sub = n.subscribe("truck_state",100,&QNode::decision_state_Callback, this);
    //决策故障码显示
    batch_fault_sub = n.subscribe("fault_upload_topic",100,&QNode::faultcodeCallback, this);
    //规划模式状态显示
    //plan_mode_state_sub = n.subscribe("msg_decision2UI",100,&QNode::plan_mode_state_Callback, this);
    //驾驶模式状态显示
    //drive_mode_state_sub = n.subscribe("msg_decision2UI",100,&QNode::drive_mode_state_Callback, this);
    //采集路点执行状态
    //collect_traj_state_sub = n.subscribe("msg_decision2UI",100,&QNode::collect_traj_state_Callback, this);
    //跟踪轨迹执行状态
    //trace_traj_state_sub = n.subscribe("msg_decision2UI",100,&QNode::trace_traj_state_Callback, this);
    //显示横向误差
    plan_info_sub = n.subscribe("plan_info_des",100,&QNode::plan_info_Callback, this);
    //毫米波雷达状态显示
    // radar_info_sub = n.subscribe("radars_connect_status",100,&QNode::radar_info_Callback, this);
    //    //传输视频图像   订阅相机消息
    //image_sub = it.subscribe("/image",100,&QNode::Callback_img, this);
    path_pub = n.advertise<nav_msgs::Path>("/planTrack",1, true);

    //操作模式、采路点、感知开关等话题发布
    operate_mode_pub = n.advertise<decision::msg_UI2Decision>("msg_UI2decision",1000);
    //建图开关、tif转换、tif上传等话题发布
    mapping_status_pub = n.advertise<obstacle_msg::mapping_status>("mapping_status",1000);
    //gui生命信号话题发布
    live_count_pub = n.advertise<cansensor::live_state>("gui_live_count",1000);
    //chatter_publisher = n.advertise<std_msgs::String>("chatter1", 1000);
    //plan_waypoint_pub = n.advertise<decision::msg_UI2Decision>("msg_UI2decision", 1000);
    brain_command_pub = n.advertise<mqtt::BrainCommand>("brain_command",1);

	start();
	return true;
}

void QNode::run() {
  ros::Rate loop_rate(1);
    int count = 0;
    int live_count = 0;
	while ( ros::ok() ) {
		ros::spinOnce();
		loop_rate.sleep();
		++count;
        live_count = live_count + 1;
        if(live_count > 15){
            live_count = 0;
        }
        //printf("count=%d/n",live_count);
        live_state_gui.gui_live_count = live_count;
        live_count_pub.publish(live_state_gui);
	}
    //std::cout << "Ros shutdown, proceeding to close the gui." << std::endl;
	Q_EMIT rosShutdown(); // used to signal the gui for a shutdown (useful to roslaunch)
}


void QNode::log( const LogLevel &level, const std::string &msg) {
    logging_model.insertRows(logging_model.rowCount(),1);
    std::stringstream logging_model_msg;

    // 获取当前时间点
    auto now = std::chrono::system_clock::now();
    // 将时间点转换为时间_t
    std::time_t now_c = std::chrono::system_clock::to_time_t(now);
    // 使用 ostringstream 格式化时间并转换为 string
    //创建一个输出字符串流对象
    std::ostringstream oss;
    //将格式化时间插入到 ostringstream 中
    oss << std::put_time(std::localtime(&now_c), "%Y-%m-%d %H:%M:%S");
    //将 ostringstream 内容转换为 std::string
    std::string time_str = oss.str();

    switch ( level ) {
        case(Debug) : {
                logging_model_msg << "[DEBUG] [" << ros::Time::now() << "]: " << msg;
                break;
        }
        case(Info1) : {
                logging_model_msg << time_str.c_str() << "\n";
                logging_model_msg << "[任务ID]: " << msg;   //[" << time_str.c_str() << "]
                break;
        }
        case(Info2) : {
                logging_model_msg << "[消息ID]: " << msg;
                break;
        }
        case(Info3) : {
                logging_model_msg << "[是否重载]: 空载";
                break;
        }
        case(Info4) : {
                logging_model_msg << "[是否重载]: 重载";
                break;
        }
        case(Info5) : {
                logging_model_msg << "[子任务数量]: " << msg;
                break;
        }
        case(Info6) : {
                logging_model_msg << "[子任务信息][子任务ID]: " << msg;
                break;
        }
        case(Info7) : {
                logging_model_msg << "[子任务信息][子任务类型]:泊车规划 " << msg;
                break;
        }
        case(Info8) : {
                logging_model_msg << "[子任务信息][子任务类型]:行车规划 " << msg;
                break;
        }
        case(Info9) : {
                logging_model_msg << "[子任务信息][子任务类型]:轨迹文件 " << msg;
                break;
        }
        case(Info10) : {
                logging_model_msg << "[子任务信息][子任务类型]:卸斗 " << msg;
                break;
        }
        case(Info11) : {
                logging_model_msg << "[子任务信息][区域编号]: " << msg;
                break;
        }
        case(Info12) : {
                logging_model_msg << "[子任务信息][区域限速]: " << msg;
                break;
        }
        case(Info13) : {
                logging_model_msg << "[子任务信息][目标点X坐标]: " << msg;
                break;
        }
        case(Info14) : {
                logging_model_msg << "[子任务信息][目标点Y坐标]: " << msg;
                break;
        }
        case(Info15) : {
                logging_model_msg << "[子任务信息][目标点航向]: " << msg;
                break;
        }
        case(Info16) : {
                logging_model_msg << "[子任务信息][目标点类型]:装载排队 " ;
                break;
        }
        case(Info17) : {
                logging_model_msg << "[子任务信息][目标点类型]:装载 " ;
                break;
        }
        case(Info18) : {
                logging_model_msg << "[子任务信息][目标点类型]:卸载排队 " ;
                break;
        }
        case(Info19) : {
                logging_model_msg << "[子任务信息][目标点类型]:卸载 " ;
                break;
        }
        case(Info20) : {
                logging_model_msg << "[子任务信息][目标点类型]:区域出口 " ;
                break;
        }
        case(Info21) : {
                logging_model_msg << "[子任务信息][目标点类型]:区域入口 " ;
                break;
        }
        case(Info22) : {
                logging_model_msg << "[子任务信息][目标点类型]:其他区域排队点 " ;
                break;
        }
        case(Info23) : {
                logging_model_msg << "[子任务信息][路段数量]: " << msg;
                break;
        }
        case(Info24) : {
                logging_model_msg << "[子任务信息][本车道路段号]: " << msg;
                break;
        }
        case(Info25) : {
                logging_model_msg << "[子任务信息][路段限速值]: " << msg;
                break;
        }
        case(Info26) : {
                logging_model_msg << "[子任务信息][轨迹文件名]: " << msg << "\n";
                break;
        }
        case(Info27) : {
                logging_model_msg << time_str.c_str() << "\n";
                logging_model_msg << "[命令消息]:命令清零 " ;
                break;
        }
        case(Info28) : {
                logging_model_msg << time_str.c_str() << "\n";
                logging_model_msg << "[命令消息]:停止任务命令 " ;
                break;
        }
        case(Info29) : {
                logging_model_msg << time_str.c_str() << "\n";
                logging_model_msg << "[命令消息]:暂停任务命令 " ;
                break;
        }
        case(Info30) : {
                logging_model_msg << time_str.c_str() << "\n";
                logging_model_msg << "[命令消息]:紧急停车命令 " ;
                break;
        }
        case(Info31) : {
                logging_model_msg << "[命令消息ID]: " << msg << "\n";
                break;
        }
        case(Info32) : {
                logging_model_msg << "[是否开启路网自动绕障]: 关闭";
                break;
        }
        case(Info33) : {
                logging_model_msg << "[是否开启路网自动绕障]: 开启";
                break;
        }
        case(Info34) : {
                logging_model_msg << "[是否开启区域自动绕障]: 关闭";
                break;
        }
        case(Info35) : {
                logging_model_msg << "[是否开启区域自动绕障]: 开启";
                break;
        }
        case(Info36) : {
                logging_model_msg << "[是否关闭感知开关]: 开启";
                break;
        }
        case(Info37) : {
                logging_model_msg << "[是否关闭感知开关]: 关闭";
                break;
        }
        case(Info38) : {
                logging_model_msg << "[子任务信息][对向车道路段号]: " << msg;
                break;
        }
        case(Info39) : {
                logging_model_msg << "[子任务信息][任务终止][路段编码]: " << msg;
                break;
        }
        case(Info40) : {
                logging_model_msg << "[子任务信息][任务终止][目标点X坐标]: " << msg;
                break;
        }
        case(Info41) : {
                logging_model_msg << "[子任务信息][任务终止][目标点Y坐标]: " << msg;
                break;
        }
        case(Info42) : {
                logging_model_msg << "[子任务信息][任务终止][目标点航向]: " << msg;
                break;
        }
        case(Info43) : {
                logging_model_msg << "[子任务信息][区域编号]:装载区 " << msg;
                break;
        }
        case(Info44) : {
                logging_model_msg << "[子任务信息][区域编号]:卸载区 " << msg;
                break;
        }
        case(Info45) : {
                logging_model_msg << "[子任务信息][区域编号]:停车场 " << msg;
                break;
        }
        case(Info46) : {
                logging_model_msg << "[子任务信息][掉头task中间起点X坐标]: " << msg;
                break;
        }
        case(Info47) : {
                logging_model_msg << "[子任务信息][掉头task中间起点Y坐标]: " << msg;
                break;
        }
        case(Info48) : {
                logging_model_msg << "[子任务信息][掉头task中间起点航向]: " << msg;
                break;
        }
        case(Info49) : {
                logging_model_msg << "[子任务信息][后退路段限速值]: " << msg;
                break;
        }
        case(Info50) : {
                logging_model_msg << "[子任务信息][路段类型0前进1后退]: " << msg;
                break;
        }


    }
    QVariant new_row(QString(logging_model_msg.str().c_str()));
    logging_model.setData(logging_model.index(logging_model.rowCount()-1),new_row);
    Q_EMIT loggingUpdated(); // used to readjust the scrollbar
}

//用于处理系统、车辆故障
void QNode::log_1( const LogLevel_1 &level, const std::string &msg) {
    logging_model_1.insertRows(logging_model_1.rowCount(),1);
    std::stringstream logging_model_msg_1;

    // 获取当前时间点
    auto now = std::chrono::system_clock::now();
    // 将时间点转换为时间_t
    std::time_t now_c = std::chrono::system_clock::to_time_t(now);
    // 使用 ostringstream 格式化时间并转换为 string
    //创建一个输出字符串流对象
    std::ostringstream oss;
    //将格式化时间插入到 ostringstream 中
    oss << std::put_time(std::localtime(&now_c), "%Y-%m-%d %H:%M:%S");
    //将 ostringstream 内容转换为 std::string
    std::string time_str = oss.str();

    switch ( level ) {
        case(Debug_1) : {
                logging_model_msg_1 << "[DEBUG] [" << ros::Time::now() << "]: ";// << msg;
                break;
        }
        case(Info1_1) : {
                //logging_model_msg_1 << time_str.c_str() << "\n";
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: 钥匙KeyOn关闭";// << msg;   //[" << time_str.c_str() << "]
                break;
        }
        case(Info2_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: 急停开关打开";// << msg;
                break;
        }
        case(Info3_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: 档位非空档";
                break;
        }
        case(Info4_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: 未处于停车状态";
                break;
        }
        case(Info5_1) : {
                logging_model_msg_1 <<  time_str.c_str() <<  "[自动驾驶无法进入原因]: 取力开关打开";
                break;
        }
        case(Info6_1) : {
                logging_model_msg_1 <<  time_str.c_str() <<  "[自动驾驶无法进入原因]: ADCU二级故障";
                break;
        }
        case(Info7_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: 发动机转速过低";
                break;
        }
        case(Info8_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: THCU末Ready";
                break;
        }
        case(Info9_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: THCU二级故障";
                break;
        }
        case(Info10_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: 刹车踏板踩下";
                break;
        }
        case(Info11_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: EPB驻车拉起开关有效";
                break;
        }
        case(Info12_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: EPB驻车释放开关有效";
                break;
        }
        case(Info13_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: EHI处于安全模式";
                break;
        }
        case(Info14_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: 智驾目标档位非空档";
                break;
        }
        case(Info15_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: 智驾目标油门开度不为0";
                break;
        }
        case(Info16_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: 智驾请求释放驻车";
                break;
        }
        case(Info17_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: 智驾请求货箱卸货";
                break;
        }
        case(Info18_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: THCU线控档位模式未Ready";
                break;
        }
        case(Info19_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: THCU线控驱动模式未Ready";
                break;
        }
        case(Info20_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: THCU线控电制动模式未Ready";
                break;
        }
        case(Info21_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶无法进入原因]: EPB无人驾驶状态未Ready";
                break;
        }
        case(Info22_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: 智驾请求退出自动驾驶";
                break;
        }
        case(Info23_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: 智驾控制器通讯故障";
                break;
        }
        case(Info24_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: 钥匙KeyOn关团";
                break;
        }
        case(Info25_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: 急停开关打开";
                break;
        }
        case(Info26_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: 发动机转速过低";
                break;
        }
        case(Info27_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: THCU挿Ready";
                break;
        }
        case(Info28_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: THCU二级故障";
                break;
        }
        case(Info29_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: ADCU二级故障";
                break;
        }
        case(Info30_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: 刹车普板摆下";
                break;
        }
        case(Info31_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: EPB驻车拉起开关有效";
                break;
        }
        case(Info32_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: EPB驻车释放开关有效";
                break;
        }
        case(Info33_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: EHI退出线控模式";
                break;
        }
        case(Info34_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: THCU线控档位模式未Ready";
                break;
        }
        case(Info35_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: THCU线控驱动模式未Ready";
                break;
        }
        case(Info36_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: THCU线控电制动模式未Ready";
                break;
        }
        case(Info37_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: EPB无人驾驶状态未Ready";
                break;
        }
        case(Info38_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[自动驾驶退出原因]: EBS不接受XBR外部请求";
                break;
        }
        case(Info39_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "自动驾驶正常进入";
                break;
        }
        case(Info40_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "自动驾驶没有退出";
                break;
        }
        case(Info41_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[车辆一级故障]: 重载";
                break;
        }
        case(Info42_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[车辆一级故障]: 重载";
                break;
        }
        case(Info43_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[车辆一级故障]: 重载";
                break;
        }
        case(Info44_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[车辆一级故障]: 重载";
                break;
        }
        case(Info45_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[车辆一级故障]: 重载";
                break;
        }
        case(Info46_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[车辆一级故障]: 重载";
                break;
        }
        case(Info47_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[车辆一级故障]: 重载";
                break;
        }
        case(Info48_1) : {
                logging_model_msg_1 <<  time_str.c_str() << "[车辆一级故障]: 重载";
                break;
        }


    }
    QVariant new_row(QString(logging_model_msg_1.str().c_str()));
    logging_model_1.setData(logging_model_1.index(logging_model_1.rowCount()-1),new_row);
    Q_EMIT loggingUpdated_1(); // used to readjust the scrollbar
}

void QNode::log_3( const LogLevel_3 &level, const std::string &msg) {
    logging_model_3.insertRows(logging_model_3.rowCount(),1);
    std::stringstream logging_model_msg_3;

    // 获取当前时间点
    auto now = std::chrono::system_clock::now();
    // 将时间点转换为时间_t
    std::time_t now_c = std::chrono::system_clock::to_time_t(now);
    // 使用 ostringstream 格式化时间并转换为 string
    //创建一个输出字符串流对象
    std::ostringstream oss;
    //将格式化时间插入到 ostringstream 中
    oss << std::put_time(std::localtime(&now_c), "%Y-%m-%d %H:%M:%S");
    //将 ostringstream 内容转换为 std::string
    std::string time_str = oss.str();

    switch ( level ) {
        case(Info1_3) : {
                logging_model_msg_3 << "[" <<  time_str.c_str() << "]: " << msg;
                break;
        }
        case(Info2_3) : {
                logging_model_msg_3 << "[" <<  time_str.c_str() << "]: " << msg;
                break;
        }
    }
    QVariant new_row(QString(logging_model_msg_3.str().c_str()));
    logging_model_3.setData(logging_model_3.index(logging_model_3.rowCount()-1),new_row);
    Q_EMIT loggingUpdated_3(); // used to readjust the scrollbar
}

void QNode::log_5( const LogLevel_5 &level, const std::string &msg) {
    logging_model_5.insertRows(logging_model_5.rowCount(),1);
    std::stringstream logging_model_msg_5;

    // 获取当前时间点
    auto now = std::chrono::system_clock::now();
    // 将时间点转换为时间_t
    std::time_t now_c = std::chrono::system_clock::to_time_t(now);
    // 使用 ostringstream 格式化时间并转换为 string
    //创建一个输出字符串流对象
    std::ostringstream oss;
    //将格式化时间插入到 ostringstream 中
    oss << std::put_time(std::localtime(&now_c), "%Y-%m-%d %H:%M:%S");
    //将 ostringstream 内容转换为 std::string
    std::string time_str = oss.str();

    switch ( level ) {
        case(Info1_5) : {
                logging_model_msg_5 << "[" <<  time_str.c_str() << "]: " << msg;
                break;
        }
        // case(Info1_5) : {
        //         logging_model_msg_5 <<  time_str.c_str() << msg;
        //         break;
        // }

    }
    QVariant new_row(QString(logging_model_msg_5.str().c_str()));
    logging_model_5.setData(logging_model_5.index(logging_model_5.rowCount()-1),new_row);
    Q_EMIT loggingUpdated_5(); // used to readjust the scrollbar
}


void QNode::braintaskCallback(const mqtt::BrainTask &braintask)
{
    //emit brain_task_messages(braintask.task_id,braintask.msg_id,braintask.load_status,braintask.action_number);
    log(Info1,std::string(braintask.task_id));
    log(Info2,std::string(braintask.msg_id));
    if (braintask.load_status == 0){
        log(Info3,std::string(std::to_string(braintask.load_status)));
    }
    if (braintask.load_status == 1){
        log(Info4,std::string(std::to_string(braintask.load_status)));
    }
    if (braintask.auto_diving_detour_switch == 0){
        log(Info32,std::string(std::to_string(braintask.auto_diving_detour_switch)));
    }
    if (braintask.auto_diving_detour_switch == 1){
        log(Info33,std::string(std::to_string(braintask.auto_diving_detour_switch)));
    }
    if (braintask.auto_parking_detourswitch == 0){
        log(Info34,std::string(std::to_string(braintask.auto_parking_detourswitch)));
    }
    if (braintask.auto_parking_detourswitch == 1){
        log(Info35,std::string(std::to_string(braintask.auto_parking_detourswitch)));
    }
    if (braintask.per_switch == 0){
        log(Info36,std::string(std::to_string(braintask.per_switch)));
    }
    if (braintask.per_switch == 1){
        log(Info37,std::string(std::to_string(braintask.per_switch)));
    }
    log(Info5,std::string(std::to_string(braintask.action_number)));
    log(Info6,std::string(std::to_string(braintask.action_data[0].id)));
    if (braintask.action_data[0].type == 1){
        log(Info7,std::string(std::to_string(braintask.action_data[0].type)));
    }
    if (braintask.action_data[0].type == 2){
        log(Info8,std::string(std::to_string(braintask.action_data[0].type)));
    }
    if (braintask.action_data[0].type == 3){
        log(Info10,std::string(std::to_string(braintask.action_data[0].type)));
    }
//    if (braintask.action_data[0].type == 4){
//        log(Info10,std::string(std::to_string(braintask.action_data[0].type)));
//    }
    if (braintask.action_data[0].region_id == 1){
        log(Info43,std::string(std::to_string(braintask.action_data[0].region_id)));
    }
    if (braintask.action_data[0].region_id == 2){
        log(Info44,std::string(std::to_string(braintask.action_data[0].region_id)));
    }
    if (braintask.action_data[0].region_id == 3){
        log(Info45,std::string(std::to_string(braintask.action_data[0].region_id)));
    }
    //log(Info11,std::string(std::to_string(braintask.action_data[0].region_id)));
    log(Info12,std::string(std::to_string(braintask.action_data[0].velocity_limit)));
    log(Info46,std::string(std::to_string(braintask.action_data[0].start_position_x)));//20260114
    log(Info47,std::string(std::to_string(braintask.action_data[0].start_position_y)));
    log(Info48,std::string(std::to_string(braintask.action_data[0].start_position_heading)));
    log(Info13,std::string(std::to_string(braintask.action_data[0].target_position_x)));
    log(Info14,std::string(std::to_string(braintask.action_data[0].target_position_y)));
    log(Info15,std::string(std::to_string(braintask.action_data[0].target_position_heading)));
    if (braintask.action_data[0].target_position_type == 1){
        log(Info16,std::string(std::to_string(braintask.action_data[0].target_position_type)));
    }
    if (braintask.action_data[0].target_position_type == 2){
        log(Info17,std::string(std::to_string(braintask.action_data[0].target_position_type)));
    }
    if (braintask.action_data[0].target_position_type == 3){
        log(Info18,std::string(std::to_string(braintask.action_data[0].target_position_type)));
    }
    if (braintask.action_data[0].target_position_type == 4){
        log(Info19,std::string(std::to_string(braintask.action_data[0].target_position_type)));
    }
    if (braintask.action_data[0].target_position_type == 5){
        log(Info20,std::string(std::to_string(braintask.action_data[0].target_position_type)));
    }
    if (braintask.action_data[0].target_position_type == 6){
        log(Info21,std::string(std::to_string(braintask.action_data[0].target_position_type)));
    }
    if (braintask.action_data[0].target_position_type == 7){
        log(Info22,std::string(std::to_string(braintask.action_data[0].target_position_type)));
    }
    log(Info23,std::string(std::to_string(braintask.action_data[0].road_number)));

    for (int i = 0; i < (braintask.action_data[0].road_code).size(); ++i) {
        log(Info24,std::string(braintask.action_data[0].road_code[i]));
    }
    for (int i = 0; i < (braintask.action_data[0].road_code_return).size(); ++i) {
        log(Info38,std::string(braintask.action_data[0].road_code_return[i]));
    }
    for (int i = 0; i < (braintask.action_data[0].road_vel_limit).size(); ++i) {
        log(Info25,std::string(std::to_string(braintask.action_data[0].road_vel_limit[i])));
    }
    for (int i = 0; i < (braintask.action_data[0].road_back_vel_limit).size(); ++i) {
        log(Info49,std::string(std::to_string(braintask.action_data[0].road_back_vel_limit[i])));
    }
    for (int i = 0; i < (braintask.action_data[0].road_type).size(); ++i) {
        log(Info50,std::string(std::to_string(braintask.action_data[0].road_type[i])));
    }
    log(Info39,std::string(braintask.action_data[0].road_code_str));
    log(Info40,std::string(std::to_string(braintask.action_data[0].road_code_position_x)));
    log(Info41,std::string(std::to_string(braintask.action_data[0].road_code_position_y)));
    log(Info42,std::string(std::to_string(braintask.action_data[0].road_code_position_heading)));
    log(Info26,std::string(braintask.action_data[0].traj_file));

}

void QNode::braincommandCallback(const mqtt::BrainCommand &briancommand)
{
    if (briancommand.action == 0){
        log(Info27,std::string(std::to_string(briancommand.action)));
    }
    if (briancommand.action == 1){
        log(Info28,std::string(std::to_string(briancommand.action)));
    }
    if (briancommand.action == 2){
        log(Info29,std::string(std::to_string(briancommand.action)));
    }
    if (briancommand.action == 3){
        log(Info30,std::string(std::to_string(briancommand.action)));
    }
    log(Info31,std::string(briancommand.msgid));
}
//接收状态码
void QNode::decision_state_Callback(const decision::TruckState &decision_state_sen){
    // fullStateCode 值发生变化才更新 UI 显示，否则忽略
    if (decision_state_sen.fullStateCode == last_fullStateCode_) {
        return;
    }
    last_fullStateCode_ = decision_state_sen.fullStateCode;

    log_5(Info1_5,std::string(std::to_string(decision_state_sen.fullStateCode)));
}

void QNode::faultcodeCallback(const decision::BatchFault &batch_fault){
    // fault_upload_topic 发布频率过高，UI 刷新限频为每 10s 一次，避免刷屏导致界面卡死/崩溃
    ros::Time now = ros::Time::now();
    if (!last_fault_display_time_.isZero() && (now - last_fault_display_time_).toSec() < 3.0) {
        return;  // 距上次显示不足 3s，直接丢弃本次消息
    }
    last_fault_display_time_ = now;

    // fault_list 是 SingleFault 数组：遍历每条故障，
    // 将 faultCode 与 faultName 拼成一行，经 log_3 写入 UI 故障列表
    for (size_t i = 0; i < batch_fault.fault_list.size(); ++i) {
        const decision::SingleFault &fault = batch_fault.fault_list[i];

        std::string show;
        show += "faultCode: ";
        show += fault.faultCode;
        show += "    faultName: ";
        show += fault.faultName;

        log_3(Info1_3, show);
    }
}

//采集路点记录
void QNode::Set_plan_waypoint(decision::msg_UI2Decision msg)
{
    msg_ui2decision.drive_mode_cmd = msg.drive_mode_cmd;
    msg_ui2decision.collect_traj_cmd = msg.collect_traj_cmd;
    msg_ui2decision.collect_traj_name = msg.collect_traj_name;
    operate_mode_pub.publish(msg_ui2decision);
    printf("发送1\n");
}

//感知开关
void QNode::Set_perception_switch(decision::msg_UI2Decision msg)
{
    msg_ui2decision.percept_switch = msg.percept_switch;
    operate_mode_pub.publish(msg_ui2decision);
    printf("发送感知开关状态\n");
}

//模拟调度系统发布紧急停止开关
void QNode::Set_Brain_command(mqtt::BrainCommand msg)
{
    msg_brain_command.action = msg.action;
    brain_command_pub.publish(msg_brain_command);
    printf("发送紧急停止开关状态\n");
}

//建图开关
void QNode::Set_mapping_start_switch(obstacle_msg::mapping_status msg)
{
    mapping_status.is_mapping_start = msg.is_mapping_start;
    mapping_status_pub.publish(mapping_status);
    printf("发送建图开关状态\n");
}

//tif转换开关
void QNode::Set_tif_convert_switch(obstacle_msg::mapping_status msg)
{
    mapping_status.tif_convert = msg.tif_convert;
    mapping_status_pub.publish(mapping_status);
    printf("发送tif转换开关状态\n");
}

//tif上传开关
void QNode::Set_tif_upload_switch(obstacle_msg::mapping_status msg)
{
    //mapping_status.tif_uploading = msg.tif_uploading;
    //mapping_status_pub.publish(mapping_status);
    printf("发送tif上传开关状态\n");
}

//跟踪路点-轨迹文件
void QNode::Set_trace_waypoint(decision::msg_UI2Decision msg)
{
    msg_ui2decision.drive_mode_cmd = msg.drive_mode_cmd;
    msg_ui2decision.trace_traj_cmd = msg.trace_traj_cmd;
    msg_ui2decision.local_traj_name = msg.local_traj_name;
    msg_ui2decision.forward_limit_speed = msg.forward_limit_speed;
    msg_ui2decision.backward_limit_speed = msg.backward_limit_speed;
    msg_ui2decision.traj_speed = msg.traj_speed;
    msg_ui2decision.plan_mode_cmd = msg.plan_mode_cmd;
    //msg_ui2decision.trace_traj_name = msg.trace_traj_name;

    //新增重载测试选项
    msg_ui2decision.load_status = msg.load_status;

    operate_mode_pub.publish(msg_ui2decision);
    printf("发送2\n");
}
//跟踪路网路段
void QNode::Set_loadnet(decision::msg_UI2Decision msg)
{
    msg_ui2decision.drive_mode_cmd = msg.drive_mode_cmd;
    msg_ui2decision.trace_traj_cmd = msg.trace_traj_cmd;
    msg_ui2decision.forward_limit_speed = msg.forward_limit_speed;
    msg_ui2decision.backward_limit_speed = msg.backward_limit_speed;
    msg_ui2decision.traj_speed = msg.traj_speed;
    msg_ui2decision.plan_mode_cmd = msg.plan_mode_cmd;
    msg_ui2decision.roadnet_traj_name = msg.roadnet_traj_name;

    //新增重载测试选项
    msg_ui2decision.load_status = msg.load_status;

    operate_mode_pub.publish(msg_ui2decision);
    printf("跟踪路网路段\n");
}
void QNode::Set_nothing(decision::msg_UI2Decision msg)
{
    msg_ui2decision.drive_mode_cmd = msg.drive_mode_cmd;
    msg_ui2decision.trace_traj_cmd = msg.trace_traj_cmd;
    msg_ui2decision.forward_limit_speed = msg.forward_limit_speed;
    msg_ui2decision.backward_limit_speed = msg.backward_limit_speed;
    msg_ui2decision.traj_speed = msg.traj_speed;
    msg_ui2decision.plan_mode_cmd = msg.plan_mode_cmd;
    //新增重载测试选项
    msg_ui2decision.load_status = msg.load_status;

    operate_mode_pub.publish(msg_ui2decision);
}
//珊格地图规划，走到固定点
void QNode::Set_fixpoint(decision::msg_UI2Decision msg)
{
    //msg_ui2decision.trace_fixpoint_cmd = msg.trace_fixpoint_cmd;
    msg_ui2decision.drive_mode_cmd = msg.drive_mode_cmd;
    msg_ui2decision.tgt_x = msg.tgt_x;
    msg_ui2decision.tgt_y = msg.tgt_y;
    msg_ui2decision.tgt_yaw = msg.tgt_yaw;
    msg_ui2decision.forward_limit_speed = msg.forward_limit_speed;
    msg_ui2decision.backward_limit_speed = msg.backward_limit_speed;
    msg_ui2decision.traj_speed = msg.traj_speed;
    msg_ui2decision.plan_mode_cmd = msg.plan_mode_cmd;
    msg_ui2decision.trace_traj_cmd = msg.trace_traj_cmd;

    //新增重载测试选项
    msg_ui2decision.load_status = msg.load_status;

    operate_mode_pub.publish(msg_ui2decision);
    printf("发送4\n");
}

void QNode::Set_track(QString name)
{
        std::ifstream openfile;
        std::string file_name = name.toStdString();
        openfile.open(file_name);
        //int i=0;
        std::string line;
        while (std::getline(openfile,line))
        {
            //分割有效数据，存入vector中
            std::vector<std::string> v;
            std::string::size_type pos1, pos2;
            pos2 = line.find(",");
            pos1 = 0;
            while ( std::string::npos !=pos2 )
            {
                v.push_back( line.substr( pos1, pos2-pos1 ) );
                pos1 = pos2 + 1;
                pos2 = line.find(",",pos1);
            }
            if ( pos1 != line.length() )
                v.push_back( line.substr( pos1 ));
            if(v.size()>=2)
            {
                this_pose_stamped.header.frame_id = "map";
                this_pose_stamped.pose.position.x = std::atof(v[0].c_str()) - 733809;
                this_pose_stamped.pose.position.y = std::atof(v[1].c_str()) - 439607.4;
                this_pose_stamped.pose.position.z = 1;
                //this_pose_stamped.pose.ori = 0.05;
                //this_pose_stamped.pose.position.z = 0.05;

                path.poses.push_back(this_pose_stamped);
            }
        }

        path.header.frame_id = "map";
    path_pub.publish(path);
}

//局部规划模式
/*void QNode::Set_local_plan_waypoint(decision::msg_UI2Decision msg)
{
    //0为跟随路点，1为自主跟踪目标点，2为漫游模式
    vehicle_plan::PlanGUIMsg local_plan;
    local_plan.Record_status = msg.Record_status;
    local_plan.Local_Plan_mode = msg.Local_Plan_mode;
    plan_waypoint_pub.publish(local_plan);
}*/

//操作模式选择
void QNode::set_operate_mode(decision::msg_UI2Decision msg)
{
    msg_ui2decision.drive_mode_cmd = msg.drive_mode_cmd;
    msg_ui2decision.collect_traj_cmd = msg.collect_traj_cmd;
    msg_ui2decision.collect_traj_name = msg.collect_traj_name;
    msg_ui2decision.plan_mode_cmd = msg.plan_mode_cmd;
    msg_ui2decision.tgt_x = msg.tgt_x;
    msg_ui2decision.tgt_y = msg.tgt_y;
    msg_ui2decision.tgt_yaw = msg.tgt_yaw;

    //msg_ui2decision.trace_fixpoint_cmd = msg.trace_fixpoint_cmd;   //无
    //msg_ui2decision.trace_traj_name = msg.trace_traj_name;         //无

    msg_ui2decision.local_traj_name = msg.local_traj_name;
    msg_ui2decision.roadnet_traj_name = msg.roadnet_traj_name;

    msg_ui2decision.trace_traj_cmd = msg.trace_traj_cmd;
    msg_ui2decision.forward_limit_speed = msg.forward_limit_speed;
    msg_ui2decision.backward_limit_speed = msg.backward_limit_speed;
    msg_ui2decision.traj_speed = msg.traj_speed;
    //新增重载测试选项
    msg_ui2decision.load_status = msg.load_status;

    operate_mode_pub.publish(msg_ui2decision);
}

//MPC控制话题的回调函数
void QNode::MPCDataCallBack(const cansensor::chassis_control &mpc_data)
{
    emit mpcValue(mpc_data.IPC_VehMode, mpc_data.TargetGear, mpc_data.TargetThrottle, mpc_data.TargetCurverature, mpc_data.Parkcmd, mpc_data.TargetDec, mpc_data.auto_driving_enable);
    //ROS_INFO("MPC control callback ");//mpc_data.TargetSteeringAngle,
}
//can数值话题的回调函数
void QNode::canCallback1(const cansensor::chassis_state &canmsg1)
{
    emit canValue1(canmsg1.ADCU_Drive_Mode, canmsg1.ActualGear, canmsg1.ActualSpeed, canmsg1.ActualCurverature, canmsg1.EHPS_Operation_State, canmsg1.ADCU_KeyOnSta, canmsg1.THCU_LiveCnt, canmsg1.park_status, canmsg1.THCU_PTOSta);
}
void QNode::canCallback2(const cansensor::chassis_state &canmsg2)
{
    emit canValue2(canmsg2.wagon_status, canmsg2.foundation_brake, canmsg2.live_count, canmsg2.ADCU_ActAccPedPos, canmsg2.Auto_Drive_Ready, canmsg2.ADCU_EmergStopSwSta, canmsg2.vehicle_in_press_button_feedback, canmsg2.vehicle_out_press_button_feedback);
}
//void QNode::canCallback3(const cansensor::perception_state &canmsg3)
//{
//    emit canValue3(canmsg3.Objects_ID_61, canmsg3.Objects_DistLong_61, canmsg3.Objects_DistLat_61, canmsg3.Objects_VrelLong_61, canmsg3.Objects_VrelLat_61, canmsg3.Objects_DynProp_61, canmsg3.Objects_RCS_61);
//}
//GPS数值话题的回调函数
void QNode::gpsCallback(const gpscom::Gpscom &gps_state)
{
    emit gpsValue(fmod((gps_state.Heading),360.0), gps_state.Roll, gps_state.Pitch, gps_state.e, gps_state.n, gps_state.Altitude-41, gps_state.vel ,gps_state.Status, gps_state.acc_x,gps_state.acc_y,gps_state.acc_z);

}
//
void QNode::perceptionCallback(const common::ObsInfo &perception_data)
{
    // 参数1：障碍物距离 obs_dis
    // 参数2：障碍物停车信息(outline_obs)中的线速度 —— DynamicObject.state.twist_covariance.twist.linear.x
    emit perceptionData(perception_data.obs_dis, perception_data.outline_obs.state.twist_covariance.twist.linear.x);

}
//决策给UI的状态
void QNode::decision2ui_state_Callback(const decision::msg_Decision2UI &decision2ui_state)
{
    //原驾驶操作状态

}


//驾驶操作状态(可包含所有的decision2ui中所有的状态)
void QNode::operate_state_Callback(const decision::msg_Decision2UI &operate_state)
{
    decision::msg_Decision2UI safe_msg{};  // 值初始化，所有字段清零 。 20260119新修改
    safe_msg = operate_state;                        // 深拷贝。  20260119新修改
    // 将新消息存储到 QVariant 中
    QVariant new_DataVar;
    new_DataVar.setValue(safe_msg);  //20260119新修改

    if (last_operate_state_ != new_DataVar) {
        // 如果不同，更新 last_operate_state_ 并触发信号
        last_operate_state_ = new_DataVar;
        emit state_operate_transfer(new_DataVar);

    }

}

//故障状态显示0
void QNode::fault_state_Callback(const decision::msg_Decision2UI &fault_state_send)
{
    //emit fault_state(fault_state_send.vehicleLevel1FaultCode);
    // 检查两个故障原因值是否有变化
    bool reasonChanged = (fault_state_send.autodrvnotRdyReason != last_autodrvnotRdyReason_);
    bool existChanged  = (fault_state_send.autoDrvExistReason != last_autoDrvExistReason_);

    if (!reasonChanged && !existChanged) {
        return;  // 没有变化，直接退出，不产生任何日志
    }

    // 更新缓存值
    last_autodrvnotRdyReason_ = fault_state_send.autodrvnotRdyReason;
    last_autoDrvExistReason_  = fault_state_send.autoDrvExistReason;

    //自动驾驶无法进入原因
    if ((fault_state_send.autodrvnotRdyReason & 0x01) == 1){
        log_1(Info1_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x02) == 2){
        log_1(Info2_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x04) == 4){
        log_1(Info3_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x08) == 8){
        log_1(Info4_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x10) == 16){
        log_1(Info5_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x20) == 32){
        log_1(Info6_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x40) == 64){
        log_1(Info7_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x80) == 128){
        log_1(Info8_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x100) == 256){
        log_1(Info9_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x200) == 512){
        log_1(Info10_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x400) == 1024){
        log_1(Info11_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x800) == 2048){
        log_1(Info12_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x1000) == 4096){
        log_1(Info13_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x2000) == 8192){
        log_1(Info14_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x4000) == 16384){
        log_1(Info15_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x8000) == 32768){
        log_1(Info16_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x10000) == 65536){
        log_1(Info17_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x20000) == 131072){
        log_1(Info18_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x40000) == 262144){
        log_1(Info19_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x80000) == 524288){
        log_1(Info20_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if ((fault_state_send.autodrvnotRdyReason & 0x100000) == 1048576){
        log_1(Info21_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    if (fault_state_send.autodrvnotRdyReason == 0){
        log_1(Info39_1,std::string(std::to_string(fault_state_send.autodrvnotRdyReason)));
    }
    //自动驾驶退出原因
    if ((fault_state_send.autoDrvExistReason & 0x01) == 1){
        log_1(Info22_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if ((fault_state_send.autoDrvExistReason & 0x02) == 2){
        log_1(Info23_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if ((fault_state_send.autoDrvExistReason & 0x04) == 4){
        log_1(Info24_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if ((fault_state_send.autoDrvExistReason & 0x08) == 8){
        log_1(Info25_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if ((fault_state_send.autoDrvExistReason & 0x10) == 16){
        log_1(Info26_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if ((fault_state_send.autoDrvExistReason & 0x20) == 32){
        log_1(Info27_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if ((fault_state_send.autoDrvExistReason & 0x40) == 64){
        log_1(Info28_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if ((fault_state_send.autoDrvExistReason & 0x80) == 128){
        log_1(Info29_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if ((fault_state_send.autoDrvExistReason & 0x100) == 256){
        log_1(Info30_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if ((fault_state_send.autoDrvExistReason & 0x200) == 512){
        log_1(Info31_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if ((fault_state_send.autoDrvExistReason & 0x400) == 1024){
        log_1(Info32_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if ((fault_state_send.autoDrvExistReason & 0x800) == 2048){
        log_1(Info33_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if ((fault_state_send.autoDrvExistReason & 0x1000) == 4096){
        log_1(Info34_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if ((fault_state_send.autoDrvExistReason & 0x2000) == 8192){
        log_1(Info35_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if ((fault_state_send.autoDrvExistReason & 0x4000) == 16384){
        log_1(Info36_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if ((fault_state_send.autoDrvExistReason & 0x8000) == 32768){
        log_1(Info37_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if ((fault_state_send.autoDrvExistReason & 0x10000) == 65536){
        log_1(Info38_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }
    if (fault_state_send.autoDrvExistReason == 0){
        log_1(Info40_1,std::string(std::to_string(fault_state_send.autoDrvExistReason)));
    }

}
//故障状态显示1
void QNode::fault_state_Callback1(const decision::msg_Decision2UI &fault_state_send1)
{
    emit fault_state1(fault_state_send1.vehicleLevel2FaultCode);

}
//故障状态显示2
void QNode::fault_state_Callback2(const decision::msg_Decision2UI &fault_state_send2)
{
    emit fault_state2(fault_state_send2.systemLevel1FaultCode);
}
//故障状态显示3
void QNode::fault_state_Callback3(const decision::msg_Decision2UI &fault_state_send3)
{
    emit fault_state3(fault_state_send3.systemLevel2FaultCode);
}
//决策节点失联状态显示
//void QNode::decision_loss_state_Callback(const cansensor::can_state &fault_state_decision_loss)
//{
//    emit fault_decision_node_loss(fault_state_decision_loss.decision_live_state);
//}

//规划模式状态显示
void QNode::plan_mode_state_Callback(const decision::msg_Decision2UI &plan_mode_state_send)
{
    emit plan_mode_state(plan_mode_state_send.plan_mode_state);
}
//驾驶模式状态显示
void QNode::drive_mode_state_Callback(const decision::msg_Decision2UI &drive_mode_state_send)
{
    emit drive_mode_state(drive_mode_state_send.drive_mode_state);
}
//采集路点执行状态
void QNode::collect_traj_state_Callback(const decision::msg_Decision2UI &collect_traj_state_send)
{
    emit collect_traj_state(collect_traj_state_send.collect_traj_state);
}
//跟踪轨迹执行状态
void QNode::trace_traj_state_Callback(const decision::msg_Decision2UI &trace_traj_state_send)
{
    emit trace_traj_state(trace_traj_state_send.trace_traj_state);
}
//plan横向误差显示
void QNode::plan_info_Callback(const common::PlanInfo &plan_info)
{
    emit plan_info_state(plan_info.plan_lat_error);
}
//
//毫米波雷达状态显示
// void QNode::radar_info_Callback(const radar408_process::RadarConSta &radar_info)
// {
//     emit radar_state(radar_info.front_status,radar_info.back_status,radar_info.left_status,radar_info.right_status);
// }
//传输视频图像
//void QNode::Callback_img(const sensor_msgs::ImageConstPtr& msg)
//{
//  try
//  { //cv_bridge::toCvCopy
//    cv_bridge::CvImageConstPtr cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
//    img = cv_ptr->image;
//    image = QImage(img.data,img.cols,img.rows,img.step[0],QImage::Format_RGB888);//change  to QImage format
//    //ROS_INFO("I'm setting picture in mul_t callback function!");
//    Q_EMIT loggingCamera();
//  }
//  catch (cv_bridge::Exception& e)
//  {
//    ROS_ERROR("Could not convert from '%s' to 'bgr8'.", msg->encoding.c_str());
//  }
//}
/*
void QNode::myCallback(const std_msgs::String::ConstPtr& msg)
{
    ROS_INFO("I heard: [%s]", msg->data.c_str());
    log(Info,msg->data.c_str());
    str = msg->data.c_str();
    //Q_EMIT stringimageSignal(str);
    Q_EMIT loggingstring();
}

void QNode::log( const LogLevel &level, const std::string &msg) {
    logging_model.insertRows(logging_model.rowCount(),1);
    std::stringstream logging_model_msg;
    switch ( level ) {
        case(Debug) : {
                ROS_DEBUG_STREAM(msg);
                logging_model_msg << "[DEBUG] [" << ros::Time::now() << "]: " << msg;
                break;
        }
        case(Info) : {
                ROS_INFO_STREAM(msg);
                logging_model_msg << "[INFO] [" << ros::Time::now() << "]: " << msg;
                break;
        }
        case(Warn) : {
                ROS_WARN_STREAM(msg);
                logging_model_msg << "[INFO] [" << ros::Time::now() << "]: " << msg;
                break;
        }
        case(Error) : {
                ROS_ERROR_STREAM(msg);
                logging_model_msg << "[ERROR] [" << ros::Time::now() << "]: " << msg;
                break;
        }
        case(Fatal) : {
                ROS_FATAL_STREAM(msg);
                logging_model_msg << "[FATAL] [" << ros::Time::now() << "]: " << msg;
                break;
        }
    }
    QVariant new_row(QString(logging_model_msg.str().c_str()));
    logging_model.setData(logging_model.index(logging_model.rowCount()-1),new_row);
    Q_EMIT loggingUpdated(); // used to readjust the scrollbar
}
*/

}  // namespace gui
