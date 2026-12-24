/**
 * @file /include/gui/qnode.hpp
 *
 * @brief Communications central!
 *
 * @date February 2011
 **/
/*****************************************************************************
** Ifdefs
*****************************************************************************/

#ifndef gui_QNODE_HPP_
#define gui_QNODE_HPP_

/*****************************************************************************
** Includes
*****************************************************************************/

// To workaround boost/qt4 problems that won't be bugfixed. Refer to
//    https://bugreports.qt.io/browse/QTBUG-22829
#ifndef Q_MOC_RUN
#include <ros/ros.h>
#endif
#include <string>
#include <QThread>
#include <QLabel>
#include <QStringListModel>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Float32.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/JointState.h>

#include <gpscom/Gpscom.h>   //gps
#include <cansensor/chassis_state.h>
#include <cansensor/chassis_control.h>
//#include <cansensor/perception_state.h>
#include <cansensor/live_state.h>
#include <cansensor/can_state.h>
#include <common/PlanInfo.h>
#include <mqtt/BrainTask.h>
#include <mqtt/BrainCommand.h>

#include <decision/msg_Decision2UI.h>
#include <decision/msg_UI2Decision.h>
#include <decision/TruckState.h>
#include <decision/BatchFault.h>
#include <obstacle_msg/mapping_status.h>
// #include <radar408_process/RadarConSta.h>
#include <common/ObsInfo.h>

#include <QSettings>

#include <actionlib_msgs/GoalID.h>

//自定义消息头文件
#include <map>
#include <QLabel>
#include <QImage>
#include <QSettings>
#include "std_msgs/String.h"
#include <geometry_msgs/PointStamped.h>

#include <QVariant>
#include <QMetaType>

//传输视频图像
//#include <opencv2/core/core.hpp>
//#include <opencv2/highgui/highgui.hpp>
//#include <opencv2/imgproc/imgproc.hpp>
//#include <image_transport/image_transport.h>
//#include <cv_bridge/cv_bridge.h>
//#include <QImage>

/*****************************************************************************
** Namespaces
*****************************************************************************/

Q_DECLARE_METATYPE(decision::msg_Decision2UI);

namespace gui {

/*****************************************************************************
** Class
*****************************************************************************/

class QNode : public QThread {
    Q_OBJECT
public:
	QNode(int argc, char** argv );
	virtual ~QNode();
	bool init();
	bool init(const std::string &master_url, const std::string &host_url);
	void run();
    void Set_track(QString name);



    /*********************
    ** Logging
    **********************/
    enum LogLevel {
             Debug,
             Info1,
             Info2,
             Info3,
             Info4,
             Info5,
             Info6,
             Info7,
             Info8,
             Info9,
             Info10,
             Info11,
             Info12,
             Info13,
             Info14,
             Info15,
             Info16,
             Info17,
             Info18,
             Info19,
             Info20,
             Info21,
             Info22,
             Info23,
             Info24,
             Info25,
             Info26,
             Info27,
             Info28,
             Info29,
             Info30,
             Info31,
             Info32,
             Info33,
             Info34,
             Info35,
             Info36,
             Info37,
             Info38,
             Info39,
             Info40,
             Info41,
             Info42,
             Info43,
             Info44,
             Info45,
             Info46,
             Info47,
             Info48,
             Info49,
             Info50,
     };

    enum LogLevel_1 {
             Debug_1,
             Info1_1,
             Info2_1,
             Info3_1,
             Info4_1,
             Info5_1,
             Info6_1,
             Info7_1,
             Info8_1,
             Info9_1,
             Info10_1,
             Info11_1,
             Info12_1,
             Info13_1,
             Info14_1,
             Info15_1,
             Info16_1,
             Info17_1,
             Info18_1,
             Info19_1,
             Info20_1,
             Info21_1,
             Info22_1,
             Info23_1,
             Info24_1,
             Info25_1,
             Info26_1,
             Info27_1,
             Info28_1,
             Info29_1,
             Info30_1,
             Info31_1,
             Info32_1,
             Info33_1,
             Info34_1,
             Info35_1,
             Info36_1,
             Info37_1,
             Info38_1,
             Info39_1,
             Info40_1,
             Info41_1,
             Info42_1,
             Info43_1,
             Info44_1,
             Info45_1,
             Info46_1,
             Info47_1,
             Info48_1,
     };

    enum LogLevel_5 {
             Debug_5,
             Info1_5,
    };

    enum LogLevel_3 {
             Debug_3,
             Info1_3,
             Info2_3,
    };

    QStringListModel* loggingModel() { return &logging_model; }
    QStringListModel* loggingModel_1() { return &logging_model_1; }
    QStringListModel* loggingModel_3() { return &logging_model_3; }
    QStringListModel* loggingModel_5() { return &logging_model_5; }
    void log( const LogLevel &level, const std::string &msg);
    void log_1( const LogLevel_1 &level, const std::string &msg);
    void log_3( const LogLevel_3 &level, const std::string &msg);
    void log_5( const LogLevel_5 &level, const std::string &msg);
    void Set_plan_waypoint(decision::msg_UI2Decision msg);    //采集路点函数声明
    //void Set_local_plan_waypoint(vehicle_plan::PlanGUIMsg msg);   //局部规划模式函数声明

    void set_operate_mode(decision::msg_UI2Decision msg); //Drive_mode

    void Set_trace_waypoint(decision::msg_UI2Decision msg);//跟踪路点函数声明
    void Set_fixpoint(decision::msg_UI2Decision msg);//珊格地图走到固定点函数声明
    void Set_loadnet(decision::msg_UI2Decision msg);//路网路段函数声明
    void Set_nothing(decision::msg_UI2Decision msg);//置空函数声明

    void Set_perception_switch(decision::msg_UI2Decision msg);//感知开关函数声明
    void Set_Brain_command(mqtt::BrainCommand msg);//模拟调度系统发布紧急停车函数声明
    void Set_mapping_start_switch(obstacle_msg::mapping_status msg);//建图开关函数声明
    void Set_tif_convert_switch(obstacle_msg::mapping_status msg);//tif转换开关函数声明
    void Set_tif_upload_switch(obstacle_msg::mapping_status msg);//tif上传开关函数声明
    //视频
    //cv::Mat img;  //发送的图片type
    //QImage image;


Q_SIGNALS:
    void loggingUpdated();
    void loggingUpdated_1();
    void loggingUpdated_3();
    void loggingUpdated_5();
    void rosShutdown();

    //声明自定义的信号
    //MPC控制状态
    void mpcValue(int x, int y, double z, double w, int r, double s, int t);
    //can状态
    void canValue1(int x, int y, double z, double w, int r, int s, int t, int u, int v);
    void canValue2(int x, int y, int z, double w, int r, int s, int t, int u);
    //void canValue3(int x, double y, double z, double w, double r, int s, double t);
    //gps状态
    void gpsValue(double heading, double roll, double pitch, double x, double y, double z, double vel, int state, double acc_x, double acc_y, double acc_z);//航向、横滚、俯仰、X、Y、Z、车辆速度、GPS状态
    //感知信息障碍物距离
    void perceptionData(double x,double y);
    //驾驶操作状态
    void state_operate_transfer(int state);
    //故障状态显示0
    void fault_state(int state);
    //故障状态显示1
    void fault_state1(int state);
    //故障状态显示2
    void fault_state2(int state);
    //故障状态显示3
    void fault_state3(int state);
    //决策节点失联状态显示
    void fault_decision_node_loss(int state);
    //决策行为状态显示
    void decision_state(int state);
    //规划模式状态显示
    void plan_mode_state(int state);
    //驾驶模式状态显示
    void drive_mode_state(int state);
    //采集路点执行状态
    void collect_traj_state(bool state);
    //跟踪轨迹执行状态
    void trace_traj_state(bool state);
    //plan横向误差显示
    void plan_info_state(float state);
    //毫米波雷达状态显示
    void radar_state(int x,int y,int z,int w);

    void state_operate_transfer(QVariant variant); //包含所有decision2ui状态



    //发出设置相机图片信号
    //void Loggingstring();
    //void loggingUpdated();
    //void loggingCamera();

private:
	int init_argc;
	char** init_argv;
    ros::Publisher operate_mode_pub; //操作模式话题发布
    ros::Publisher mapping_status_pub; //建图话题发布
    ros::Publisher live_count_pub; //gui生命信号话题发布
    ros::Publisher brain_command_pub; //模拟调度系统braincommand话题发布
//    ros::Publisher plan_waypoint_pub; //路点话题发布
    //ros::Publisher chatter_pub;     //图像传输

     //声明程序中需订阅的变量
    ros::Subscriber brain_task_sub;   //调度任务信息
    ros::Subscriber brain_command_sub;
    ros::Subscriber can_state_sub1;
    ros::Subscriber can_state_sub2;
    //ros::Subscriber can_state_sub3;
    ros::Subscriber can_state_sub4;
    ros::Subscriber gps_state_sub;
    ros::Subscriber perception_data_sub;

    ros::Subscriber decision2ui_state_sub;

    ros::Subscriber state_operate_sub;
    ros::Subscriber fault_state_sub;
    ros::Subscriber fault_state_sub1;
    ros::Subscriber fault_state_sub2;
    ros::Subscriber fault_state_sub3;
    ros::Subscriber decision_node_loss_sub;
    ros::Subscriber decision_state_sub;
    ros::Subscriber batch_fault_sub;
    ros::Subscriber plan_mode_state_sub;
    ros::Subscriber drive_mode_state_sub;
    ros::Subscriber collect_traj_state_sub;
    ros::Subscriber trace_traj_state_sub;
    ros::Subscriber plan_info_sub;
    ros::Subscriber radar_info_sub;
    ros::Subscriber MPC_control_sub;

//    //ros::Subscriber chatter_sub;
    //image_transport::Subscriber image_sub;
    ros::Publisher path_pub;

    //声明订阅的回调函数
    void braintaskCallback(const mqtt::BrainTask &braintask);
    void braincommandCallback(const mqtt::BrainCommand &briancommand);
    void decision_state_Callback(const decision::TruckState &decision_state_send);
    void faultcodeCallback(const decision::BatchFault &batch_fault);
    //void decisionCallback(const concrete_truck::Decision& decision);
    void canCallback1(const cansensor::chassis_state &canmsg1);
    void canCallback2(const cansensor::chassis_state &canmsg2);
    //void canCallback3(const cansensor::perception_state &canmsg3);
    void canCallback4(const cansensor::chassis_state &canmsg4);
    void gpsCallback(const gpscom::Gpscom &gps_state);
    void perceptionCallback(const common::ObsInfo &perception_data);

    void decision2ui_state_Callback(const decision::msg_Decision2UI &decision2ui_state);

    void operate_state_Callback(const decision::msg_Decision2UI &operate_state);
    void fault_state_Callback(const decision::msg_Decision2UI &fault_state_send);
    void fault_state_Callback1(const decision::msg_Decision2UI &fault_state_send1);
    void fault_state_Callback2(const decision::msg_Decision2UI &fault_state_send2);
    void fault_state_Callback3(const decision::msg_Decision2UI &fault_state_send3);
    void decision_loss_state_Callback(const cansensor::can_state &fault_state_decision_loss);
    void plan_mode_state_Callback(const decision::msg_Decision2UI &plan_mode_state_send);
    void drive_mode_state_Callback(const decision::msg_Decision2UI &drive_mode_state_send);
    void collect_traj_state_Callback(const decision::msg_Decision2UI &collect_traj_state_send);
    void trace_traj_state_Callback(const decision::msg_Decision2UI &trace_traj_state_send);
    void plan_info_Callback(const common::PlanInfo &plan_info);
    // void radar_info_Callback(const radar408_process::RadarConSta &radar_info);
    //void myCallback(const std_msgs::String::ConstPtr& msg);
    //void Callback_img(const sensor_msgs::ImageConstPtr& msg);
    void MPCDataCallBack(const cansensor::chassis_control &mpc_data);


    //定义
    QStringListModel logging_model;
    QStringListModel logging_model_1;
    QStringListModel logging_model_3;
    QStringListModel logging_model_5;

    decision::msg_UI2Decision msg_ui2decision;
    obstacle_msg::mapping_status mapping_status;
    cansensor::live_state live_state_gui;
    mqtt::BrainCommand msg_brain_command;

    int operate;
    //int current_mode;
    geometry_msgs::PoseStamped this_pose_stamped;
    nav_msgs::Path path;

    QVariant last_operate_state_;

    // 缓存上一次的故障原因值
    uint32_t last_autodrvnotRdyReason_;
    uint32_t last_autoDrvExistReason_;

    // 缓存上一次的完整状态码(fullStateCode)，用于"变化才更新UI"
    uint32_t last_fullStateCode_;

    // 故障列表 UI 刷新限频：记录上一次刷新 UI 的时间（默认 0，保证首帧必定显示）
    ros::Time last_fault_display_time_;

};

}  // namespace gui

#endif /* gui_QNODE_HPP_ */
