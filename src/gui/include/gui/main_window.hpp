/**
 * @file /include/gui/main_window.hpp
 *
 * @brief Qt based gui for gui.
 *
 * @date November 2010
 **/
#ifndef gui_MAIN_WINDOW_H
#define gui_MAIN_WINDOW_H

/*****************************************************************************
** Includes
*****************************************************************************/
#include "stdlib.h"
//#include <QtGui/QMainWindow>
//#include <QtWidgets/QMainWindow>
#include "ui_main_window.h"
#include "qnode.hpp"

#include "addtopics.h"

//仪表盘头文件
#include "CCtrlDashBoard.h"

#include "QProcess"
#include <QStandardItemModel>
#include <QTreeWidgetItem>

#include <QComboBox>
#include <QSpinBox>
#include <QVariant>
#include <QHBoxLayout>
#include <QVBoxLayout>

#include <QLineEdit>
#include <QCheckBox>

#include <map>

//添加rviz
#include "qrviz.hpp"
#include <rviz/visualization_manager.h>
#include <rviz/render_panel.h>
#include <rviz/display.h>
#include <rviz/tool_manager.h>
#include <rviz/visualization_manager.h>
#include <rviz/render_panel.h>
#include <rviz/display.h>
#include <rviz/tool.h>

#include <decision/msg_Decision2UI.h>
#include <decision/msg_UI2Decision.h>
#include <obstacle_msg/mapping_status.h>
#include <mqtt/BrainCommand.h>


#include "std_msgs/String.h"



//添加图像视频传输
//#include <QImage>
//#include <QMutex>

/*****************************************************************************
** Namespace
*****************************************************************************/



namespace gui {


/*****************************************************************************
** Interface [MainWindow]
*****************************************************************************/
/**
 * @brief Qt central, all operations relating to the view part here.
 */
class MainWindow : public QMainWindow {
Q_OBJECT

public:
	MainWindow(int argc, char** argv, QWidget *parent = 0);
	~MainWindow();

    void ReadSettings(); // 读取界面已保存参数，待补充
    void WriteSettings(); // 写入界面所有参数，待补充
	void closeEvent(QCloseEvent *event); // Overloaded function
	void showNoMasterMessage();

    void initRviz();  //初始化RVIZ界面
    void initUis();  //初始化UI界面函数

public Q_SLOTS:
	/******************************************
	** Auto-connections (connectSlotsByName())
	*******************************************/
    void on_actionAbout_triggered();

    /******************************************
    ** Manual connections
    *******************************************/

//    //操作模式设置
    void slot_set_operate_mode();
//    //驾驶操作模式状态
    void slot_state_operate_transfer(QVariant variant);
      //故障状态显示0
    void slot_fault_state(int);
      //故障状态显示1
    void slot_fault_state1(int);
      //故障状态显示2
    void slot_fault_state2(int);
      //故障状态显示3
    void slot_fault_state3(int);
      //决策节点失联显示
    //void slot_fault_decision_node_loss(int);

      //决策行为状态显示
    //void slot_decision_state(int);
    //规划模式状态显示
    void slot_plan_mode_state(int);
    //驾驶模式状态显示
    void slot_drive_mode_state(int);
    //采集路点执行状态
    void slot_collect_traj_state(bool);
    //跟踪轨迹执行状态
    void slot_trace_traj_state(bool);
    //横向误差显示
    void slot_plan_info_state(float);
    //毫米波雷达状态显示
    void slot_radar_state(int,int,int,int);



    //决策信息
    void slot_MPControl_change(int,int,double,double,int,double,int);
    //CAN信息
    void slot_can_change1(int, int, double, double, int, int, int, int, int);
    void slot_can_change2(int, int, int, double, int, int, int, int);
    //void slot_can_change3(int, double, double, double, double, int, double);
//    //GPS信息
    void slot_gps_change(double,double,double,double,double,double,double,int,double,double,double);
    //感知障碍物数据
    void slot_perception_obstacle(double,double);
//    //采集路点按钮
    void waypoint_button_clicked();
//    //选择跟踪轨迹文件
    void choose_traj_file_slot();
    //选择路网文件
    void choose_roadnet_file_slot();
    //选择栅格地图文件
    //void choose_gridmap_file_slot();
    //void Display_Marker(bool enable);

    //路网路段跟踪按钮
    //void trace_loadnet_button_clicked();
//    //走到固定点按钮
    void trace_fixpoint_button_clicked();
//    //跟踪路点按钮
    //void trace_traj_button_clicked();
    //开始规划按钮
    void execute_plan_button_clicked();

    //感知开关按钮
    void perception_button_clicked();
    //紧急开关按钮
    void emergency_stop_button_clicked();
    //建图开关按钮
    void mapping_start_button_clicked();
    //tif转换开关按钮
    void tif_convert_button_clicked();
    //tif上传开关按钮
    void tif_upload_button_clicked();

//    //开始展示槽函数
    //void begin_show_slot();

//    //传输视频显示
    //void updateLogcamera();
    //void updateLogstring();
    //void updateLoggingView();
    void updateLoggingView();
    void updateLoggingView_1();
    void updateLoggingView_3();
    void updateLoggingView_5();
    //void displayCamera(const QImage& image);

private slots:


    void on_show_path_traj_clicked(bool checked);

    void on_show_actual_traj_clicked(bool checked);

private:
    Ui::MainWindowDesign ui; //界面的UI对象，创建项目时自动生成。
    QNode qnode;             //Qt中管理结点信息的对象，创建项目时自动生成。


    //传输视频图像
//    QImage qimage_;
//    mutable QMutex qimage_mutex_;

    void connections();
    int flag_task=1;
    int num_click = 0;
    int num1_click = 0;
    int num2_click = 0;

    int current_mode = 0;
    int file_choice_state = 0;

    int jump = 0;

    QString fileName;

    QRviz *map_rviz=NULL;

    //速度仪表盘变量
    CCtrlDashBoard *m_DashBoard_x;
    CCtrlDashBoard *m_DashBoard_y;

    QString master_url;
    QString host_url;

    AddTopics *addtopic_form = NULL;
    //存放rviz treewidget当前显示的控件及控件的父亲的地址
    QMap <QWidget*,QTreeWidgetItem *> widget_to_parentItem_map;
    //存放状态栏的对应关系 display名 状态item
    QMap <QString,QTreeWidgetItem *> tree_rviz_stues;
    //存放display的当前值 item名，参数名称和值
    QMap <QTreeWidgetItem*,QMap<QString,QString>> tree_rviz_values;

};

}  // namespace gui

#endif // gui_MAIN_WINDOW_H
