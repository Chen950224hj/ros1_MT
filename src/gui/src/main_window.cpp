/**
 * @file /src/main_window.cpp
 *
 * @brief Implementation for the qt gui.
 *
 * @date February 2011
 **/
/*****************************************************************************
** Includes
*****************************************************************************/

#include <QtGui>
#include <QMessageBox>
#include <QFileDialog>
#include <iostream>
#include "../include/gui/main_window.hpp"

/*****************************************************************************
** Namespaces
*****************************************************************************/

namespace gui {

using namespace Qt;


/*****************************************************************************
** Implementation [MainWindow]
*****************************************************************************/

MainWindow::MainWindow(int argc, char** argv, QWidget *parent)
	: QMainWindow(parent)
	, qnode(argc,argv)
{
    ui.setupUi(this); // Calling this incidentally connects all ui's triggers to on_...() callbacks in this class.

    initUis();   //初始化UI函数

    //QObject::connect(ui.actionAbout_Qt, SIGNAL(triggered(bool)), qApp, SLOT(aboutQt())); // qApp is a global variable for the application

    setWindowIcon(QIcon(":/images/icon.png"));
    //setWindowIcon(QIcon(":/images/concrete_trucker.png"));

    //setWindowIcon(QIcon("/home/nvidia/work/trucker_mixer_ws/resources/concrete_trucker.png"));
    //setWindowIcon(QIcon(QApplication::applicationDirPath()+"/resources/concrete_trucker.png"));


	ui.tab_manager->setCurrentIndex(0); // ensure the first tab is showing - qt-designer should have this already hardwired, but often loses it (settings?).
  ui.tab_manager->setStyleSheet("QTabWidget#tabWidget{background-color:rgb(83,86,90);}\
                                   QTabBar::tab{background-color:rgb(83,86,90);color:rgb(170,219,30);font:10pt '新宋体'}\
                                   QTabBar::tab::selected{background-color:rgb(170,219,30);color:rgb(83,86,90);font:10pt '新宋体'}");

  QObject::connect(&qnode, SIGNAL(rosShutdown()), this, SLOT(close()));
  //ui.tabWidget->setStyleSheet("QTabWidget#tabWidget{background-color:rgb(83,86,90);}\
                                   QTabBar::tab{background-color:rgb(83,86,90);color:rgb(170,219,30);font:10pt '新宋体'}\
                                   QTabBar::tab::selected{background-color:rgb(170,219,30);color:rgb(83,86,90);font:10pt '新宋体'}");


  /*********************
  ** Logging
  **********************/
  ui.view_logging->setModel(qnode.loggingModel());
  ui.view_logging_1->setModel(qnode.loggingModel_1());
  ui.view_logging_3->setModel(qnode.loggingModel_3());
  ui.view_logging_5->setModel(qnode.loggingModel_5());
  //QObject::connect(&qnode, SIGNAL(loggingUpdated()), this, SLOT(updateLoggingView()));

    /*********************
    ** Auto Start
    **********************/    

//    if ( ! qnode.init("http://192.168.181.131:11311/","192.168.181.131") ) {
//        showNoMasterMessage();
//    }
    if ( ! qnode.init("http://127.0.0.1:11311/","127.0.0.1") ) {
        showNoMasterMessage();
    }

    initRviz();


    connections(); //自定义信号与槽函数的连接

}

MainWindow::~MainWindow() {}

/*****************************************************************************
** Implementation [Slots]
*****************************************************************************/

void MainWindow::showNoMasterMessage() {
	QMessageBox msgBox;
	msgBox.setText("Couldn't find the ros master.");
	msgBox.exec();
    close();
}
/*****************************************************************************
** Implemenation [Slots][manually connected]
*****************************************************************************/
/**
 * This function is signalled by the underlying model. When the model changes,
 * this will drop the cursor down to the last line in the QListview to ensure
 * the user can always see the latest log message.
 */

/*****************************************************************************
** Implementation [Menu]
*****************************************************************************/
void MainWindow::on_actionAbout_triggered() {
    QMessageBox::about(this, tr("About ..."),tr("<h2>PACKAGE_NAME Test Program 0.10</h2><p>Copyright Yujin Robot</p><p>This package needs an about description.</p>"));
}

/*****************************************************************************
** Implementation [Configuration]
*****************************************************************************/

void MainWindow::ReadSettings() {

}

void MainWindow::WriteSettings() {

}


void MainWindow::closeEvent(QCloseEvent *event)
{
	QMainWindow::closeEvent(event);
}

//初始化UI函数
void MainWindow::initUis()
{
    QSettings settings("Qt-Ros Package", "gui");
    settings.setValue("master_url",QString("http://192.168.181.131:11311/"));
    settings.setValue("host_url",QString("192.168.181.131"));
//    settings.setValue("master_url",QString("http://127.0.0.1:11311/"));
//    settings.setValue("host_url",QString("127.0.0.1"));

    //settings.setValue("topic_name",ui.line_edit_topic->text());
    settings.setValue("use_environment_variables",false);
    settings.setValue("geometry", saveGeometry());
    settings.setValue("windowState", saveState());
    settings.setValue("remember_settings",false);

     //treeWidget_rviz 界面设置
     ui.treeWidget_rviz->setWindowTitle("Displays");
     ui.treeWidget_rviz->setWindowIcon(QIcon("://images/options.png"));

     //header 设置
     ui.treeWidget_rviz->setHeaderHidden(true);
     ui.treeWidget_rviz->setHeaderLabels(QStringList()<<"key"<<"value");

     //添加Global options
     QTreeWidgetItem *Global=new QTreeWidgetItem(QStringList()<<"Global Options");
     Global->setIcon(0,QIcon("://images/options.png"));

     QTreeWidgetItem* FixedFrame=new QTreeWidgetItem(QStringList()<<"Fixed Frame");
     Global->addChild(FixedFrame);

     ui.treeWidget_rviz->addTopLevelItem(Global);
     Global->setExpanded(true);

     //添加combox控件
     QComboBox *frame=new QComboBox();
     //frame->addItem("map");
     frame->addItem("map");


     frame->setEditable(true);
     frame->setMaximumWidth(150);
     ui.treeWidget_rviz->setItemWidget(FixedFrame,1,frame);


     QTreeWidgetItem* bcolor=new QTreeWidgetItem(QStringList()<<"Background Color");
     Global->addChild(bcolor);
     //添加lineedit控件
     QLineEdit *colorval=new QLineEdit("48;48;48");
     colorval->setMaximumWidth(150);
     ui.treeWidget_rviz->setItemWidget(bcolor,1,colorval);

     QSpinBox *framerateval=new QSpinBox();
     framerateval->setStyleSheet("border:none");
     framerateval->setMaximumWidth(150);
     framerateval->setRange(10,50);
     framerateval->setValue(30);
     QTreeWidgetItem* framerate=new QTreeWidgetItem(QStringList()<<"Frame Rate");
     Global->addChild(framerate);
     ui.treeWidget_rviz->setItemWidget(framerate,1,framerateval);

     //添加grid
     QTreeWidgetItem *Grid=new QTreeWidgetItem(QStringList()<<"Grid");
     Grid->setIcon(0,QIcon("://images/grid.png"));

     ui.treeWidget_rviz->addTopLevelItem(Grid);
     Grid->setExpanded(true);
     QCheckBox* gridcheck=new QCheckBox;
     gridcheck->setChecked(true);
     ui.treeWidget_rviz->setItemWidget(Grid,1,gridcheck);

     QTreeWidgetItem *Grid_Status=new QTreeWidgetItem(QStringList()<<"Statue:");
     Grid_Status->setIcon(0,QIcon("://images/ok.png"));
     Grid->addChild(Grid_Status);
     QLabel *Grid_Status_Value=new QLabel("ok");
     Grid_Status_Value->setMaximumWidth(150);
     ui.treeWidget_rviz->setItemWidget(Grid_Status,1,Grid_Status_Value);

     QTreeWidgetItem* Reference_Frame=new QTreeWidgetItem(QStringList()<<"Reference Frame");
     QComboBox* Reference_Frame_Value=new QComboBox();
     Grid->addChild(Reference_Frame);
     Reference_Frame_Value->setMaximumWidth(150);
     Reference_Frame_Value->setEditable(true);
     Reference_Frame_Value->addItem("<Fixed Frame>");
     ui.treeWidget_rviz->setItemWidget(Reference_Frame,1,Reference_Frame_Value);

     QTreeWidgetItem* Plan_Cell_Count=new QTreeWidgetItem(QStringList()<<"Plan Cell Count");
     Grid->addChild(Plan_Cell_Count);
     QSpinBox* Plan_Cell_Count_Value=new QSpinBox();

     Plan_Cell_Count_Value->setMaximumWidth(150);
     Plan_Cell_Count_Value->setRange(1,100);
     Plan_Cell_Count_Value->setValue(10);
     ui.treeWidget_rviz->setItemWidget(Plan_Cell_Count,1,Plan_Cell_Count_Value);

     QTreeWidgetItem* Grid_Color=new QTreeWidgetItem(QStringList()<<"Color");
     QLineEdit* Grid_Color_Value=new QLineEdit();
     Grid_Color_Value->setMaximumWidth(150);
     Grid->addChild(Grid_Color);

     Grid_Color_Value->setText("160;160;160");
     ui.treeWidget_rviz->setItemWidget(Grid_Color,1,Grid_Color_Value);

     ROS_INFO("ZL-DQ-KK-118EV-MiningTruck-000-Gui-0.1.0");// 20261014  20261106 20261116
     //添加RobotModel
     //QTreeWidgetItem *Grid=new QTreeWidgetItem(QStringList()<<"RobotModel");
}

void MainWindow::initRviz()
{
    QSettings settings("cyrobot_monitor","Displays");
    bool Navigation_enable= settings.value("Navigation/enable",bool(true)).toBool();
    QString GlobalMap_topic = settings.value("Navigation/GlobalMap/topic",QString("/move_base/global_costmap/costmap")).toString();
    QString GlobalMap_paln = settings.value("Navigation/GlobalPlan/topic",QString("/move_base/NavfnROS/plan")).toString();
    QString LocalMap_topic = settings.value("Navigation/LocalMap/topic",QString("/move_base/local_costmap/costmap")).toString();
    QString LocalMap_plan = settings.value("Navigation/LocalPlan/topic",QString("/move_base/DWAPlannerROS/local_plan")).toString();


    map_rviz=new QRviz(ui.verticalLayout_build_map,"qrviz");
    QComboBox *Global_op = (QComboBox *) ui.treeWidget_rviz->itemWidget(ui.treeWidget_rviz->topLevelItem(0)->child(0),1);
    QString Reference_text=Global_op->currentText();
    //map_rviz->Display_Grid(true,Reference_text,10,QColor(83,86,90));
    map_rviz->SetGlobalOptions("/map",QColor(83,86,90),30);   //map   //base_link //truck_1/base_footprint
    map_rviz->Display_RobotModel(true);
    map_rviz->Display_Marker(true);
    map_rviz->Display_Marker_1(true);
    map_rviz->Display_Marker_2(true);
    map_rviz->Display_Marker_3(true);
    map_rviz->Display_Marker_4(true);
    map_rviz->Display_Marker_5(true);
    map_rviz->Display_Marker_56(true);
    map_rviz->Display_Marker_57(true);
    map_rviz->Display_Marker_58(true);


    map_rviz->Display_Marker_6(true);
    // /xsj/obstacle/vehicle_obstacles
    map_rviz->Display_Marker_arr(true);
    map_rviz->Display_Marker_hybrid_obs(true);
    map_rviz->Display_Marker_arr_path(true);

    map_rviz->Display_Map(true,"/map", 100, "costmap");
    map_rviz->Display_Navigate(Navigation_enable,GlobalMap_topic,GlobalMap_paln,LocalMap_topic,LocalMap_plan);
    //map_rviz->Display_Marker(bool(true));
    map_rviz->Display_plan_traj(true,"/xsj/planning/hybridastar/op_traj");
    map_rviz->Display_plan_traj_1(true,"/planTrack");//地图边界和路网显示
    map_rviz->Display_plan_traj_2(true,"planTrack_1");
    map_rviz->Display_plan_traj_3(true,"planTrack_2");
    map_rviz->Display_plan_traj_4(true,"planTrack_3");
    map_rviz->Display_plan_traj_5(true,"planTrack_4");
    map_rviz->Display_plan_traj_6(true,"planTrack_5");
    map_rviz->Display_plan_traj_06(true,"planTrack_6");
    map_rviz->Display_plan_traj_07(true,"planTrack_7");

    map_rviz->Display_plan_traj_7(true,"/other_path_1");
    map_rviz->Display_plan_traj_8(true,"/other_path_2"); ///run_global_plan/other_path_3
    map_rviz->Display_plan_traj_10(true,"/other_path_3");

    map_rviz->Display_plan_traj_9(true,"/xsj/planning/dynamic_waypoints_vis");

    //map_rviz->Display_LaserScan(true,"/scan_lv");
    map_rviz->Display_PointCloud2(true,"/obstacle_cloud_cluster");
}


//自定义信号与槽函数的连接
void MainWindow::connections()
{
//    //操作模式设置
    connect(ui.operate_cab, SIGNAL(clicked(bool)),this, SLOT(slot_set_operate_mode()));   //切换本地手动
    connect(ui.operate_auto, SIGNAL(clicked(bool)),this,SLOT(slot_set_operate_mode()));    //切换本地自动
    connect(ui.operate_simulate, SIGNAL(clicked(bool)),this,SLOT(slot_set_operate_mode()));    //切换仿真模式
//    //操作模式状态显示
    connect(&qnode,SIGNAL(state_operate_transfer(QVariant)),this,SLOT(slot_state_operate_transfer(QVariant)));
    //故障状态显示0
    //connect(&qnode,SIGNAL(fault_state(int)),this,SLOT(slot_fault_state(int)));
    //故障状态显示1
    //connect(&qnode,SIGNAL(fault_state1(int)),this,SLOT(slot_fault_state1(int)));
    //故障状态显示2
    //connect(&qnode,SIGNAL(fault_state2(int)),this,SLOT(slot_fault_state2(int)));
    //故障状态显示3
    //connect(&qnode,SIGNAL(fault_state3(int)),this,SLOT(slot_fault_state3(int)));
    //决策节点失联信号显示
    //connect(&qnode,SIGNAL(fault_decision_node_loss(int)),this,SLOT(slot_fault_decision_node_loss(int)));


    //决策行为状态显示
    //connect(&qnode,SIGNAL(decision_state(int)),this,SLOT(slot_decision_state(int)));
    //规划模式状态显示
    //connect(&qnode,SIGNAL(plan_mode_state(int)),this,SLOT(slot_plan_mode_state(int)));
    //驾驶模式状态显示
    //connect(&qnode,SIGNAL(drive_mode_state(int)),this,SLOT(slot_drive_mode_state(int)));
    //采集路点执行状态
    //connect(&qnode,SIGNAL(collect_traj_state(bool)),this,SLOT(slot_collect_traj_state(bool)));
    //跟踪轨迹执行状态
    //connect(&qnode,SIGNAL(trace_traj_state(bool)),this,SLOT(slot_trace_traj_state(bool)));
    //plan横向误差显示
    connect(&qnode,SIGNAL(plan_info_state(float)),this,SLOT(slot_plan_info_state(float)));
    //毫米波雷达状态显示
    connect(&qnode,SIGNAL(radar_state(int,int,int,int)),this,SLOT(slot_radar_state(int,int,int,int)));

    //决策信息信号
    connect(&qnode, SIGNAL(mpcValue(int,int,double,double,int,double,int)),this, SLOT(slot_MPControl_change(int,int,double,double,int,double,int)));
    //CAN信息信号
    connect(&qnode, SIGNAL(canValue1(int, int, double, double, int, int, int, int, int)),this, SLOT(slot_can_change1(int, int, double, double, int, int, int, int, int)));
    connect(&qnode, SIGNAL(canValue2(int, int, int, double, int, int, int, int)),this, SLOT(slot_can_change2(int, int, int, double, int, int, int, int)));
    //connect(&qnode, SIGNAL(canValue3(int, double, double, double, double, int, double)),this, SLOT(slot_can_change3(int, double, double, double, double, int, double)));
    //GPS信息信号
    connect(&qnode, SIGNAL(gpsValue(double,double,double,double,double,double,double,int,double,double,double)),this, SLOT(slot_gps_change(double,double,double,double,double,double,double,int,double,double,double)));
    //感知障碍物距离
    connect(&qnode, SIGNAL(perceptionData(double,double)),this, SLOT(slot_perception_obstacle(double,double)));
    //人工采集路点按钮
    connect(ui.waypoints_button, SIGNAL(toggled(bool)),this,SLOT(waypoint_button_clicked()));

    //跟踪路点按钮-轨迹文件
    //connect(ui.trace_traj_button, SIGNAL(toggled(bool)),this,SLOT(trace_traj_button_clicked()));
    //路网路段跟踪按钮
    //connect(ui.trace_loadnet_button, SIGNAL(toggled(bool)),this,SLOT(trace_loadnet_button_clicked()));
    connect(ui.execute_plan_button, SIGNAL(toggled(bool)),this,SLOT(execute_plan_button_clicked()));
    //走到固定点按钮-珊格地图
    connect(ui.trace_fixpoint_button, SIGNAL(clicked(bool)),this,SLOT(trace_fixpoint_button_clicked()));

    //    //选择跟踪的轨迹文件->轨迹跟踪
    connect(ui.choose_traj_file, SIGNAL(clicked(bool)),this,SLOT(choose_traj_file_slot()));
    //选择路网路段跟踪文件->路段跟踪
    connect(ui.choose_roadnet_file, SIGNAL(clicked(bool)),this,SLOT(choose_roadnet_file_slot()));

    //感知开关按钮
    connect(ui.perception_button, SIGNAL(toggled(bool)),this,SLOT(perception_button_clicked()));
    //建图开关按钮
    connect(ui.mapping_start_button, SIGNAL(toggled(bool)),this,SLOT(mapping_start_button_clicked()));
    //tif转换开关按钮
    connect(ui.tif_convert_button, SIGNAL(toggled(bool)),this,SLOT(tif_convert_button_clicked()));
    //tif上传开关按钮
    connect(ui.tif_upload_button, SIGNAL(toggled(bool)),this,SLOT(tif_upload_button_clicked()));
    //紧急停车开关按钮
    connect(ui.emergency_stop_button, SIGNAL(toggled(bool)),this,SLOT(emergency_stop_button_clicked()));


    //传输视频图像信号
    //connect(&qnode,SIGNAL(loggingstring()),this,SLOT(updateLogstring()));
    connect(&qnode, SIGNAL(loggingUpdated()), this, SLOT(updateLoggingView()));
    connect(&qnode, SIGNAL(loggingUpdated_1()), this, SLOT(updateLoggingView_1()));
    connect(&qnode, SIGNAL(loggingUpdated_5()), this, SLOT(updateLoggingView_5()));
    //connect(&qnode,SIGNAL(loggingCamera()),this,SLOT(updateLogcamera()));
}

//操作模式设置
void MainWindow::slot_set_operate_mode()
{
    int changed;
    decision::msg_UI2Decision msg;
    if (ui.operate_cab->isChecked()){   //0人工驾驶
        if (current_mode != 0)    //判断模式是否切换
            changed = 1;
        else
            changed = 0;
        current_mode = 0;
    }
    else if (ui.operate_auto->isChecked()){   //1自动驾驶
        if (current_mode != 1)    //判断模式是否切换
            changed = 1;
        else
            changed = 0;
        current_mode = 1;
    }
    else if (ui.operate_simulate->isChecked()){    //4仿真模式
        if (current_mode != 4)    //判断模式是否切换
            changed = 1;
        else
            changed = 0;
        current_mode = 4;
    }
    if (changed){
        ui.waypoints_button->setChecked(0);//未选中
        //ui.trace_traj_button->setChecked(0);
        //ui.trace_loadnet_button->setChecked(0);
        //ui.trace_fixpoint_button->setChecked(0);//execute_plan_button
        ui.execute_plan_button->setChecked(0);

        //ui.begin_show->setChecked(0);
        printf("人工UI点击切换，模式变化时\n");
    }

    if (ui.local_empty_mode->isChecked()){
        msg.load_status = 1;
        ui.label_local_empty_mode->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
        ui.label_local_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.label_schedule_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    else if (ui.local_heavy_mode->isChecked()){
        msg.load_status = 2;
        ui.label_local_empty_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.label_local_heavy_mode->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
        ui.label_schedule_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    else if (ui.schedule_heavy_mode->isChecked()){
        msg.load_status = 0;
        ui.label_local_empty_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.label_local_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.label_schedule_heavy_mode->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }

    msg.drive_mode_cmd = current_mode;
    msg.collect_traj_cmd = ui.waypoints_button->isChecked();
    //msg.trace_traj_cmd = ui.trace_traj_button->isChecked();
    msg.trace_traj_cmd = ui.execute_plan_button->isChecked();
    //msg.trace_fixpoint_cmd = ui.trace_fixpoint_button->isChecked();
    msg.plan_mode_cmd = ui.trace_fixpoint_button->isChecked();                                                          // // //

    qnode.set_operate_mode(msg);
}

// //决策反馈回来的模式状态显示及逻辑
void MainWindow::slot_state_operate_transfer(QVariant variant)
{
    decision::msg_Decision2UI msg = variant.value<decision::msg_Decision2UI>();
//    printf("operate_state.drive_mode_state=%d/n",msg.drive_mode_state);
    // decision::msg_UI2Decision 驾驶模式;
    if (msg.drive_mode_state == 0){   //人工驾驶状态
        ui.operate_cab->setStyleSheet("QRadioButton{background-color:rgb(255,0,0);}");//QLabel
        ui.operate_auto->setStyleSheet("QRadioButton{background-color:rgb(83,86,90);}");
        ui.operate_remote_manual->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.operate_remote_auto->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.operate_simulate->setStyleSheet("QRadioButton{background-color:rgb(83,86,90);}");
        ui.waypoints_button->setEnabled(1);   //"开始采集"按钮使能，“开始跟踪”和“走到固定点”按钮失效
        //ui.trace_traj_button->setEnabled(0);
        //ui.trace_fixpoint_button->setEnabled(0);
        ui.execute_plan_button->setEnabled(0);
        current_mode = 0;
        // msg1.drive_mode_cmd = current_mode;     //将当前状态返回给决策20240604
        // qnode.set_operate_mode(msg1);
        if (ui.operate_cab->isChecked() == 0){   //如果当前UI为非人工驾驶模式，而决策返回的是人工驾驶模式，判断为模式已切换
            jump = 1;
            ui.waypoints_button->setChecked(0);   //所有自动驾驶功能按钮弹起
            //ui.trace_traj_button->setChecked(0);
            //ui.trace_fixpoint_button->setChecked(0);
            ui.execute_plan_button->setChecked(0);
            printf("返回状态模式切换0\n");
            ui.operate_cab->setChecked(1);  //强制切换radio的checked状态
        }
    }
    else if (msg.drive_mode_state == 1){   //本地自动驾驶状态
        current_mode = 1;
        ui.operate_cab->setStyleSheet("QRadioButton{background-color:rgb(83,86,90);}");
        ui.operate_auto->setStyleSheet("QRadioButton{background-color:rgb(255,0,0);}");
        ui.operate_remote_manual->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.operate_remote_auto->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.operate_simulate->setStyleSheet("QRadioButton{background-color:rgb(83,86,90);}");
        ui.waypoints_button->setEnabled(0);   //"开始采集"按钮失效，“开始跟踪”和“走到固定点”按钮使能
        //ui.trace_traj_button->setEnabled(1);
        //ui.trace_fixpoint_button->setEnabled(1);
        ui.execute_plan_button->setEnabled(1);
        if (ui.operate_auto->isChecked() == 0){   //如果当前UI为非自动驾驶模式，而决策返回的是自动驾驶模式，判断为模式已切换
            jump = 1;
            ui.waypoints_button->setChecked(0);   //所有自动驾驶功能按钮弹起
            //ui.trace_traj_button->setChecked(0);
            //ui.trace_fixpoint_button->setChecked(0);
            ui.execute_plan_button->setChecked(0);
            printf("返回状态模式切换1\n");
            ui.operate_auto->setChecked(1);   //强制切换radio的checked状态
        }
    }
    else if (msg.drive_mode_state == 2){    //远程手动状态
        current_mode = 2;
        ui.operate_cab->setStyleSheet("QRadioButton{background-color:rgb(83,86,90);}");
        ui.operate_auto->setStyleSheet("QRadioButton{background-color:rgb(83,86,90);}");
        ui.operate_remote_manual->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
        ui.operate_remote_auto->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.operate_simulate->setStyleSheet("QRadioButton{background-color:rgb(83,86,90);}");
        //远程状态，按钮逻辑如何，待添加
        ui.waypoints_button->setEnabled(0);
        //ui.trace_traj_button->setEnabled(0);
        //ui.trace_fixpoint_button->setEnabled(0);
        ui.execute_plan_button->setEnabled(0);
        //ui.begin_show->setEnabled(0);

        /*if (ui.operate_remote->isChecked() == 0){   //如果当前UI为非远程驾驶模式，而决策返回的是远程驾驶模式，判断为模式已切换
            jump = 1;
            ui.waypoints_button->setChecked(0);   //所有自动驾驶功能按钮弹起
            ui.trace_traj_button->setChecked(0);
            ui.trace_fixpoint_button->setChecked(0);

            ui.operate_remote->setChecked(1);   //强制切换radio的checked状态
        }*/

    }
    else if (msg.drive_mode_state == 3){    //远程自动状态
        current_mode = 3;
        ui.operate_cab->setStyleSheet("QRadioButton{background-color:rgb(83,86,90);}");
        ui.operate_auto->setStyleSheet("QRadioButton{background-color:rgb(83,86,90);}");
        ui.operate_remote_manual->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.operate_remote_auto->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
        ui.operate_simulate->setStyleSheet("QRadioButton{background-color:rgb(83,86,90);}");
    }
    else if (msg.drive_mode_state == 4){    //仿真状态
        current_mode = 4;
        ui.operate_cab->setStyleSheet("QRadioButton{background-color:rgb(83,86,90);}");
        ui.operate_auto->setStyleSheet("QRadioButton{background-color:rgb(83,86,90);}");
        ui.operate_remote_manual->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.operate_remote_auto->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.operate_simulate->setStyleSheet("QRadioButton{background-color:rgb(255,0,0);}");

        ui.waypoints_button->setEnabled(1);
        //ui.trace_traj_button->setEnabled(1);
        //ui.trace_fixpoint_button->setEnabled(1);
        ui.execute_plan_button->setEnabled(1);

        ui.operate_simulate->setChecked(1);   //强制切换radio的checked状态

    }

    else{
        ui.operate_cab->setStyleSheet("QRadioButton{background-color:rgb(83,86,90);}");
        ui.operate_auto->setStyleSheet("QRadioButton{background-color:rgb(83,86,90);}");
        ui.operate_remote_manual->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.operate_remote_auto->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.operate_simulate->setStyleSheet("QRadioButton{background-color:rgb(83,86,90);}");
        ui.waypoints_button->setEnabled(0);
        //ui.trace_traj_button->setEnabled(0);
        //ui.trace_fixpoint_button->setEnabled(0);
        ui.execute_plan_button->setEnabled(0);
    }

    int state;
    // decision::msg_UI2Decision 车辆1级故障（不停车）
//    state = msg.vehicleLevel1FaultCode;
//    if((state & 0x01) == 1){
//        ui.label_TCU_error->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
//    }
//    else{
//        ui.label_TCU_error->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
//    }

    // decision::msg_UI2Decision 系统1级故障（不停车）
//    state = msg.systemLevel1FaultCode;
//    if((state & 0x01) == 1){
//        ui.label_gui_node_lost->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
//    }
//    else{
//        ui.label_gui_node_lost->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
//    }

    //决策行为状态显示
    state = msg.action_state;
    if(state == 1){
        ui.label_deision_state1->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state1->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 2){
        ui.label_deision_state2->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state2->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 3){
        ui.label_deision_state3->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state3->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 4){
        ui.label_deision_state4->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state4->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 5){
        ui.label_deision_state5->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state5->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 6){
        ui.label_deision_state6->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state6->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 7){
        ui.label_deision_state7->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state7->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 8){
        ui.label_deision_state8->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state8->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 9){
        ui.label_deision_state9->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state9->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 10){
        ui.label_deision_state10->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state10->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 11){
        ui.label_deision_state11->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state11->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 12){
        ui.label_deision_state12->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state12->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 13){
        ui.label_deision_state13->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state13->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 14){
        ui.label_deision_state14->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state14->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 15){
        ui.label_deision_state15->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state15->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 16){
        ui.label_deision_state16->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state16->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 17){
        ui.label_deision_state17->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state17->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 18){
        ui.label_deision_state18->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state18->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 19){
        ui.label_deision_state19->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state19->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 20){
        ui.label_deision_state20->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state20->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 21){
        ui.label_deision_state21->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state21->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 22){
        ui.label_deision_state22->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state22->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 23){
        ui.label_deision_state23->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_deision_state23->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }


    //驾驶模式状态显示
    state = msg.drive_mode_state;
    if(state == 0){
        ui.label_hand_drive->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_hand_drive->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 1){
        ui.label_auto_drive->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_auto_drive->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 2){
        ui.label_remote_hand_drive->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_remote_hand_drive->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 3){
        ui.label_remote_auto_drive->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_remote_auto_drive->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state == 4){
        ui.label_simulation_drive->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else{
        ui.label_simulation_drive->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }

    //采集路点执行状态
    bool state1;
    state1 = msg.collect_traj_state;
    if(state1 == true){
        ui.label_waypoint_execute->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    else {
        ui.label_waypoint_execute->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state1 == false){
        ui.label_waypoint_unexecuted->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }else {
        ui.label_waypoint_unexecuted->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }

    //跟踪轨迹执行状态
 
    state1 = msg.trace_traj_state;
    if(state1 == true){
        ui.label_traj_execute->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }else {
        ui.label_traj_execute->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(state1 == false){
        ui.label_traj_unexecuted->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }else {
        ui.label_traj_unexecuted->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }


}
//选择轨迹文件
void MainWindow::choose_traj_file_slot()
{
    //QFileDialog *p = new QFileDialog();
    //p->setOption(QFileDialog::DontUseNativeDialog, true);
    //p->show();
    file_choice_state = 1;
    fileName = QFileDialog::getOpenFileName(this, tr("打开文件"),"./");
    if (!fileName.isEmpty()){
        ui.ui_local_traj_name->setText(fileName);

        //filename1 = fileName.toStdString.c_str();
        //printf("file is %s", fileName.toStdString().c_str());
    }
    qnode.Set_track(fileName);
}
//选择路网文件
void MainWindow::choose_roadnet_file_slot()
{
    //QFileDialog *p = new QFileDialog();
    //p->setOption(QFileDialog::DontUseNativeDialog, true);
    //p->show();
    file_choice_state = 2;
    fileName = QFileDialog::getOpenFileName(this, tr("打开文件"),"./");
    if (!fileName.isEmpty()){
        ui.ui_roadnet_traj_name->setText(fileName);

        //filename1 = fileName.toStdString.c_str();
        //printf("file is %s", fileName.toStdString().c_str());
    }
    qnode.Set_track(fileName);
}
/*
//选择栅格地图文件
void MainWindow::choose_gridmap_file_slot()
{
    //QFileDialog *p = new QFileDialog();
    //p->setOption(QFileDialog::DontUseNativeDialog, true);
    //p->show();
    fileName = QFileDialog::getOpenFileName(this, tr("打开文件"),"./");
    if (!fileName.isEmpty()){
        ui.ui_gridmap_traj_name->setText(fileName);

        //filename1 = fileName.toStdString.c_str();
        //printf("file is %s", fileName.toStdString().c_str());
    }
    qnode.Set_track(fileName);
}
*/
//显示铲斗轨迹值   生成轨迹点按钮
//void MainWindow::slot_show_bucket_traj()
//{

//}

//刷新决策信息值
void MainWindow::slot_MPControl_change(int x,int y,double z,double w,int r,double s,int t)
{
    //更新ui显示
    ui.IPC_VehMode->setText(QString::number(x));
    ui.TargetGear->setText(QString::number(y));
    ui.TargetThrottle->setText(QString::number(z));
    ui.TargetCurverature->setText(QString::number(w));
    ui.Parkcmd->setText(QString::number(r));
    ui.TargetDec->setText(QString::number(s));
    ui.auto_driving_enable->setText(QString::number(t));
}

//刷新CAN信息值
void MainWindow::slot_can_change1(int x, int y, double z, double w, int r, int s, int t, int u, int v)
{
    //更新ui显示
    ui.ui_drive_mode->setText(QString::number(x));
    ui.ui_ActualGear->setText(QString::number(y));
    ui.ui_ActualSpeed->setText(QString::number(z));
    ui.ui_ActualCurverature->setText(QString::number(w));
    ui.ui_EHI_Operation_State->setText(QString::number(r));
    ui.ui_ADCU_KeyOnSta->setText(QString::number(s));
    ui.ui_THCU_LiveCnt->setText(QString::number(t));
    ui.ui_park_status->setText(QString::number(u));
    ui.ui_PTO_status->setText(QString::number(v));
}

void MainWindow::slot_can_change2(int x, int y, int z, double w, int r, int s, int t, int u)
{
    //更新ui显示
    ui.ui_wagon_status->setText(QString::number(x));
    ui.ui_foundation_brake->setText(QString::number(y));
    ui.ui_live_count->setText(QString::number(z));
    ui.auto_ADCU_ActAccPedPos->setText(QString::number(w));
    ui.auto_drive_ready->setText(QString::number(r));
    ui.ui_ADCU_EmergStopSwSta->setText(QString::number(s));
    ui.ui_vehicle_in_press_button_feedback->setText(QString::number(t));
    ui.ui_vehicle_out_press_button_feedback->setText(QString::number(u));
}

//void MainWindow::slot_can_change3(int x, double y, double z, double w, double r, int s, double t)
//{
//    //更新ui显示
//    ui.ui_Objects_ID->setText(QString::number(x));
//    ui.ui_Objects_DistLong->setText(QString::number(y));
//    ui.ui_Objects_DistLat->setText(QString::number(z));
//    ui.ui_Objects_VrelLong->setText(QString::number(w));
//    ui.ui_Objects_VrelLat->setText(QString::number(r));
//    ui.ui_Objects_DynProp->setText(QString::number(s));
//    ui.ui_Objects_RCS->setText(QString::number(t));
//}

//刷新GPS信息值
void MainWindow::slot_gps_change(double heading, double roll, double pitch, double x, double y, double z, double vel, int state, double acc_x, double acc_y, double acc_z)
{
    //更新ui显示
    ui.gps_x->setText(QString::number(x,'g',16));
    ui.gps_y->setText(QString::number(y,'g',16));
    ui.gps_actual_vel->setText(QString::number(vel));
    ui.gps_heading->setText(QString::number(heading));
    ui.x_acc->setText(QString::number(acc_x));
    ui.y_acc->setText(QString::number(acc_y));
    ui.z_acc->setText(QString::number(acc_z));
    ui.position_quality->setText(QString::number(state));
}

void MainWindow::slot_perception_obstacle(double x,double y)
{
    //更新ui显示
    ui.perception_obstacle_distance->setText(QString::number(x));
    ui.perception_obstacle_velocity->setText(QString::number(y));
}


//人工采集路点
void MainWindow::waypoint_button_clicked()
{
     QString name;
    //0为关闭录点，１为启动录点
    decision::msg_UI2Decision collect_waypoint_msg;
    collect_waypoint_msg.drive_mode_cmd = current_mode;
    collect_waypoint_msg.collect_traj_name = ui.traj_name_label->text().toStdString();
    if (ui.waypoints_button->isChecked()){
        collect_waypoint_msg.collect_traj_cmd = 1;
    }
    else{
        collect_waypoint_msg.collect_traj_cmd = 0;
    }
    printf("点击采集按钮\n");
    qnode.Set_plan_waypoint(collect_waypoint_msg);
}

//感知开关打开
void MainWindow::perception_button_clicked()
{
    decision::msg_UI2Decision perception_msg;

    if (ui.operate_cab->isChecked() ==  1)
        perception_msg.drive_mode_cmd = 0;
    else if (ui.operate_auto->isChecked() ==  1)
        perception_msg.drive_mode_cmd = 1;
    //else if (ui.operate_remote_manual->isChecked() ==  1)
    //    perception_msg.drive_mode_cmd = 2;
    //else if (ui.operate_remote_auto->isChecked() ==  1)
    //    perception_msg.drive_mode_cmd = 3;
    else if (ui.operate_simulate->isChecked() ==  1)
        perception_msg.drive_mode_cmd = 4;

    if (ui.perception_button->isChecked()){
        perception_msg.percept_switch = 1;
        ui.perception_button->setStyleSheet("QPushButton{background-color:rgb(255,0,0);}");
    }
    else{
        perception_msg.percept_switch = 0;
        ui.perception_button->setStyleSheet("QPushButton{background-color:rgb(83,86,90);}");
    }
    printf("点击感知开关按钮\n");
    qnode.Set_perception_switch(perception_msg);
}

//急停开关打开
void MainWindow::emergency_stop_button_clicked()
{
    mqtt::BrainCommand braincommand_msg;

    if (ui.emergency_stop_button->isChecked()){
        ui.emergency_stop_button->setStyleSheet("QPushButton{background-color:rgb(255,0,0);}");
        braincommand_msg.action = 3;
    }
    else{
        ui.emergency_stop_button->setStyleSheet("QPushButton{background-color:rgb(83,86,90);}");
        braincommand_msg.action = 0;
    }
    printf("点击紧急停止开关按钮\n");
    qnode.Set_Brain_command(braincommand_msg);
}

//建图开关打开
void MainWindow::mapping_start_button_clicked()
{
    obstacle_msg::mapping_status mapping_status_msg;
    if (ui.mapping_start_button->isChecked()){
        mapping_status_msg.is_mapping_start = 1;
        ui.mapping_start_button->setStyleSheet("QPushButton{background-color:rgb(255,0,0);}");
    }
    else{
        mapping_status_msg.is_mapping_start = 0;
        ui.mapping_start_button->setStyleSheet("QPushButton{background-color:rgb(83,86,90);}");
    }
    printf("点击建图开关按钮\n");
    qnode.Set_mapping_start_switch(mapping_status_msg);
}
//tif转换开关打开
void MainWindow::tif_convert_button_clicked()
{
    obstacle_msg::mapping_status tif_convert_msg;
    if (ui.tif_convert_button->isChecked()){
        tif_convert_msg.tif_convert = 1;
        ui.tif_convert_button->setStyleSheet("QPushButton{background-color:rgb(255,0,0);}");
    }
    else{
        tif_convert_msg.tif_convert = 0;
        ui.tif_convert_button->setStyleSheet("QPushButton{background-color:rgb(83,86,90);}");
    }
    printf("点击tif转换开关按钮\n");
    qnode.Set_tif_convert_switch(tif_convert_msg);
}
//tif上传开关打开
void MainWindow::tif_upload_button_clicked()
{
    obstacle_msg::mapping_status tif_upload_msg;
    if (ui.tif_upload_button->isChecked()){
        //tif_upload_msg.tif_uploading = 1;
        ui.tif_upload_button->setStyleSheet("QPushButton{background-color:rgb(255,0,0);}");
    }
    else{
        //tif_upload_msg.tif_uploading = 0;
        ui.tif_upload_button->setStyleSheet("QPushButton{background-color:rgb(83,86,90);}");
    }
    printf("点击tif上传开关按钮\n");
    qnode.Set_tif_upload_switch(tif_upload_msg);
}
/*
//跟踪路点-轨迹文件
void MainWindow::trace_traj_button_clicked()
{
    //1为开始跟踪，0为跟踪结束副
    decision::msg_UI2Decision trace_waypoint_msg;
    trace_waypoint_msg.drive_mode_cmd = current_mode;
    trace_waypoint_msg.forward_limit_speed = ui.ui_forward_limit_speed->text().toDouble();
    trace_waypoint_msg.backward_limit_speed = ui.ui_backward_limit_speed->text().toDouble();
    trace_waypoint_msg.traj_speed = ui.ui_traj_speed->text().toDouble();
    //trace_waypoint_msg.trace_traj_name = fileName.toStdString();
    trace_waypoint_msg.local_traj_name = fileName.toStdString();

    if (ui.trace_traj_button->isChecked()){
        trace_waypoint_msg.trace_traj_cmd = 1;
        trace_waypoint_msg.plan_mode_cmd = 3;    //UI轨迹文件规划
    }
    else{
        trace_waypoint_msg.trace_traj_cmd = 0;
        trace_waypoint_msg.plan_mode_cmd = 0;
    }
    if (ui.trace_traj_button->isChecked() == 0 && jump == 1){
        jump = 0;
        printf("开始跟踪按钮弹起，但话题不发送\n");

    }
    else{
        qnode.Set_trace_waypoint(trace_waypoint_msg);
        printf("button checked is %d jump is %d\n",ui.trace_traj_button->isChecked(),jump);
        printf("开始跟踪按钮,话题发送\n");
    }
}
*/

/*
//跟踪路网路段
void MainWindow::trace_loadnet_button_clicked()
{
    //1为开始跟踪，0为跟踪结束
    decision::msg_UI2Decision trace_loadnet_msg;
    trace_loadnet_msg.drive_mode_cmd = current_mode;
    trace_loadnet_msg.forward_limit_speed = ui.ui_forward_limit_speed->text().toDouble();
    trace_loadnet_msg.backward_limit_speed = ui.ui_backward_limit_speed->text().toDouble();
    trace_loadnet_msg.traj_speed = ui.ui_traj_speed->text().toDouble();
    //trace_loadnet_msg.trace_traj_name = fileName.toStdString();
    trace_loadnet_msg.roadnet_traj_name = fileName.toStdString();

    if (ui.trace_loadnet_button->isChecked()){
        trace_loadnet_msg.trace_traj_cmd = 1;
        trace_loadnet_msg.plan_mode_cmd = 2;     //路网路段规划
    }
    else{
        trace_loadnet_msg.trace_traj_cmd = 0;
        trace_loadnet_msg.plan_mode_cmd = 0;
    }
    qnode.Set_loadnet(trace_loadnet_msg);
}
*/

void MainWindow::execute_plan_button_clicked()
{
    if(file_choice_state == 0){
        decision::msg_UI2Decision nothing_msg;
        nothing_msg.drive_mode_cmd = current_mode;
        nothing_msg.trace_traj_cmd = false;
        nothing_msg.plan_mode_cmd = 0;

        //新增重载全流程测试勾选功能
        if (ui.local_empty_mode->isChecked()){
            nothing_msg.load_status = 1;
            ui.label_local_empty_mode->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
            ui.label_local_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
            ui.label_schedule_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        }
        else if (ui.local_heavy_mode->isChecked()){
            nothing_msg.load_status = 2;
            ui.label_local_empty_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
            ui.label_local_heavy_mode->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
            ui.label_schedule_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        }
        else if (ui.schedule_heavy_mode->isChecked()){
            nothing_msg.load_status = 0;
            ui.label_local_empty_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
            ui.label_local_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
            ui.label_schedule_heavy_mode->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
        }

        qnode.Set_nothing(nothing_msg);
    }
    if(file_choice_state == 1){
        //1为开始跟踪，0为跟踪结束
        decision::msg_UI2Decision trace_waypoint_msg;
        trace_waypoint_msg.drive_mode_cmd = current_mode;
        trace_waypoint_msg.forward_limit_speed = ui.ui_forward_limit_speed->text().toDouble();
        trace_waypoint_msg.backward_limit_speed = ui.ui_backward_limit_speed->text().toDouble();
        trace_waypoint_msg.traj_speed = ui.ui_traj_speed->text().toDouble();
        //trace_waypoint_msg.trace_traj_name = fileName.toStdString();
        trace_waypoint_msg.local_traj_name = fileName.toStdString();

        //新增重载全流程测试勾选功能            
        if (ui.local_empty_mode->isChecked()){
            trace_waypoint_msg.load_status = 1;
            ui.label_local_empty_mode->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
            ui.label_local_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
            ui.label_schedule_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        }
        else if (ui.local_heavy_mode->isChecked()){
            trace_waypoint_msg.load_status = 2;
            ui.label_local_empty_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
            ui.label_local_heavy_mode->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
            ui.label_schedule_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        }
        else if (ui.schedule_heavy_mode->isChecked()){
            trace_waypoint_msg.load_status = 0;
            ui.label_local_empty_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
            ui.label_local_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
            ui.label_schedule_heavy_mode->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
        }

        if (ui.execute_plan_button->isChecked()){
            trace_waypoint_msg.trace_traj_cmd = true;
            trace_waypoint_msg.plan_mode_cmd = 3;    //UI轨迹文件规划
        }
//        else{
//            trace_waypoint_msg.trace_traj_cmd = false;
//            trace_waypoint_msg.plan_mode_cmd = 0;
//        }
//        if (ui.trace_traj_button->isChecked() == 0 && jump == 1){
//            jump = 0;
//            printf("开始跟踪按钮弹起，但话题不发送\n");

//        }
//        else{
//            qnode.Set_trace_waypoint(trace_waypoint_msg);
//            printf("button checked is %d jump is %d\n",ui.trace_traj_button->isChecked(),jump);
//            printf("开始跟踪按钮,话题发送\n");
//        }
        qnode.Set_trace_waypoint(trace_waypoint_msg);
        file_choice_state = 0;
    }
    if(file_choice_state == 2){
        //1为开始跟踪，0为跟踪结束
        decision::msg_UI2Decision trace_loadnet_msg;
        trace_loadnet_msg.drive_mode_cmd = current_mode;
        trace_loadnet_msg.forward_limit_speed = ui.ui_forward_limit_speed->text().toDouble();
        trace_loadnet_msg.backward_limit_speed = ui.ui_backward_limit_speed->text().toDouble();
        trace_loadnet_msg.traj_speed = ui.ui_traj_speed->text().toDouble();
        //trace_loadnet_msg.trace_traj_name = fileName.toStdString();
        trace_loadnet_msg.roadnet_traj_name = fileName.toStdString();

        if (ui.execute_plan_button->isChecked()){
            trace_loadnet_msg.trace_traj_cmd = true;
            trace_loadnet_msg.plan_mode_cmd = 2;     //路网路段规划
        }
//        else{
//            trace_loadnet_msg.trace_traj_cmd = false;
//            trace_loadnet_msg.plan_mode_cmd = 0;
//        }

        //新增重载全流程测试勾选功能       
        if (ui.local_empty_mode->isChecked()){
            trace_loadnet_msg.load_status = 1;
            ui.label_local_empty_mode->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
            ui.label_local_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
            ui.label_schedule_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        }
        else if (ui.local_heavy_mode->isChecked()){
            trace_loadnet_msg.load_status = 2;
            ui.label_local_empty_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
            ui.label_local_heavy_mode->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
            ui.label_schedule_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        }
        else if (ui.schedule_heavy_mode->isChecked()){
            trace_loadnet_msg.load_status = 0;
            ui.label_local_empty_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
            ui.label_local_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
            ui.label_schedule_heavy_mode->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
        }

        qnode.Set_loadnet(trace_loadnet_msg);
        file_choice_state = 0;
     }
    if(file_choice_state == 3){
        decision::msg_UI2Decision trace_fixpoint_msg;
        trace_fixpoint_msg.drive_mode_cmd = current_mode;
        trace_fixpoint_msg.tgt_x = ui.tgt_x_label->text().toDouble();
        trace_fixpoint_msg.tgt_y = ui.tgt_y_label->text().toDouble();
        trace_fixpoint_msg.tgt_yaw = ui.tgt_yaw_label->text().toDouble();
        trace_fixpoint_msg.forward_limit_speed = ui.ui_forward_limit_speed->text().toDouble();
        trace_fixpoint_msg.backward_limit_speed = ui.ui_backward_limit_speed->text().toDouble();
        trace_fixpoint_msg.traj_speed = ui.ui_traj_speed->text().toDouble();
        if (ui.execute_plan_button->isChecked()){
            trace_fixpoint_msg.plan_mode_cmd = 1;
            trace_fixpoint_msg.trace_traj_cmd = true;
        }
        else{
            trace_fixpoint_msg.plan_mode_cmd = 0;
            trace_fixpoint_msg.trace_traj_cmd = false;
        }

        //新增重载全流程测试勾选功能       
        if (ui.local_empty_mode->isChecked()){
            trace_fixpoint_msg.load_status = 1;
            ui.label_local_empty_mode->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
            ui.label_local_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
            ui.label_schedule_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        }
        else if (ui.local_heavy_mode->isChecked()){
            trace_fixpoint_msg.load_status = 2;
            ui.label_local_empty_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
            ui.label_local_heavy_mode->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
            ui.label_schedule_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        }
        else if (ui.schedule_heavy_mode->isChecked()){
            trace_fixpoint_msg.load_status = 0;
            ui.label_local_empty_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
            ui.label_local_heavy_mode->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
            ui.label_schedule_heavy_mode->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
        }

        qnode.Set_fixpoint(trace_fixpoint_msg);
        file_choice_state = 0;
    }

}


//珊格地图规划，走到固定点
void MainWindow::trace_fixpoint_button_clicked()
{
    //1为开始执行，0为结束
    //file_choice_state = 3;
//    decision::msg_UI2Decision trace_fixpoint_msg;
//    trace_fixpoint_msg.drive_mode_cmd = current_mode;
//    trace_fixpoint_msg.tgt_x = ui.tgt_x_label->text().toDouble();
//    trace_fixpoint_msg.tgt_y = ui.tgt_y_label->text().toDouble();
//    trace_fixpoint_msg.tgt_yaw = ui.tgt_yaw_label->text().toDouble();
//    trace_fixpoint_msg.forward_limit_speed = ui.ui_forward_limit_speed->text().toDouble();
//    trace_fixpoint_msg.backward_limit_speed = ui.ui_backward_limit_speed->text().toDouble();
//    trace_fixpoint_msg.traj_speed = ui.ui_traj_speed->text().toDouble();
//    if (ui.trace_fixpoint_button->isChecked()){
//        trace_fixpoint_msg.plan_mode_cmd = 1;
//        //trace_fixpoint_msg.trace_traj_cmd = true;
//    }
//    else{
//        trace_fixpoint_msg.plan_mode_cmd = 0;
//        //trace_fixpoint_msg.trace_traj_cmd = false;
//    }
//    qnode.Set_fixpoint(trace_fixpoint_msg);
    file_choice_state = 3;
}


//故障显示0
void MainWindow::slot_fault_state(int state)
{

}

//故障显示1
void MainWindow::slot_fault_state1(int state)
{

}

//故障显示2
void MainWindow::slot_fault_state2(int state)
{

}

//故障显示3
void MainWindow::slot_fault_state3(int state)
{

}

//决策节点失联状态显示
//void MainWindow::slot_fault_decision_node_loss(int state)
//{
//    //决策节点失联状态显示
//    if(state == 1){
//        ui.label_decision_node_lost->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
//    }
//    else{
//        ui.label_decision_node_lost->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
//    }

//}

//决策行为状态显示
//void MainWindow::slot_decision_state(int state)
//{

//}
//规划模式状态显示
void MainWindow::slot_plan_mode_state(int state)
{

}
//驾驶模式状态显示
void MainWindow::slot_drive_mode_state(int state)
{

}
//采集路点执行状态
void MainWindow::slot_collect_traj_state(bool state)
{

}
//跟踪轨迹执行状态
void MainWindow::slot_trace_traj_state(bool state)
{

}
//plan横向误差显示
void MainWindow::slot_plan_info_state(float state)
{
    ui.ui_min_dis->setText(QString::number(state));

}

//毫米波雷达显示状态
void MainWindow::slot_radar_state(int x, int y, int z, int w)
{
    if(x == 1){
        ui.label_front_status1->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
        ui.label_front_status0->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(x == 0){
        ui.label_front_status1->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.label_front_status0->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    if(y == 1){
        ui.label_back_status1->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
        ui.label_back_status0->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(y == 0){
        ui.label_back_status1->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.label_back_status0->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    if(z == 1){
        ui.label_left_status1->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
        ui.label_left_status0->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(z == 0){
        ui.label_left_status1->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.label_left_status0->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
    if(w == 1){
        ui.label_right_status1->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
        ui.label_right_status0->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
    }
    if(w == 0){
        ui.label_right_status1->setStyleSheet("QLabel{background-color:rgb(83,86,90);}");
        ui.label_right_status0->setStyleSheet("QLabel{background-color:rgb(255,0,0);}");
    }
}

//图像视频传输
//void MainWindow::displayCamera(const QImage &image)
//{
//    qimage_mutex_.lock();
//    qimage_ = image.copy();
//    ui.label_camera->setPixmap(QPixmap::fromImage(qimage_));
//    ui.label_camera->resize(ui.label_camera->pixmap()->size());
//    qimage_mutex_.unlock();
//}

/*void MainWindow::updateLogstring(){
  ui.lineEdit_listener->setText(qnode.str);
}*/
void MainWindow::updateLoggingView()
{
  ui.view_logging->scrollToBottom();
}

void MainWindow::updateLoggingView_1()
{
  ui.view_logging_1->scrollToBottom();
}

void MainWindow::updateLoggingView_3()
{
  ui.view_logging_3->scrollToBottom();
}

void MainWindow::updateLoggingView_5()
{
  ui.view_logging_5->scrollToBottom();
}
//更新相机话题消息
//void MainWindow::updateLogcamera()
//{
//  displayCamera(qnode.image);
//}


}

void gui::MainWindow::on_show_path_traj_clicked(bool checked)
{
        if (checked){
            map_rviz->Display_plan_traj(true,"/run_global_plan/searched_path");
        }
        else{
            map_rviz->Display_plan_traj(false,"/run_global_plan/searched_path");
        }
}


void gui::MainWindow::on_show_actual_traj_clicked(bool checked)
{
    if (checked){
        map_rviz->Display_actual_traj(true,"/gpsTrack");
    }
    else{
        map_rviz->Display_actual_traj(false,"/gpsTrack");

    }
}

