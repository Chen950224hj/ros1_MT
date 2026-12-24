#ifndef QRVIZ_H
#define QRVIZ_H

#include <QVBoxLayout>
#include <rviz/visualization_manager.h>
#include <rviz/render_panel.h>
#include <rviz/display.h>
#include <rviz/tool_manager.h>
#include <rviz/tool.h>
#include "rviz/image/ros_image_texture.h"
#include <QThread>
#include <QDebug>
#include <QException>
#include <rviz/view_manager.h>
#include <visualization_msgs/MarkerArray.h>
#include <visualization_msgs/Marker.h>
class QRviz : public QThread
{
    Q_OBJECT
public:
    QRviz(QVBoxLayout *layout, QString node_name);

    // 显示robotmodel
    void Display_RobotModel(bool enable);
    // 显示Grid
    void Display_Grid(bool enable, QString Reference_frame, int Plan_Cell_count, QColor color = QColor(125, 125, 125));
    // 显示map
    void Display_Map(bool enable, QString topic, double Alpha, QString Color_Scheme);
    // 显示激光雷达点云
    void Display_LaserScan(bool enable, QString topic);
    // 显示pointcloud2点云
    void Display_PointCloud2(bool enable, QString topic);
    // void Display_PointCloud3(bool enable,QString topic);
    // 设置全局显示属性
    void SetGlobalOptions(QString frame_name, QColor backColor, int frame_rate);
    // 显示Marker
    void Display_Marker(bool enable);
    void Display_Marker_1(bool enable);
    void Display_Marker_2(bool enable);
    void Display_Marker_3(bool enable);
    void Display_Marker_4(bool enable);
    void Display_Marker_5(bool enable);
    void Display_Marker_56(bool enable);
    void Display_Marker_57(bool enable);
    void Display_Marker_58(bool enable);

    void Display_Marker_6(bool enable);
    void Display_Marker_arr(bool enable);
    void Display_Marker_hybrid_obs(bool enable);
    void Display_Marker_arr_path(bool enable);

    // 设置机器人导航初始位置
    void Set_Pos();
    // 设置机器人导航目标点
    void Set_Goal();
    // 显示轨迹
    void Display_actual_traj(bool enable, QString topic);
    void Display_plan_traj(bool enable, QString topic);
    void Display_plan_traj_1(bool enable, QString topic);
    void Display_plan_traj_2(bool enable, QString topic);
    void Display_plan_traj_3(bool enable, QString topic);
    void Display_plan_traj_4(bool enable, QString topic);
    void Display_plan_traj_5(bool enable, QString topic);
    void Display_plan_traj_6(bool enable, QString topic);
    void Display_plan_traj_7(bool enable, QString topic);
    void Display_plan_traj_06(bool enable, QString topic);
    void Display_plan_traj_07(bool enable, QString topic);
    void Display_plan_traj_8(bool enable, QString topic);
    void Display_plan_traj_9(bool enable, QString topic);
    void Display_plan_traj_10(bool enable, QString topic);

    //
    void Set_MoveCamera();
    //
    void Set_Select();
    // 显示tf坐标变换
    void Display_TF(bool enable);
    // 显示导航相关控件
    void Display_Navigate(bool enable, QString Global_topic, QString Global_planner, QString Local_topic, QString Local_planner);
    //
    void createDisplay(QString display_name, QString topic_name);
    // 发布goal话题的坐标
    void Send_Goal_topic();
    //
    void run();

private:
    // rviz显示容器
    rviz::RenderPanel *render_panel_;
    rviz::VisualizationManager *manager_; // qrviz类中定义控制对象
    rviz::Display *grid_ = NULL;

    // 显示tf坐标变换
    rviz::Display *TF_ = NULL;
    rviz::Display *map_ = NULL;
    rviz::Display *laser_ = NULL;
    rviz::Display *point2_ = NULL;
    // rviz::Display* point3_=NULL;
    rviz::Display *Navigate_localmap = NULL;
    rviz::Display *Navigate_localplanner = NULL;
    rviz::Display *Navigate_globalmap = NULL;
    rviz::Display *Navigate_globalplanner = NULL;
    rviz::Display *Navigate_amcl = NULL;
    rviz::Display *traj1_ = NULL;
    rviz::Display *traj2_ = NULL;
    rviz::Display *traj3_ = NULL;
    rviz::Display *traj4_ = NULL;
    rviz::Display *traj01_ = NULL;
    rviz::Display *traj02_ = NULL;
    rviz::Display *traj5_ = NULL;
    rviz::Display *traj6_ = NULL;
    rviz::Display *traj7_ = NULL;
    rviz::Display *traj06_ = NULL;
    rviz::Display *traj07_ = NULL;
    rviz::Display *traj8_ = NULL;
    rviz::Display *traj9_ = NULL;
    rviz::Display *traj10_ = NULL;
    rviz::Display *Marker_arr_path = NULL;

    // rviz工具
    rviz::Tool *current_tool;
    // rviz工具控制器
    rviz::ToolManager *tool_manager_;
    QVBoxLayout *layout;
    QString nodename;
private slots:
    void addTool(rviz::Tool *);

    //    rviz::VisualizationManager *manager_=NULL;
    //    rviz::RenderPanel *render_panel_;
};

#endif // QRVIZ_H
