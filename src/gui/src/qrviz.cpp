#include "../include/gui/qrviz.hpp"

QRviz::QRviz(QVBoxLayout *layout, QString node_name)
{
    this->layout = layout;
    this->nodename = node_name;
    // 创建rviz容器
    render_panel_ = new rviz::RenderPanel;
    // 向layout添加widget
    layout->addWidget(render_panel_);
    // 初始化rviz控制对象
    manager_ = new rviz::VisualizationManager(render_panel_);
    ROS_ASSERT(manager_ != NULL); // 获取当前rviz控制对象的 tool控制对象
    tool_manager_ = manager_->getToolManager();
    ROS_ASSERT(tool_manager_ != NULL);
    // 初始化camera 这行代码实现放大 缩小 平移等操作
    render_panel_->initialize(manager_->getSceneManager(), manager_);
    manager_->initialize(); // 初始化
    tool_manager_->initialize();
    manager_->removeAllDisplays(); // 删除所有图层
    rviz::ViewManager *viewManager = manager_->getViewManager();
    viewManager->setRenderPanel(render_panel_);
    viewManager->setCurrentViewControllerType("rviz/Orbit");
    viewManager->getCurrent()->subProp("Near Clip Distance")->setValue("1");
    viewManager->getCurrent()->subProp("Target Frame")->setValue("/truck_1/base_footprint");
    viewManager->getCurrent()->subProp("Near Clip Distance")->setValue("0.01");
    viewManager->getCurrent()->subProp("Focal Point")->setValue("3 ; 0 ; 0");
    viewManager->getCurrent()->subProp("Focal Shape Size")->setValue("0.05");
    viewManager->getCurrent()->subProp("Focal Shape Fixed Size")->setValue("true");
    viewManager->getCurrent()->subProp("Distance")->setValue("150.632");
    viewManager->getCurrent()->subProp("Yaw")->setValue("3.2204");
    viewManager->getCurrent()->subProp("Pitch")->setValue("1.57");
    viewManager->getCurrent()->subProp("Field of View")->setValue("0.785398");
}

rviz::Display *RobotModel_ = NULL;
// 显示robotModel
void QRviz::Display_RobotModel(bool enable)
{

    if (RobotModel_ == NULL)
    {
        RobotModel_ = manager_->createDisplay("rviz/RobotModel", "Qrviz RobotModel", enable);
        RobotModel_->subProp("Robot Description")->setValue("truck_5/robot_description");
        RobotModel_->subProp("TF Prefix")->setValue("truck_5");
        RobotModel_->subProp("Alpha")->setValue(1);
        
        RobotModel_ = manager_->createDisplay("rviz/RobotModel", "Qrviz RobotModel", enable);
        RobotModel_->subProp("Robot Description")->setValue("truck_1/robot_description");
        RobotModel_->subProp("TF Prefix")->setValue("truck_1");
        RobotModel_->subProp("Alpha")->setValue(1);

        RobotModel_ = manager_->createDisplay("rviz/RobotModel", "Qrviz RobotModel", enable);
        RobotModel_->subProp("Robot Description")->setValue("truck_2/robot_description");
        RobotModel_->subProp("TF Prefix")->setValue("truck_2");
        RobotModel_->subProp("Alpha")->setValue(1);

        RobotModel_ = manager_->createDisplay("rviz/RobotModel", "Qrviz RobotModel", enable);
        RobotModel_->subProp("Robot Description")->setValue("truck_3/robot_description");
        RobotModel_->subProp("TF Prefix")->setValue("truck_3");
        RobotModel_->subProp("Alpha")->setValue(1);

        RobotModel_ = manager_->createDisplay("rviz/RobotModel", "Qrviz RobotModel", enable);
        RobotModel_->subProp("Robot Description")->setValue("truck_4/robot_description");
        RobotModel_->subProp("TF Prefix")->setValue("truck_4");
        RobotModel_->subProp("Alpha")->setValue(1);

        RobotModel_ = manager_->createDisplay("rviz/RobotModel", "Qrviz RobotModel", enable);
        RobotModel_->subProp("Robot Description")->setValue("truck_5/robot_description");
        RobotModel_->subProp("TF Prefix")->setValue("truck_5");
        RobotModel_->subProp("Alpha")->setValue(1);


        RobotModel_ = manager_->createDisplay("rviz/RobotModel", "Qrviz RobotModel", enable);
        RobotModel_->subProp("Robot Description")->setValue("truck_6/robot_description");
        RobotModel_->subProp("TF Prefix")->setValue("truck_6");
        RobotModel_->subProp("Alpha")->setValue(1);

        RobotModel_ = manager_->createDisplay("rviz/RobotModel", "Qrviz RobotModel", enable);
        RobotModel_->subProp("Robot Description")->setValue("truck_7/robot_description");
        RobotModel_->subProp("TF Prefix")->setValue("truck_7");
        RobotModel_->subProp("Alpha")->setValue(1);

        RobotModel_ = manager_->createDisplay("rviz/RobotModel", "Qrviz RobotModel", enable);
        RobotModel_->subProp("Robot Description")->setValue("digger550/robot_description");
        RobotModel_->subProp("TF Prefix")->setValue("digger550");

        RobotModel_ = manager_->createDisplay("rviz/RobotModel", "Qrviz RobotModel", enable);
        RobotModel_->subProp("Robot Description")->setValue("digger750pro/robot_description");
        RobotModel_->subProp("TF Prefix")->setValue("digger750pro");
    }
    else
    {
        delete RobotModel_;
        RobotModel_ = manager_->createDisplay("rviz/RobotModel", "Qrviz RobotModel", enable);
    }
}
rviz::Display *Marker_ = NULL;
;

void QRviz::Display_Marker(bool enable)
{
    if (Marker_ == NULL)
    {
        Marker_ = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
        Marker_->subProp("Marker Topic")->setValue("TEXT_VIEW_FACING");

        // Marker_->subProp( "Queue size" )->setValue(100);
    }
    else
    {
        delete Marker_;
        Marker_ = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
    }
}
rviz::Display *Marker_arr = NULL;
;

void QRviz::Display_Marker_arr(bool enable)
{
    if (Marker_arr == NULL)
    {
        Marker_arr = manager_->createDisplay("rviz/MarkerArray", "Qrviz Marker", enable); // visualization_msgs::MarkerArray
        Marker_arr->subProp("Marker Topic")->setValue("/xsj/obstacle/vehicle_obstacles");

        // Marker_arr->subProp( "Queue size" )->setValue(100);
        std::cout << "Marker_arr" << std::endl;
    }
    else
    {
        delete Marker_arr;
        Marker_arr = manager_->createDisplay("rviz/MarkerArray", "Qrviz Marker", enable);
    }
}

rviz::Display *Marker_arr_path = NULL;
;
void QRviz::Display_Marker_arr_path(bool enable)
{
    if (Marker_arr_path == NULL)
    {
        Marker_arr_path = manager_->createDisplay("rviz/MarkerArray", "Qrviz Marker", enable); // visualization_msgs::MarkerArray
        Marker_arr_path->subProp("Marker Topic")->setValue("/paths_markers");

        // Marker_arr->subProp( "Queue size" )->setValue(100);
        std::cout << "Marker_arr_path" << std::endl;
    }
    else
    {
        delete Marker_arr_path;
        Marker_arr_path = manager_->createDisplay("rviz/MarkerArray", "Qrviz Marker", enable);
    }
}

rviz::Display *Marker_1 = NULL;
;
void QRviz::Display_Marker_1(bool enable)
{
    if (Marker_1 == NULL)
    {
        Marker_1 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
        Marker_1->subProp("Marker Topic")->setValue("TEXT_VIEW_FACING_1");
    }
    else
    {
        delete Marker_1;
        Marker_1 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
    }
}

rviz::Display *Marker_2 = NULL;
;
void QRviz::Display_Marker_2(bool enable)
{
    if (Marker_2 == NULL)
    {
        Marker_2 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
        Marker_2->subProp("Marker Topic")->setValue("TEXT_VIEW_FACING_2");
    }
    else
    {
        delete Marker_2;
        Marker_2 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
    }
}

rviz::Display *Marker_3 = NULL;
;
void QRviz::Display_Marker_3(bool enable)
{
    if (Marker_3 == NULL)
    {
        Marker_3 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
        Marker_3->subProp("Marker Topic")->setValue("TEXT_VIEW_FACING_3");
    }
    else
    {
        delete Marker_3;
        Marker_3 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
    }
}

rviz::Display *Marker_4 = NULL;
;
void QRviz::Display_Marker_4(bool enable)
{
    if (Marker_4 == NULL)
    {
        Marker_4 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
        Marker_4->subProp("Marker Topic")->setValue("TEXT_VIEW_FACING_4");
    }
    else
    {
        delete Marker_4;
        Marker_4 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
    }
}

rviz::Display *Marker_5 = NULL;
;
void QRviz::Display_Marker_5(bool enable)
{
    if (Marker_5 == NULL)
    {
        Marker_5 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
        Marker_5->subProp("Marker Topic")->setValue("TEXT_VIEW_FACING_5");
    }
    else
    {
        delete Marker_5;
        Marker_5 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
    }
}

rviz::Display *Marker_56 = NULL;
void QRviz::Display_Marker_56(bool enable)
{
    if (Marker_56 == NULL)
    {
        Marker_56 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
        Marker_56->subProp("Marker Topic")->setValue("TEXT_VIEW_FACING_6");
    }
    else
    {
        delete Marker_56;
        Marker_56 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
    }
}

rviz::Display *Marker_57 = NULL;
void QRviz::Display_Marker_57(bool enable)
{
    if (Marker_57 == NULL)
    {
        Marker_57 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
        Marker_57->subProp("Marker Topic")->setValue("TEXT_VIEW_FACING_7");
    }
    else
    {
        delete Marker_57;
        Marker_57 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
    }
}

rviz::Display *Marker_58 = NULL;
void QRviz::Display_Marker_58(bool enable)
{
    if (Marker_58 == NULL)
    {
        Marker_58 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
        Marker_58->subProp("Marker Topic")->setValue("TEXT_VIEW_FACING_8");
    }
    else
    {
        delete Marker_58;
        Marker_58 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
    }
}


rviz::Display *Marker_6 = NULL;
;
void QRviz::Display_Marker_6(bool enable)
{
    if (Marker_6 == NULL)
    {
        Marker_6 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
        Marker_6->subProp("Marker Topic")->setValue("/t4ac/mapping/map/lanes_marker");
    }
    else
    {
        delete Marker_6;
        Marker_6 = manager_->createDisplay("rviz/Marker", "Qrviz Marker", enable);
    }
}

rviz::Display *Marker_hybrid_obs = NULL;
;
void QRviz::Display_Marker_hybrid_obs(bool enable)
{
    if (Marker_hybrid_obs == NULL)
    {
        Marker_hybrid_obs = manager_->createDisplay("rviz/MarkerArray", "Qrviz Marker", enable);
        Marker_hybrid_obs->subProp("Marker Topic")->setValue("/xsj/planning/hybridastar/obstacles");
    }
    else
    {
        delete Marker_hybrid_obs;
        Marker_hybrid_obs = manager_->createDisplay("rviz/MarkerArray", "Qrviz Marker", enable);
    }
}

// 显示grid
void QRviz::Display_Grid(bool enable, QString Reference_frame, int Plan_Cell_count, QColor color)
{
    if (grid_ == NULL)
    {
        // 设置网格
        grid_ = manager_->createDisplay("rviz/Grid", "adjustable grid", true);
        ROS_ASSERT(grid_ != NULL);
        // Configure the GridDisplay the way we like it.
        grid_->subProp("Line Style")->setValue("Billboards");
        grid_->subProp("Color")->setValue(color);
        grid_->subProp("Reference Frame")->setValue(Reference_frame);
        grid_->subProp("Plane Cell Count")->setValue(10);
    }
    else
    {
        delete grid_;
        grid_ = manager_->createDisplay("rviz/Grid", "adjustable grid", true);
        ROS_ASSERT(grid_ != NULL);
        // Configure the GridDisplay the way we like it.
        grid_->subProp("Line Style")->setValue("Billboards");
        grid_->subProp("Color")->setValue(color);
        grid_->subProp("Reference Frame")->setValue(Reference_frame);
        grid_->subProp("Plane Cell Count")->setValue(Plan_Cell_count);
    }
    grid_->setEnabled(enable);
    manager_->startUpdate();
}

// 显示map
void QRviz::Display_Map(bool enable, QString topic, double Alpha, QString Color_Scheme)
{
    if (!enable && map_)
    {
        map_->setEnabled(false);
        return;
    }
    if (map_ == NULL)
    {
        map_ = manager_->createDisplay("rviz/Map", "QMap", true);
        ROS_ASSERT(map_);
        map_->subProp("Topic")->setValue(topic);
        map_->subProp("Alpha")->setValue(Alpha);
        map_->subProp("Color Scheme")->setValue(Color_Scheme);
    }
    else
    {
        ROS_ASSERT(map_);
        qDebug() << "asdasdasd:" << topic << Alpha;

        delete map_;
        map_ = manager_->createDisplay("rviz/Map", "QMap", true);
        ROS_ASSERT(map_);
        map_->subProp("Topic")->setValue(topic);
        map_->subProp("Alpha")->setValue(Alpha);
        map_->subProp("Color Scheme")->setValue(Color_Scheme);
    }

    map_->setEnabled(enable);
    manager_->startUpdate();
}

// 显示激光雷达点云
void QRviz::Display_LaserScan(bool enable, QString topic)
{
    if (laser_ == NULL)
    {
        laser_ = manager_->createDisplay("rviz/LaserScan", "QLaser", enable);
        ROS_ASSERT(laser_);
        laser_->subProp("Topic")->setValue(topic);
    }
    else
    {
        delete laser_;
        laser_ = manager_->createDisplay("rviz/LaserScan", "QLaser", enable);
        ROS_ASSERT(laser_);
        laser_->subProp("Topic")->setValue(topic);
        laser_->subProp("Size (m)")->setValue(0.5);
        laser_->subProp("Style")->setValue("Flat Squares");
        laser_->subProp("Color Transfomer")->setValue("FlatColor");
        laser_->subProp("Color")->setValue("239;41;41");
    }
    qDebug() << "topic:" << topic;
    laser_->setEnabled(enable);
    manager_->startUpdate();
}

// 显示pointCloud2点云
void QRviz::Display_PointCloud2(bool enable, QString topic)
{
    if (point2_ == NULL)
    {
        point2_ = manager_->createDisplay("rviz/PointCloud2", "QPoint2", enable);
        ROS_ASSERT(point2_);
        point2_->subProp("Topic")->setValue(topic);
    }
    else
    {
        delete point2_;
        point2_ = manager_->createDisplay("rviz/PointCloud2", "QPoint2", enable);
        ROS_ASSERT(point2_);
        point2_->subProp("Topic")->setValue(topic);
    }
    qDebug() << "topic:" << topic;
    point2_->setEnabled(enable);
    point2_->subProp("Style")->setValue("Flat Squares");
    point2_->subProp("Size (m)")->setValue(0.1);
    point2_->subProp("Color Transformer")->setValue("AxisColor");

    manager_->startUpdate();
}

void QRviz::Display_actual_traj(bool enable, QString topic)
{
    if (traj1_ == NULL)
    {
        traj1_ = manager_->createDisplay("rviz/Path", "QPath", enable);
        ROS_ASSERT(traj1_);
        traj1_->subProp("Topic")->setValue(topic);

        traj1_->subProp("Line Style")->setValue("Billboards");
        traj1_->subProp("Line Width")->setValue(0.3);
        traj1_->subProp("Color Transformer")->setValue("AxisColor");
        traj1_->subProp("Color")->setValue("239,41,41");
    }
    traj1_->setEnabled(enable);

    manager_->startUpdate();
}
void QRviz::Display_plan_traj(bool enable, QString topic)
{
    if (traj2_ == NULL)
    {
        traj2_ = manager_->createDisplay("rviz/Path", "QPath", enable);
        ROS_ASSERT(traj2_);
        traj2_->subProp("Topic")->setValue(topic);
        traj2_->subProp("Line Style")->setValue("Billboards");
        traj2_->subProp("Line Width")->setValue(1.0);
        traj2_->subProp("Color Transformer")->setValue("AxisColor");
        traj2_->subProp("Color")->setValue(QVariant::fromValue(Qt::blue));

        // traj2_->subProp("Color")->setValue("0,0,255");
    }

    traj2_->setEnabled(enable);

    manager_->startUpdate();
}

void QRviz::Display_plan_traj_1(bool enable, QString topic)
{
    if (traj01_ == NULL)
    {
        traj01_ = manager_->createDisplay("rviz/Path", "QPath", enable);
        ROS_ASSERT(traj01_);
        traj01_->subProp("Topic")->setValue(topic);
        traj01_->subProp("Line Style")->setValue("Billboards");
        traj01_->subProp("Line Width")->setValue(0.3);
        traj01_->subProp("Color Transformer")->setValue("AxisColor");
        traj01_->subProp("Color")->setValue(QVariant::fromValue(Qt::green));

        // traj3_->subProp("Color")->setValue("0,0,255");
    }

    traj01_->setEnabled(enable);

    manager_->startUpdate();
}
void QRviz::Display_plan_traj_2(bool enable, QString topic)
{
    if (traj02_ == NULL)
    {
        traj02_ = manager_->createDisplay("rviz/Path", "QPath", enable);
        ROS_ASSERT(traj02_);
        traj02_->subProp("Topic")->setValue(topic);
        traj02_->subProp("Line Style")->setValue("Billboards");
        traj02_->subProp("Line Width")->setValue(0.3);
        traj02_->subProp("Color Transformer")->setValue("AxisColor");
        traj02_->subProp("Color")->setValue(QColor(255, 0, 0));

        // traj4_->subProp("Color")->setValue("0,0,255");
    }

    traj02_->setEnabled(enable);

    manager_->startUpdate();
}
void QRviz::Display_plan_traj_3(bool enable, QString topic)
{
    if (traj3_ == NULL)
    {
        traj3_ = manager_->createDisplay("rviz/Path", "QPath", enable);
        ROS_ASSERT(traj3_);
        traj3_->subProp("Topic")->setValue(topic);
        traj3_->subProp("Line Style")->setValue("Billboards");
        traj3_->subProp("Line Width")->setValue(0.3);
        traj3_->subProp("Color Transformer")->setValue("AxisColor");
        traj3_->subProp("Color")->setValue(QVariant::fromValue(Qt::green));

        // traj3_->subProp("Color")->setValue("0,0,255");
    }

    traj3_->setEnabled(enable);

    manager_->startUpdate();
}
void QRviz::Display_plan_traj_4(bool enable, QString topic)
{
    if (traj4_ == NULL)
    {
        traj4_ = manager_->createDisplay("rviz/Path", "QPath", enable);
        ROS_ASSERT(traj4_);
        traj4_->subProp("Topic")->setValue(topic);
        traj4_->subProp("Line Style")->setValue("Billboards");
        traj4_->subProp("Line Width")->setValue(0.3);
        traj4_->subProp("Color Transformer")->setValue("AxisColor");
        traj4_->subProp("Color")->setValue(QColor(255, 0, 0));

        // traj4_->subProp("Color")->setValue("0,0,255");
    }

    traj4_->setEnabled(enable);

    manager_->startUpdate();
}
void QRviz::Display_plan_traj_5(bool enable, QString topic)
{
    if (traj5_ == NULL)
    {
        traj5_ = manager_->createDisplay("rviz/Path", "QPath", enable);
        ROS_ASSERT(traj5_);
        traj5_->subProp("Topic")->setValue(topic);
        traj5_->subProp("Line Style")->setValue("Billboards");
        traj5_->subProp("Line Width")->setValue(0.3);
        traj5_->subProp("Color Transformer")->setValue("AxisColor");
        traj5_->subProp("Color")->setValue(QVariant::fromValue(Qt::green));

        // traj3_->subProp("Color")->setValue("0,0,255");
    }

    traj5_->setEnabled(enable);

    manager_->startUpdate();
}
void QRviz::Display_plan_traj_6(bool enable, QString topic)
{
    if (traj6_ == NULL)
    {
        traj6_ = manager_->createDisplay("rviz/Path", "QPath", enable);
        ROS_ASSERT(traj6_);
        traj6_->subProp("Topic")->setValue(topic);
        traj6_->subProp("Line Style")->setValue("Billboards");
        traj6_->subProp("Line Width")->setValue(0.3);
        traj6_->subProp("Color Transformer")->setValue("AxisColor");
        traj6_->subProp("Color")->setValue(QColor(255, 0, 0));

        // traj4_->subProp("Color")->setValue("0,0,255");
    }

    traj6_->setEnabled(enable);

    manager_->startUpdate();
}
void QRviz::Display_plan_traj_7(bool enable, QString topic)
{
    if (traj7_ == NULL)
    {
        traj7_ = manager_->createDisplay("rviz/Path", "QPath", enable);
        ROS_ASSERT(traj7_);
        traj7_->subProp("Topic")->setValue(topic);
        traj7_->subProp("Line Style")->setValue("Billboards");
        traj7_->subProp("Line Width")->setValue(4.5);
        traj7_->subProp("Color Transformer")->setValue("AxisColor");
        traj7_->subProp("Color")->setValue(QVariant::fromValue(Qt::red));
    }
    traj7_->setEnabled(enable);
    manager_->startUpdate();
}

void QRviz::Display_plan_traj_10(bool enable, QString topic)
{
    if (traj10_ == NULL)
    {
        traj10_ = manager_->createDisplay("rviz/Path", "QPath", enable);
        ROS_ASSERT(traj10_);
        traj10_->subProp("Topic")->setValue(topic);
        traj10_->subProp("Line Style")->setValue("Billboards");
        traj10_->subProp("Line Width")->setValue(4.5);
        traj10_->subProp("Color Transformer")->setValue("AxisColor");
        traj10_->subProp("Color")->setValue(QVariant::fromValue(Qt::red));
    }
    traj10_->setEnabled(enable);
    manager_->startUpdate();
}

void QRviz::Display_plan_traj_06(bool enable, QString topic)
{
    if (traj06_ == NULL)
    {
        traj06_ = manager_->createDisplay("rviz/Path", "QPath", enable);
        ROS_ASSERT(traj06_);
        traj06_->subProp("Topic")->setValue(topic);
        traj06_->subProp("Line Style")->setValue("Billboards");
        traj06_->subProp("Line Width")->setValue(0.3);
        traj06_->subProp("Color Transformer")->setValue("AxisColor");
        traj06_->subProp("Color")->setValue(QColor(255, 0, 0));

        // traj4_->subProp("Color")->setValue("0,0,255");
    }

    traj06_->setEnabled(enable);

    manager_->startUpdate();
}
void QRviz::Display_plan_traj_07(bool enable, QString topic)
{
    if (traj07_ == NULL)
    {
        traj07_ = manager_->createDisplay("rviz/Path", "QPath", enable);
        ROS_ASSERT(traj07_);
        traj07_->subProp("Topic")->setValue(topic);
        traj07_->subProp("Line Style")->setValue("Billboards");
        traj07_->subProp("Line Width")->setValue(4.5);
        traj07_->subProp("Color Transformer")->setValue("AxisColor");
        traj07_->subProp("Color")->setValue(QVariant::fromValue(Qt::green));
    }
    traj07_->setEnabled(enable);
    manager_->startUpdate();
}
void QRviz::Display_plan_traj_8(bool enable, QString topic)
{
    if (traj8_ == NULL)
    {
        traj8_ = manager_->createDisplay("rviz/Path", "QPath", enable);
        ROS_ASSERT(traj8_);
        traj8_->subProp("Topic")->setValue(topic);
        traj8_->subProp("Line Style")->setValue("Billboards");
        traj8_->subProp("Line Width")->setValue(4.5);
        traj8_->subProp("Color Transformer")->setValue("AxisColor");
        traj8_->subProp("Color")->setValue(QVariant::fromValue(Qt::red));
    }
    traj8_->setEnabled(enable);
    manager_->startUpdate();
}
void QRviz::Display_plan_traj_9(bool enable, QString topic)
{
    if (traj9_ == NULL)
    {
        traj9_ = manager_->createDisplay("rviz/Path", "QPath", enable);
        ROS_ASSERT(traj9_);
        traj9_->subProp("Topic")->setValue(topic);
        traj9_->subProp("Line Style")->setValue("Billboards");
        traj9_->subProp("Line Width")->setValue(4.5);
        traj9_->subProp("Color Transformer")->setValue("AxisColor");
        traj9_->subProp("Color")->setValue(QVariant::fromValue(Qt::green));
    }
    traj9_->setEnabled(enable);
    manager_->startUpdate();
}

// 设置全局显示
void QRviz::SetGlobalOptions(QString frame_name, QColor backColor, int frame_rate)
{
    manager_->setFixedFrame(frame_name);
    manager_->setProperty("Background Color", backColor);
    manager_->setProperty("Frame Rate", frame_rate);
    manager_->startUpdate();
}

// "rviz/MoveCamera";
// "rviz/Interact";
// "rviz/Select";
// "rviz/SetInitialPose";
// "rviz/SetGoal";

// 显示Marker
//  "rviz/Interact";
// rviz::Display* Marker_=NULL;
// void QRviz::Display_Marker(bool enable)
// {
//     if(Marker_==NULL)
//     {
//         Marker_=manager_->createDisplay("rviz/Marker","Qrviz Marker",enable);
//         Marker_->subProp( "Marker Topic" )->setValue("visualization_marker");
//         //Marker_->subProp( "Queue size" )->setValue(100);
//     }
//     else{
//         delete Marker_;
//         Marker_=manager_->createDisplay("rviz/Marker","Qrviz Marker",enable);
//     }
// }

// 设置机器人导航初始位置
void QRviz::Set_Pos()
{
    // 获取设置Pos的工具
    // 添加工具
    current_tool = tool_manager_->addTool("rviz/SetInitialPose");
    // 设置当前使用的工具为SetInitialPose（实现在地图上标点）
    tool_manager_->setCurrentTool(current_tool);
    manager_->startUpdate();
    //     tool_manager_->setCurrentTool()
}

// 设置机器人导航目标点
void QRviz::Set_Goal()
{
    // 添加工具
    current_tool = tool_manager_->addTool("rviz/SetGoal");
    // 设置goal的话题
    rviz::Property *pro = current_tool->getPropertyContainer();
    pro->subProp("Topic")->setValue("/move_base_simple/goal");
    // 设置当前frame
    manager_->setFixedFrame("map");
    // 设置当前使用的工具为SetGoal（实现在地图上标点）
    tool_manager_->setCurrentTool(current_tool);

    manager_->startUpdate();
}
//
void QRviz::Set_MoveCamera()
{
    current_tool = tool_manager_->addTool("rviz/MoveCamera");
    // 设置当前使用的工具为SetInitialPose（实现在地图上标点）
    tool_manager_->setCurrentTool(current_tool);
    manager_->startUpdate();
}

void QRviz::Set_Select()
{
    current_tool = tool_manager_->addTool("rviz/Select");
    // 设置当前使用的工具为SetInitialPose（实现在地图上标点）
    tool_manager_->setCurrentTool(current_tool);
    manager_->startUpdate();
}

// 显示tf坐标变换
void QRviz::Display_TF(bool enable)
{
    if (TF_)
    {
        delete TF_;
        TF_ = NULL;
    }
    TF_ = manager_->createDisplay("rviz/TF", "QTF", enable);
}

// 显示导航相关控件
void QRviz::Display_Navigate(bool enable, QString Global_topic, QString Global_planner, QString Local_topic, QString Local_planner)
{
    if (Navigate_localmap)
    {
        delete Navigate_localmap;
        Navigate_localmap = NULL;
    }
    if (Navigate_localplanner)
    {
        delete Navigate_localplanner;
        Navigate_localplanner = NULL;
    }
    if (Navigate_globalmap)
    {
        delete Navigate_globalmap;
        Navigate_globalmap = NULL;
    }
    if (Navigate_globalplanner)
    {
        delete Navigate_globalplanner;
        Navigate_globalplanner = NULL;
    }
    // local map
    //  Navigate_localmap=manager_->createDisplay("rviz/Map","Qlocalmap",enable);
    //  Navigate_localmap->subProp("Topic")->setValue("/cost_map");
    //  Navigate_localmap->subProp("Color Scheme")->setValue("costmap");
    Navigate_localplanner = manager_->createDisplay("rviz/Path", "QlocalPath", enable);
    Navigate_localplanner->subProp("Topic")->setValue(Local_planner);
    Navigate_localplanner->subProp("Color")->setValue(QColor(0, 12, 255));
    // global map
    Navigate_globalmap = manager_->createDisplay("rviz/Map", "QGlobalmap", enable);
    Navigate_globalmap->subProp("Topic")->setValue(Global_topic);
    Navigate_globalmap->subProp("Color Scheme")->setValue("costmap");
    Navigate_globalplanner = manager_->createDisplay("rviz/Path", "QGlobalpath", enable);
    Navigate_globalplanner->subProp("Topic")->setValue(Global_planner);
    Navigate_globalplanner->subProp("Color")->setValue(QColor(255, 0, 0));
    // 更新画面显示
    manager_->startUpdate();
}

void QRviz::addTool(rviz::Tool *)
{
}

void QRviz::createDisplay(QString display_name, QString topic_name)
{
}

void QRviz::Send_Goal_topic()
{
}

void QRviz::run()
{
}
