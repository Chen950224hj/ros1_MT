#ifndef MAP_WAYPOINT_LOGGER_H
#define MAP_WAYPOINT_LOGGER_H

/**
 * @file waypoint_logger.h
 * @brief 按 UI 指令采集 GPS 路点并写入 traj 文件。
 *
 * 订阅：
 *   /msg_UI2decision   collect_traj_cmd / collect_traj_name 控制启停与文件名
 *   /gps_data          采点时写入东向 e、北向 n、速度 vel、航向 Heading
 *   /chassis_state     用 ActualGear 判定速度正负（R 档为负）
 *
 * 输出：
 *   <output_directory>/<collect_traj_name>.txt
 *   每行：x, y, v, heading_rad, 0
 *
 * 私有参数（~）：
 *   min_distance      默认 0.3 m，相邻点最小间距
 *   output_directory  默认 traj_files/
 */

#include <string>
#include <vector>

#include <ros/ros.h>
#include <decision/msg_UI2Decision.h>
#include <gpscom/Gpscom.h>
#include "cansensor/chassis_state.h"

namespace map_pkg {

/** GPS 轨迹采集器（map_node 默认构造，与改前行为一致） */
class WaypointLogger {
public:
    explicit WaypointLogger(ros::NodeHandle& nh);

    /** UI 采点启停指令 */
    void cmdCallback(const decision::msg_UI2DecisionConstPtr& msg);

    /** 采点中时按间距写入 waypoints_ */
    void gpsCallback(const gpscom::GpscomConstPtr& msg);

    /** 底盘档位，用于速度正负判定 */
    void chassisCallback(const cansensor::chassis_state::ConstPtr& msg);

private:
    /** 停止采点时落盘 */
    void saveToFile();

    ros::NodeHandle nh_;
    bool is_logging_ = false;          ///< 是否正在采集
    double min_distance_ = 0.3;        ///< 最小采样间距，m
    std::string output_dir_;           ///< 输出目录
    std::string current_file_path_;    ///< 当前输出文件完整路径

    std::vector<std::vector<double>> waypoints_;  ///< 每点 {x, y, v, heading_rad}
    double last_x_ = 0.0;
    double last_y_ = 0.0;
    int actual_gear_ = 0;              ///< ActualGear：0=N，1=D，2=R

    ros::Subscriber gps_sub_;
    ros::Subscriber collect_traj_cmd_;
    ros::Subscriber chassis_sub_;
};

}  // namespace map_pkg

#endif  // MAP_WAYPOINT_LOGGER_H
