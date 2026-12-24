/**
 * @file waypoint_logger.cpp
 * @brief GPS 轨迹采集实现。
 */

#include "waypoint_logger.h"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>

namespace map_pkg {

WaypointLogger::WaypointLogger(ros::NodeHandle& nh)
    : nh_(nh), is_logging_(false), last_x_(0.0), last_y_(0.0)
{
    ros::NodeHandle pnh("~");
    pnh.param("min_distance", min_distance_, 0.3);
    std::string save_dir = "traj_files/";
    pnh.param("output_directory", output_dir_, save_dir);

    const int mkdir_ret = std::system(("mkdir -p " + output_dir_).c_str());
    if (mkdir_ret != 0) {
        ROS_WARN("mkdir returned %d for %s", mkdir_ret, output_dir_.c_str());
    }

    collect_traj_cmd_ = nh_.subscribe("/msg_UI2decision", 10, &WaypointLogger::cmdCallback, this);
    gps_sub_ = nh_.subscribe("/gps_data", 1000, &WaypointLogger::gpsCallback, this);
    chassis_sub_ = nh_.subscribe("/chassis_state", 1, &WaypointLogger::chassisCallback, this);

    ROS_INFO("WaypointLogger ready (min_distance=%.2f, dir=%s)",
             min_distance_, output_dir_.c_str());
}

void WaypointLogger::chassisCallback(const cansensor::chassis_state::ConstPtr& msg)
{
    actual_gear_ = msg->ActualGear;
}

void WaypointLogger::cmdCallback(const decision::msg_UI2DecisionConstPtr& msg)
{
    std::string filename = msg->collect_traj_name;
    if (msg->collect_traj_cmd) {
        filename += ".txt";
        current_file_path_ = output_dir_ + filename;
        if (!is_logging_) {
            is_logging_ = true;
            waypoints_.clear();
            last_x_ = last_y_ = 0.0;
            ROS_INFO("Start collecting to: %s", current_file_path_.c_str());
        }
    } else if (is_logging_) {
        is_logging_ = false;
        saveToFile();
        ROS_INFO("Logging stopped.");
    }
}

void WaypointLogger::gpsCallback(const gpscom::GpscomConstPtr& msg)
{
    if (!is_logging_) {
        return;
    }

    const double x = msg->e;
    const double y = msg->n;
    const double heading_rad = msg->Heading * M_PI / 180.0;
    // GPS 速度默认为正；R 档（ActualGear==2）记为负速度
    double v = std::fabs(msg->vel);
    if (actual_gear_ == 2) {
        v = -v;
        std::cout << "GPS Callback: ActualGear=R, velocity negated to " << v << std::endl;
    }
    std::cout << "GPS Callback: x=" << x << ", y=" << y << ", v=" << v << ", heading_rad=" << heading_rad << std::endl;

    if (last_x_ == 0.0 && last_y_ == 0.0 && waypoints_.empty()) {
        last_x_ = x;
        last_y_ = y;
        waypoints_.push_back({x, y, v, heading_rad});
        return;
    }

    const double dist = std::sqrt(std::pow(x - last_x_, 2) + std::pow(y - last_y_, 2));
    if (dist >= min_distance_) {
        waypoints_.push_back({x, y, v, heading_rad});
        last_x_ = x;
        last_y_ = y;
    }
}

void WaypointLogger::saveToFile()
{
    if (waypoints_.empty()) {
        ROS_WARN("No waypoints to save.");
        return;
    }

    std::ofstream file(current_file_path_);
    if (!file.is_open()) {
        ROS_ERROR("Failed to open file: %s", current_file_path_.c_str());
        return;
    }

    for (const auto& wp : waypoints_) {
        file << std::fixed << std::setprecision(6)
             << wp[0] << ", "
             << wp[1] << ", "
             << wp[2] << ", "
             << wp[3] << ", "
             << "0\n";
    }
    file.close();
    ROS_INFO("Saved %zu waypoints to: %s", waypoints_.size(), current_file_path_.c_str());
}

}  // namespace map_pkg
