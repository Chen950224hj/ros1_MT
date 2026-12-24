#pragma once

#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <vector>
#include <filesystem>
#include <chrono>
#include <iomanip>
#include <opencv2/opencv.hpp>
#include "gpscom/Gpscom.h"
#include "planner.h"
#include "math_tool.h"

// using namespace zpollo::PathPlan;
namespace zpollo{

class CostMap{
public:
    // 构造函数，接收地图消息并初始化成员变量
    explicit CostMap(const nav_msgs::OccupancyGrid& msg, std::shared_ptr<gpscom::Gpscom> gps);

    // 绘制地图的函数
    void drawMap(const std::vector<zpollo::PathPlan::Point>& plan_path);

    // 保存地图的函数
    void saveMap(const std::vector<zpollo::PathPlan::Point>& plan_path);

    void saveMap(const std::vector<zpollo::PathPlan::Point>& plan_path, 
        const std::vector<zpollo::PathPlan::Point>& reference);


    void saveAllTrajectory(const PathPlan::Point& start_pose, const std::vector<PathPlan::PathState>& path_list);

    bool isCollision(const double x, const double y) const;

    std::string remove_leading_zeros(const std::string& input);

    bool isEmpty(){
        if(width_ == 0 || height_ == 0){
            return true;
        }else{
            return false;
        }
    }


private:
    // 地图数据
    std::vector<int8_t> map_data_;

    // 地图宽度
    unsigned int width_;

    // 地图高度
    unsigned int height_;

    // 地图最小X坐标
    double min_x_;

    // 地图最小Y坐标
    double min_y_;

    // 地图分辨率
    double resolution_;

    // 地图更新时间戳
    ros::Time update_time_;

    std::shared_ptr< gpscom::Gpscom>  gps_;
};

} // namespace zpollo