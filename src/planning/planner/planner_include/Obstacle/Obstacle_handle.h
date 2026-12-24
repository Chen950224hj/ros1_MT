#pragma once

#include "mqtt/GPSData.h"
#include "Obstacle.h"
#include "Obstacle/math.h"
#include "ros/ros.h"
#include <tf/tf.h>
#include "Obstacle_avoid.h"
#include "common/Configs.h"
#include "object_msgs/DynamicObjectArray.h"
#include "object_msgs/Semantic.h"
#include "object_msgs/Shape.h"
#include "object_msgs/State.h"
#include "object_msgs/DynamicObject.h"

class ObstacleHandle
{
public:
//     explicit ObstacleHandle(const mqtt::GPSData& obs_gps, const std::string obs_id);

//  explicit ObstacleHandle(const object_msgs::DynamicObject &msgs, ros::Time timestamp);

    ObstacleHandle() = default;
    ~ObstacleHandle() = default;

    bool updataObs(const object_msgs::DynamicObject &msgs, ros::Time timestamp);

    bool updataTruck(const mqtt::GPSData& obs_gps, const std::string obs_id);

    bool init();

    // void visualization(const Obstacle& obs) const;

    Obstacle get_obsdata() const
    {
        return obs_;
    }

private:
    bool calObsData();
    bool calTruckData();

private:
    mqtt::GPSData obs_gps_; // mqtt其他车辆数据
    object_msgs::DynamicObject other_obs_;   // 感知障碍物
    std::string obs_id_;                     // 车辆id
    Obstacle obs_;                           // 转换成的障碍物信息。
    bool is_truck_;
    Obstacle_avoid oba_; // 预测轨迹
    ros::Time timestamp_;

    Param_Configs Config_; // 参数
};
