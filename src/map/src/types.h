#ifndef MAP_TYPES_H
#define MAP_TYPES_H

/**
 * @file types.h
 * @brief map 包公共类型与版本号定义。
 *
 * 供 MapUpdater / VehicleStateBroadcaster / WaypointLogger 共用，
 * 避免在多个模块中重复定义结构体。
 */

#include <string>

#include <nav_msgs/Path.h>
#include <ros/ros.h>

namespace map_pkg {

/** 节点启动时打印的版本横幅（与历史版本字符串保持一致） */
static const char* const kVersion =
    "\n---------------------\nZL-DQ-KK-ZT160HEV-OOO-map-1.3.2\n---------------------\n\n";

/**
 * 位姿 / 运动学快照。
 * 当前主要用于挖机（750 / 550）位置与航向缓存；
 * 部分里程计相关字段为预留，现行逻辑主要使用 position_* 与 orientation_z。
 */
struct OdomCalculateData {
    double speed_ratio = 0.000176;       ///< 编码器比例，单位 m/encode（预留）
    double wheel_distance = 1.75;        ///< 轮距，单位 m（预留）
    double encode_sampling_time = 0.04;  ///< 采样周期，单位 s（预留）

    double position_x = 0.0;             ///< 东向 / X，单位 m
    double position_y = 0.0;             ///< 北向 / Y，单位 m
    double position_z = 0.0;             ///< 高度，单位 m
    double orientation_x = 0.0;          ///< roll，单位 rad
    double orientation_y = 0.0;          ///< pitch，单位 rad
    double orientation_z = 0.0;          ///< yaw，单位 rad
    double velocity_linear = 0.0;        ///< 线速度，单位 m/s（预留）
    double velocity_angular = 0.0;       ///< 角速度，单位 rad/s（预留）
};

/**
 * MQTT 下发的从车（他车）状态。
 * 来源话题：/planning_mqtt_info（common/Mqtt2Planning）
 */
struct TruckInfo {
    std::string id;                      ///< 车辆 ID（从中解析出 truck_N 的 N）
    double position_x = 0.0;             ///< X，单位 m
    double position_y = 0.0;             ///< Y，单位 m
    double position_z = 0.0;             ///< Z，单位 m
    double pose_r = 0.0;                 ///< roll，单位 rad
    double pose_p = 0.0;                 ///< pitch，单位 rad
    double pose_y = 0.0;                 ///< yaw，单位 rad
    nav_msgs::Path unreach_path;         ///< 该车尚未走完的轨迹（可视化用）
    ros::Time last_update_time;          ///< 最近一次更新时间（超时 3s 则隐藏）
};

}  // namespace map_pkg

#endif  // MAP_TYPES_H
