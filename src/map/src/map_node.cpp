/**
 * @file map_node.cpp
 * @brief map 节点入口。
 *
 * 启动：
 *   1. MapUpdater      扫描 traj_files，按衔接关系分组后发布 latched /paths_markers
 *   2. VehicleStateBroadcaster  本车/挖机/从车 TF 与标签（20 Hz 线程）
 *   3. WaypointLogger  GPS 采点（回调由 broadcaster 线程 spinOnce 驱动）
 */

#include <cstdio>
#include <locale.h>
#include <stdexcept>
#include <thread>

#include <ros/ros.h>

#include "bag_recorder.h"
#include "map_updater.h"
#include "types.h"
#include "vehicle_state_broadcaster.h"
#include "waypoint_logger.h"

int main(int argc, char** argv)
{
    setlocale(LC_ALL, "zh_CN.UTF-8");
    std::printf("%s", map_pkg::kVersion);

    ros::init(argc, argv, "bring_updater");

    try {
        ros::NodeHandle nh;
        ROS_INFO("=== map node starting ===");

        // 轨迹目录通过节点私有参数 ~traj_dir 配置，默认 "traj_files"
        map_pkg::MapUpdater map_updater(nh);
        map_pkg::VehicleStateBroadcaster vehicle_broadcaster(nh);
        map_pkg::WaypointLogger waypoint_logger(nh);
        // 通过 /planning_monitor_info 触发诊断 bag 录制（独立线程，不占 planning）
        map_pkg::BagRecorder bag_recorder(nh);

        // 启动时发一次 latched MarkerArray，GUI 后订阅也能收到
        map_updater.publishTrajectories();

        std::thread broadcaster_thread([&]() {
            ROS_INFO("callback spinner thread started");
            ros::Rate spinner_rate(20.0);
            while (ros::ok()) {
                ros::spinOnce();  // 只驱动回调(录轨迹)，不发布 TF/标签
                spinner_rate.sleep();
            }
            ROS_INFO("callback spinner thread finished");
        });

        // MapUpdater 1 Hz 检查 traj 目录变化，变化时重新加载并发布
        std::thread map_thread([&]() {
            ROS_INFO("MapUpdater thread started");
            try {
                map_updater.run();
            } catch (const std::exception& e) {
                ROS_ERROR("MapUpdater thread exception: %s", e.what());
            }
            ROS_INFO("MapUpdater thread finished");
        });

        // 诊断 bag 录制线程：订阅 /planning_monitor_info 判断启停
        std::thread bag_thread([&]() {
            ROS_INFO("BagRecorder thread started");
            try {
                bag_recorder.run();
            } catch (const std::exception& e) {
                ROS_ERROR("BagRecorder thread exception: %s", e.what());
            }
            ROS_INFO("BagRecorder thread finished");
        });

        ROS_INFO("=== map threads started ===");

        if (map_thread.joinable()) {
            map_thread.join();
        }
        if (broadcaster_thread.joinable()) {
            broadcaster_thread.join();
        }
        if (bag_thread.joinable()) {
            bag_thread.join();
        }

        ROS_INFO("=== map node finished ===");
    } catch (const std::exception& e) {
        ROS_ERROR("Main exception: %s", e.what());
        return 1;
    }

    return 0;
}