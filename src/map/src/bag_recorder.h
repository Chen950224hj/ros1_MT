#ifndef MAP_BAG_RECORDER_H
#define MAP_BAG_RECORDER_H

/**
 * @file bag_recorder.h
 * @brief 通过 /planning_monitor_info 判断触发条件，在 map 节点内独立线程录制诊断 bag。
 *
 * 触发逻辑沿用 planning 原 TopicProcessor：
 *   obs_dis = min(per_start_s, mqtt_start_s)
 *   obs_dis < 40m 且相对上次录制起点变化 >= 1m
 *   或 primary_fault == 19（障碍停车需绕障）
 *   或 detour_flag / overtaking_flag
 * 单次录制 5s，绕障/超车期间不因 5s 超时停止。
 */

#include <ros/ros.h>
#include <common/Planning2Monitor.h>

#include <sys/types.h>

#include <chrono>
#include <mutex>
#include <string>
#include <vector>

namespace map_pkg {

class BagRecorder {
public:
    explicit BagRecorder(ros::NodeHandle& nh);
    ~BagRecorder();

    /** 阻塞循环：10Hz 检查最新监控数据并启停 rosbag */
    void run();

private:
    void monitorCallback(const common::Planning2Monitor& msg);
    void startRecording(const common::Planning2Monitor& msg, double obs_dis);
    void stopRecording();
    void ensureDir(const std::string& dir) const;
    /** 清理 bag：按保留天数 + 目录总大小上限删除旧文件 */
    void cleanupBags();

    ros::NodeHandle& nh_;
    ros::Subscriber sub_monitor_;

    std::mutex mutex_;                    ///< 保护 latest_/has_latest_/latest_stamp_
    common::Planning2Monitor latest_;     ///< 最新监控数据快照
    bool has_latest_ = false;
    ros::Time latest_stamp_;

    // 以下状态只在 run() 线程读写
    pid_t record_pid_ = -1;
    bool recording_ = false;
    double obs_bag_dis_ = 0.0;
    std::chrono::steady_clock::time_point recording_start_;

    std::string bag_dir_;
    std::string bag_compression_ = "bz2";  ///< rosbag 内置压缩: lz4 / bz2 / none
    std::vector<std::string> topics_;

    // bag 清理策略（私有参数可配）
    int bag_cleanup_days_ = 3;                 ///< 保留天数，<=0 不按时间清理
    double bag_max_size_gb_ = 5.0;             ///< 目录总大小上限 GB，<=0 不按大小清理
    double bag_cleanup_interval_sec_ = 600.0;  ///< 周期清理间隔
    std::chrono::steady_clock::time_point last_cleanup_;
};

}  // namespace map_pkg

#endif  // MAP_BAG_RECORDER_H
