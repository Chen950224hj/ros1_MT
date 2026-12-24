/*!
 * @file topic_record_processor.cpp
 * @brief 话题记录流程
 * @author HuPeiLin
 * @date 2025-09-17
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#include "topic_record_processor.h"

namespace zpollo {
namespace planning {

namespace
{
// 临时关闭 rosbag 话题录制：stopRecording() 里的 waitpid 会阻塞规划线程
// （rosbag 收到 SIGINT 后 flush/写 index），导致 total_elapsed_time 出现
// 数百 ms 的尖峰；启动时的 run_rm() 也一并关闭。
// 需要恢复录制时把 kEnableRosbagRecord 改回 true。
constexpr bool kEnableRosbagRecord = false;
} // namespace

TopicProcessor::TopicProcessor()
{
    Init();
}

bool TopicProcessor::Init()
{
    if (!kEnableRosbagRecord)
    {
        return true;
    }

    const std::string ConfigDir = "./logs/plan/bag/";

    // Check and create Config directory
    if (!std::filesystem::exists(ConfigDir))
    {
        std::filesystem::create_directory(ConfigDir);
    }
    rosbag_controller_ = std::make_unique<RosbagController>(ConfigDir);
    rosbag_controller_->run_rm();

    return true;
}

bool TopicProcessor::Process(std::shared_ptr<Frame>& frame)
{
    if (!kEnableRosbagRecord)
    {
        return true;
    }

    obs_dis_ = std::min(frame->des_status_info.obs_status.per_start_s,
        frame->des_status_info.obs_status.mqtt_start_s);
        
    if (obs_dis_ >= kStopDistance)
    {
        obs_bag_dis_ = obs_dis_ + 100.0;
    }

    // 话题录制触发条件
    auto is_record = (obs_dis_ < kStopDistance && std::abs(obs_dis_ - obs_bag_dis_) >=1.0)
                     || frame->des_status_info.primary_fault == 19
                     || frame->des_status_info.plan_status.detour_flag
                     || frame->des_status_info.plan_status.overtaking_flag;
    
    if (!isRecording_ && is_record)
    {
        std::vector<std::string> topics = {
            "/global_obstacles",
            "/gps_data",
            "/chassis_state",
            "/truck1_pos",
            "/truck2_pos",
            "/truck3_pos",
            "/plan_info_ctrl",
            "/mpc_control",
            "/obstacle_cloud_cluster",
            "/xsj/obstacle/vehicle_obstacles",
            "/xsj/planning/dynamic_waypoints_vis"
        };
        rosbag_controller_->setTopics(topics);
        // 开始录制
        // 获取当前时间点
        auto now = std::chrono::system_clock::now();
        auto time_t_now = std::chrono::system_clock::to_time_t(now);
        std::tm tm_now = *std::localtime(&time_t_now);
        // 格式化文件名
        std::ostringstream filename;
        filename << "status:"<< std::to_string(frame->des_status_info.primary_fault) << "-" << std::put_time(&tm_now, "%Y-%m-%d-%H-%M-%S") << ".bag";
        // 文件路径拼接
        std::string full_file_name = filename.str();
        rosbag_controller_->startRecording(full_file_name);
        isRecording_ = true;
        recordingStartTime_ = std::chrono::steady_clock::now();
        obs_bag_dis_ = obs_dis_;
        std::cout << "Recording started." << std::endl;
    } 
    else if (isRecording_) 
    {
        // 检查停止录制的条件
        auto currentTime = std::chrono::steady_clock::now();
        auto elapsedSeconds = std::chrono::duration_cast<std::chrono::seconds>(currentTime - recordingStartTime_).count();

        if (frame->des_status_info.plan_status.detour_flag)
        {
            return true;
        }
        if (frame->des_status_info.plan_status.overtaking_flag) return true;

        if (elapsedSeconds >= kRecordTime) {
            // 停止录制
            rosbag_controller_->stopRecording();
            isRecording_ = false;
            std::cout << "Recording stopped." << std::endl;
        }
    }

    return true;
}

} // namespace planning
} // namespace zpollo
