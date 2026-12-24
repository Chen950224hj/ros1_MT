/*!
 * @file planning_component.h
 * @brief 规划组件，程序入口
 * @author HuPeiLin
 * @date 2025-07-30
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#pragma once
#include <ros/ros.h>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include "../planning_base/common/frame.h"
#include "planning_core.h"
#include "../util/planning_data/planning_data_base.h"
#include "../util/planning_data/data_manager.h"
#include "../util/setting.h"


namespace zpollo {
namespace planning {

class PlanningComponent {
public:
    PlanningComponent() = default;

    ~PlanningComponent();

    // 初始化
    bool Init();

private:
    ros::NodeHandle nh_;
    
    // ROS订阅器
    ros::Subscriber chassis_sub_;
    ros::Subscriber localization_sub_;
    ros::Subscriber task_sub_;
    ros::Subscriber command_sub_;
    ros::Subscriber param_sub_;
    ros::Subscriber mqtt_sub_;
    
    // ROS发布器
    ros::Publisher control_pub_;
    ros::Publisher decision_pub_;
    ros::Publisher mqtt_pub_;
    ros::Publisher monitor_pub_;

    // 定时器
    ros::Timer log_timer_;

    // 定时任务
    void Recording(const ros::TimerEvent& event);

    // 回调函数
    void OnChassis(const cansensor::chassis_state::ConstPtr& msg);
    void OnLocalization(const gpscom::Gpscom::ConstPtr& msg);
    void OnTask(const common::TriggerDes2PlanTask::ConstPtr& msg);
    void OnCommand(const common::TriggerDes2PlanCommand::ConstPtr& msg);
    void OnParam(const common::TriggerDes2PlanParam::ConstPtr& msg);
    void OnMqtt(const common::Mqtt2Planning::ConstPtr& msg);

    // 发布消息
    void PublishControl();
    void PublishDecision();
    void PublishMqtt();
    void PublishMonitor();

    // 规划核心
    std::unique_ptr<PlanningCore> planning_core_;
    // 日志
    std::unique_ptr<PlanningDataBase> planning_data_;

    // 规划帧数据
    std::shared_ptr<Frame> frame_;
    // 日志数据管理
    DataManager data_manager_;
    DataRecord data_record_;
    DataRecord data_record_temp_;
    // 监控数据
    common::Planning2Monitor monitor_msg_;

    // 核心子线程
    void RunCycle();
    int live_cnt_ = 0;
    bool running_ = true;
    std::thread core_thread_;
    std::mutex mutex_;

    // 日志写线程：Recording 只负责拷贝入队，CSV 文件 I/O 在独立线程执行，
    // 避免磁盘慢时阻塞 ROS spinner（订阅回调）和 RunCycle（规划循环）。
    void LogWriterLoop();
    static constexpr size_t kMaxQueuedLogRecords = 10;
    std::deque<std::shared_ptr<DataRecord>> log_queue_;
    std::mutex log_queue_mutex_;
    std::condition_variable log_cv_;
    std::thread log_thread_;
    bool log_running_ = false;
};
    
} // namespace planning
} // namespace zpollo
