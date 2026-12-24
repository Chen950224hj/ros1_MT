/*!
 * @file planning_component.cpp
 * @brief 规划组件，程序入口
 * @author HuPeiLin
 * @date 2025-07-30
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#include "planning_component.h"
#include "../util/planning_data/planning_data.h"

namespace zpollo {
namespace planning {
PlanningComponent::~PlanningComponent()
{
    if (core_thread_.joinable())
    {
        running_ = false;
        core_thread_.join();
    }
    if (log_thread_.joinable())
    {
        {
            std::lock_guard<std::mutex> lock(log_queue_mutex_);
            log_running_ = false;
        }
        log_cv_.notify_all();
        log_thread_.join();
    }
}

bool PlanningComponent::Init()
{
    // 准备帧数据
    frame_ = std::make_shared<Frame>();

    // 初始化订阅
    chassis_sub_ = nh_.subscribe("/chassis_state", 1, &PlanningComponent::OnChassis, this);
    localization_sub_ = nh_.subscribe("/gps_data", 1, &PlanningComponent::OnLocalization, this);
    task_sub_ = nh_.subscribe("/trigger_decision2plan_task", 1, &PlanningComponent::OnTask, this);
    command_sub_ = nh_.subscribe("/trigger_decision2plan_cmd", 1, &PlanningComponent::OnCommand, this);
    param_sub_ = nh_.subscribe("/trigger_decision2plan_param", 1, &PlanningComponent::OnParam, this);
    mqtt_sub_ = nh_.subscribe("/planning_mqtt_info", 1, &PlanningComponent::OnMqtt, this);

    // 初始化发布
    control_pub_ = nh_.advertise<vehicle_plan::Plan_2_ctrl>("/trajectory_info", 1);
    decision_pub_ = nh_.advertise<common::Planning2Decision>("/des_status_info", 1);
    mqtt_pub_ = nh_.advertise<common::Planning2Mqtt>("/mqtt_status_info", 1);
    monitor_pub_ = nh_.advertise<common::Planning2Monitor>("/planning_monitor_info", 1);

    log_timer_ = nh_.createTimer(ros::Duration(0.1), &PlanningComponent::Recording, this);

    // 创建规划核心
    planning_core_ = std::make_unique<PlanningCore>();

    planning_data_ = std::make_unique<PlanningData>("planning");
    // 清理日志
    planning_data_->cleanup_logs();

    // 启动日志写线程：Recording 只入队，CSV 文件 I/O 不占用 ROS spinner/规划线程
    if (!log_thread_.joinable())
    {
        {
            std::lock_guard<std::mutex> lock(log_queue_mutex_);
            log_running_ = true;
        }
        log_thread_ = std::thread(&PlanningComponent::LogWriterLoop, this);
    }

    // 启动规划核心线程
    core_thread_ = std::thread(&PlanningComponent::RunCycle, this);

    return true;
}

void PlanningComponent::RunCycle()
{
    if (!planning_core_->Init())
    {
        ROS_ERROR("PlanningCore initialization failed");
        return;
    }

    while (running_)
    {
        frame_->timestamp = ros::Time::now();
        auto start_time = std::chrono::steady_clock::now(); // 计时开始
        // 执行规划核心
        if (planning_core_->Proc(frame_))
        {
            // 发布规划结果
            // PublishControl();
        }

        // 19 锁存期间：决策/MQTT/监控持续看到 19，但不要写回 Frame 给下一周期
        // 规划器继承（避免把 hold 自己造出的 19 当成真实 19 反复续期）。
        const bool hold19 = planning_core_->IsObstacleStop19HoldActive();
        const int real_primary_fault = frame_->des_status_info.primary_fault;
        if (hold19)
        {
            frame_->des_status_info.primary_fault =
                PLANNER_OBSTACLE_STOP_NEED_DETOUR;
        }

        // 发布规划状态至决策
        PublishDecision();

        // 发布规划状态至MQTT
        PublishMqtt();

        // 更新数据
        {
            std::lock_guard<std::mutex> lock(mutex_);
            data_manager_.update_log_data(frame_, &data_record_temp_);
            data_manager_.update_monitor_data(data_record_temp_, &monitor_msg_);
            // 发布监控消息
            PublishMonitor();
            data_record_ = data_record_temp_;
        }

        frame_->des_status_info.primary_fault = real_primary_fault;

        auto end_time = std::chrono::steady_clock::now(); // 计时结束
        frame_->planning_status.total_elapsed_time = 
            std::chrono::duration<double, std::milli>(end_time - start_time).count();

        // 规划核心执行周期：100ms
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}

// 定时任务：日志记录
void PlanningComponent::Recording(const ros::TimerEvent &event)
{
    // 只做数据快照和入队（很快），CSV 写盘放到 LogWriterLoop。
    // 避免以前在 mutex_ 内做 open/write/close 时，磁盘慢会卡住
    // RunCycle（规划循环）和 ROS spinner（订阅回调）。
    auto record = std::make_shared<DataRecord>();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        *record = data_record_;
    }

    bool dropped = false;
    {
        std::lock_guard<std::mutex> lock(log_queue_mutex_);
        if (log_queue_.size() >= kMaxQueuedLogRecords)
        {
            // 磁盘极其慢时丢最旧记录，防止队列无限增长；正常不会触发。
            log_queue_.pop_front();
            dropped = true;
        }
        log_queue_.push_back(record);
    }
    log_cv_.notify_one();

    if (dropped)
    {
        ROS_WARN_THROTTLE(2.0, "[planning][log] queue full, drop oldest record (disk slow?)");
    }
}

void PlanningComponent::LogWriterLoop()
{
    while (true)
    {
        std::shared_ptr<DataRecord> record;
        {
            std::unique_lock<std::mutex> lock(log_queue_mutex_);
            log_cv_.wait(lock, [this]
                         { return !log_queue_.empty() || !log_running_; });
            if (!log_queue_.empty())
            {
                record = log_queue_.front();
                log_queue_.pop_front();
            }
            else if (!log_running_)
            {
                break;
            }
        }
        if (record)
        {
            planning_data_->write(*record);
        }
    }
}

// 接收底盘消息
void PlanningComponent::OnChassis(const cansensor::chassis_state::ConstPtr &msg)
{
    frame_->chassis = *msg;
}

// 接收定位消息
void PlanningComponent::OnLocalization(const gpscom::Gpscom::ConstPtr &msg)
{
    frame_->localization = *msg;
}

// 接收决策任务消息
void PlanningComponent::OnTask(const common::TriggerDes2PlanTask::ConstPtr &msg)
{
    frame_->current_task = *msg;
    frame_->has_new_task = true; // 设置新任务标志
    frame_->is_record_task = true;
}

// 接收决策命令消息
void PlanningComponent::OnCommand(const common::TriggerDes2PlanCommand::ConstPtr &msg)
{
    frame_->current_command = *msg;
    frame_->has_new_command = true; // 设置新命令标志
}

void PlanningComponent::OnParam(const common::TriggerDes2PlanParam::ConstPtr &msg)
{
    frame_->current_param = *msg;
}

// 接收MQTT消息
void PlanningComponent::OnMqtt(const common::Mqtt2Planning::ConstPtr &msg)
{
    frame_->current_cooperation = *msg;
}

// 发布控制消息
void PlanningComponent::PublishControl()
{
    control_pub_.publish(frame_->trajectory_info);
}

// 发布决策消息
void PlanningComponent::PublishDecision()
{
    // std::lock_guard<std::mutex> lock(mutex_);
    live_cnt_++;
    live_cnt_ = live_cnt_ % 1024;
    frame_->des_status_info.live_cnt = live_cnt_;
    decision_pub_.publish(frame_->des_status_info);
}

// 发布MQTT消息
void PlanningComponent::PublishMqtt()
{
    mqtt_pub_.publish(frame_->mqtt_status_info);
}

// 发布监控消息
void PlanningComponent::PublishMonitor()
{
    monitor_pub_.publish(monitor_msg_);
}

} // namespace planning
} // namespace zpollo

// ROS节点入口
int main(int argc, char *argv[])
{
    ros::init(argc, argv, "planning");

    zpollo::planning::PlanningComponent component;
    if (!component.Init())
    {
        ROS_ERROR("PlanningComponent initialization failed");
        return -1;
    }

    ROS_INFO("ZL-DQ-KK-ZT115G-OOO-planning-3.0.0");

    ros::spin();
    return 0;
}
