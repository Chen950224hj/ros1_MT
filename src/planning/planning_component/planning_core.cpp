/*!
 * @file planning_core.cpp
 * @brief 规划核心，主流程
 * @author HuPeiLin
 * @date 2025-07-30
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#include "planning_core.h"
#include "../mine_traffic_rule/traffic_rules/dynamic_traffic_rule.h"
#include "../planner/lane_follow_planner.h"

namespace zpollo {
namespace planning {

PlanningCore::PlanningCore()
{
    // Init();
}

bool PlanningCore::Init()
{
    // 初始化各子系统
    global_routing_ = std::make_unique<GlobalRouting>();
    ref_line_provider_ = std::make_unique<ReferenceLineProvider>();
    traffic_rule_manager_ = std::make_unique<DynamicTrafficRule>();
    // scenario_manager_ = std::make_unique<ScenarioManager>();
    planner_ = std::make_unique<LaneFollowPlanner>(); // 默认使用行车规划器
    // topic_processer_ = std::make_unique<TopicProcessor>();

    // 初始化障碍物
    if (!planner_->Init())
    {
        return false;
    }
    //     PlanningTarget planning_target();
    // frame->planning_target = std::move(planning_target);
    return true;
}

bool PlanningCore::Proc(std::shared_ptr<Frame> frame)
{
    // 1. 更新外部输入，暂时采用Frame类单例复用模式
    auto start_time = std::chrono::steady_clock::now(); // 计时开始

    frame->mqtt_status_info.vehicle_info.unreached_trajectory.clear();
    frame->mqtt_status_info.header.stamp = ros::Time::now();
    frame->des_status_info.header.stamp = ros::Time::now();

    int cmd = frame->current_command.active_command.type;
    if (cmd == 9)
    {
        frame->des_status_info.primary_fault = 0;
    }
    // std::cout << "cmd_stage11111111111111111---:" << cmd << std::endl;

    // 有新任务或者是泊车路径冲突时执行
    if (frame->has_new_task || frame->des_status_info.primary_fault == 5)
    {
        frame->des_status_info.primary_fault = 0;
        planner_->setAllObstacles(4);
        // frame->has_new_command = false;  // 重置动作标志
        // 2. 全局路由路径生成
        frame->routing_infos = global_routing_->GenerateRoutingInfo(frame->current_task,
                                                                    frame->localization);
        frame->des_status_info.primary_fault = global_routing_->get_routing_fault();
        
        frame->planning_status.region_ids = global_routing_->get_region_ids();

        frame->has_new_task = false;  // 重置任务标志
        if (frame->des_status_info.primary_fault != 0)
        {
            planner_->Stop(frame);
            return false;
        }

        // 3. 生成并绑定参考线
        frame->reference_lines = ref_line_provider_->GetReferenceLineInfo(frame->routing_infos);

        frame->des_status_info.task_status = 0;
        frame->planning_status.ref_index = 0;
        // 新任务：子任务进度与绕障来源复位(避免沿用上一个任务的反馈值)
        frame->planning_status.current_sub_task_index = -1;
        frame->planning_status.finished_sub_task_index = -1;
        frame->planning_status.detour_source = static_cast<int>(DetourSource::NONE);
        frame->des_status_info.current_sub_task_index = -1;
        frame->des_status_info.finished_sub_task_index = -1;
        if (!frame->reference_lines.empty())
        {
            frame->planning_status.has_reference_line = true;
            // 决策侧完成判定（Safety::IsTrajEnd）用 SafeStrToUll 比较「调度任务id」与
            // 「规划回传task_id」。UI轨迹跟踪任务决策固定下发 task_id="1"，而测试环境
            // 无调度任务时 dispatch_task.task_id 为空（SafeStrToUll=0），0!=1 导致
            // 仿真模式下 cond1 恒假、任务永远无法判完成。将 UI 固定哨兵 "1" 归一为
            // "0" 使数值比对成立（0==0）；调度任务正常下发真实 id，原样回显不受影响。
            frame->des_status_info.task_id =
                (frame->current_task.task_id == "1")
                    ? "0"
                    : frame->current_task.task_id;
            // std::cout << "task_id:" << frame->des_status_info.task_id << std::endl;
        }

        std::vector<double> acc_s;
        PlanningTarget planning_target(0, 0, acc_s);
        frame->planning_target = std::move(planning_target);
    }

    auto routing_time = std::chrono::steady_clock::now();
    frame->planning_status.routing_elapsed_time =
        std::chrono::duration<double, std::milli>(routing_time - start_time).count();

    // std::cout << "cmd_stage22222222222222222---:" << cmd << std::endl;
    
    
    if (frame->reference_lines.empty())
    {
        frame->planning_status.has_reference_line = false;
        planner_->Stop(frame);
        // std::cout << "reference_lines is empty!!!" << std::endl;
        return false;
    }
    // 4. 处理交通规则

    traffic_rule_manager_->ApplyRule(frame);

    auto traffic_time = std::chrono::steady_clock::now();
    frame->planning_status.traffic_elapsed_time =
    std::chrono::duration<double, std::milli>(traffic_time - routing_time).count();

    // std::cout << "traffic compute time:" << frame->planning_status.traffic_elapsed_time << "ms" << std::endl;
    /* 后面完善
    // 5. 根据场景执行规划
    scenario_manager_->UpdateScenario(frame);
    auto scenario = scenario_manager_->GetCurrentScenario();

    // 6. 特定场景的规划
    return scenario->Process(frame);
    */
    // std::cout << "cmd_stage33333333333333333---:" << cmd << std::endl;
    
    // 任务完成不执行后续实时规划，直接返回
    if (frame->des_status_info.task_status == 3)
    {
        if (frame->des_status_info.primary_fault == 22)
        {
            frame->des_status_info.primary_fault = PLANNER_SUCCESS;
        }
        planner_->Stop(frame);
        return true;
    } 

    // 从未下发动作 1（开启任务）且 task_status=0：不执行实时规划。
    // 只拦“未开任务”，不影响 task_status=1 的正常任务和 task_status=2 的暂停。
    if (cmd == 0 && frame->des_status_info.task_status == 0)
    {
        planner_->Stop(frame);
        return false;
    }

    // 执行实时规划
    if ( cmd == 9 || cmd == 6 )
    {
        planner_->Stop(frame);
        return false;
    }
    else if (!planner_->RunOnce(frame))
    {
        std::cout << "planner_->RunOnce(frame)!!!" << std::endl;
        planner_->Stop(frame);
        return false;
    }

    // std::cout << "cmd_stage44444444444444444---:" << cmd << std::endl;
    
    auto plan_time = std::chrono::steady_clock::now();
    frame->planning_status.plan_elapsed_time =
        std::chrono::duration<double, std::milli>(plan_time - traffic_time).count();

    // 话题录制
    if (!topic_processer_.Process(frame))
    {
        std::cout << "Fail to record topic!!!" << std::endl;
    }

    return true;
}

} // namespace planning
} // namespace zpollo
