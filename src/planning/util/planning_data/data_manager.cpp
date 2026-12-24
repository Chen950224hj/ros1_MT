/*!
 * @file data_manager.cpp
 * @brief DataManager 
 * @author HuPeiLin
 * @date 2025-09-02
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#include "data_manager.h"

namespace zpollo {
namespace planning {

// 更新日志数据
void DataManager::update_log_data(
    const std::shared_ptr<Frame>& frame,
    DataRecord* data_record)
{
    // 输入信息
    get_localization_data(frame->localization);
    get_chassis_data(frame->chassis);
    if (frame->is_record_task)
    {
        frame->is_record_task = false;  // 重置任务标志
        get_task_data(frame->current_task);
    }
    get_cmd_data(frame->current_command);
    get_param_data(frame->current_param);
    get_mqtt_data(frame->current_cooperation);

    // 输出信息
    get_trajectory_data(frame->trajectory_info);
    get_des_status_data(frame->des_status_info);
    get_mqtt_status_data(frame->mqtt_status_info);

    // 中间信息
    get_middle_data(frame->planning_status);

    if (data_record) {
        *data_record = data_record_;
    }
}

// 更新监控数据
void DataManager::update_monitor_data(const DataRecord& data_record,
                                     common::Planning2Monitor* monitor_msg)
{
    // 获取当前时间
    auto current_time = std::chrono::high_resolution_clock::now();
    std::time_t t = std::chrono::system_clock::to_time_t(current_time);
    std::tm now_tm = *std::localtime(&t);
    std::ostringstream time_str;
    time_str << std::put_time(&now_tm, "%Y-%m-%d-%H-%M-%S");
    monitor_msg->date_time = time_str.str();

    // 定位信息
    monitor_msg->position_x = data_record.from_localization.position_x;
    monitor_msg->position_y = data_record.from_localization.position_y;
    monitor_msg->heading = data_record.from_localization.heading;
    monitor_msg->speed = data_record.from_localization.speed;

    // 底盘信息
    monitor_msg->gear = data_record.from_chassis.gear;

    // 决策信息
    monitor_msg->des_task_id = data_record.from_decision.task_id;
    monitor_msg->des_reference_offset = data_record.from_decision.reference_offset;
    // monitor_msg->auto_driving_detour_switch = data_record.from_decision.auto_driving_detour_switch;
    // monitor_msg->auto_parking_detour_switch = data_record.from_decision.auto_parking_detour_switch;
    // monitor_msg->perception_switch = data_record.from_decision.perception_switch;
    // monitor_msg->is_connected = data_record.from_decision.is_connected;
    monitor_msg->sub_task_num = data_record.from_decision.sub_task_num;
    monitor_msg->sub1_task_type = data_record.from_decision.sub1_task_type;
    monitor_msg->sub2_task_type = data_record.from_decision.sub2_task_type;

    monitor_msg->region_id = data_record.from_decision.region_id;
    monitor_msg->target_type = data_record.from_decision.target_type;
    monitor_msg->target_x = data_record.from_decision.target_x;
    monitor_msg->target_y = data_record.from_decision.target_y;
    monitor_msg->target_heading = data_record.from_decision.target_heading;
    monitor_msg->grid_forward_speed = data_record.from_decision.grid_forward_speed;
    monitor_msg->grid_backward_speed = data_record.from_decision.grid_backward_speed;

    monitor_msg->road_sequence_name = data_record.from_decision.road_sequence_name;
    monitor_msg->road_sequence_speed = data_record.from_decision.road_sequence_speed;

    monitor_msg->cmd_type = data_record.from_decision.cmd_type;
    // monitor_msg->stop_x = data_record.from_decision.stop_x;
    // monitor_msg->stop_y = data_record.from_decision.stop_y;
    // monitor_msg->stop_heading = data_record.from_decision.stop_heading;
    monitor_msg->actual_speed_limit = data_record.from_decision.actual_speed_limit;

    // mqtt信息
    monitor_msg->vehicle_num = data_record.from_mqtt.vehicle_num;

    // 规划给决策
    monitor_msg->task_id = data_record.to_decision.task_id;
    monitor_msg->task_status = data_record.to_decision.task_status;
    monitor_msg->current_sub_task_index = data_record.to_decision.current_sub_task_index;
    monitor_msg->finished_sub_task_index = data_record.to_decision.finished_sub_task_index;
    monitor_msg->primary_fault = data_record.to_decision.primary_fault;
    monitor_msg->secondary_fault = data_record.to_decision.secondary_fault;
    monitor_msg->current_speed_limit = data_record.to_decision.current_speed_limit;
    monitor_msg->live_cnt = data_record.to_decision.live_cnt;

    monitor_msg->travelled_distance = data_record.to_decision.planning_info.travelled_distance;
    monitor_msg->goal_dis = data_record.to_decision.planning_info.goal_dis;
    monitor_msg->control_lat_error = data_record.to_decision.planning_info.control_lat_error;
    monitor_msg->plan_lat_error = data_record.to_decision.planning_info.plan_lat_error;
    monitor_msg->reference_offset = data_record.to_decision.planning_info.reference_offset;
    monitor_msg->meet_flag = data_record.to_decision.planning_info.meet_flag;
    monitor_msg->car_following_model = data_record.to_decision.planning_info.car_following_model;
    monitor_msg->detour_flag = data_record.to_decision.planning_info.detour_flag;
    monitor_msg->overtaking_flag = data_record.to_decision.planning_info.overtaking_flag;
    // monitor_msg->computing_time = data_record.to_decision.planning_info.computing_time;
    monitor_msg->yaw_error = data_record.to_decision.planning_info.yaw_error;
    monitor_msg->stop_dis = data_record.to_decision.planning_info.stop_dis;
    // 挡路障碍物信息（来自 des_status_info.obs_status.outline_obs）
    monitor_msg->block_obs_id = data_record.to_decision.obstacle_info.obs_id;
    monitor_msg->block_obs_type = data_record.to_decision.obstacle_info.obs_type;
    monitor_msg->block_obs_shape = data_record.to_decision.obstacle_info.obs_shape;
    monitor_msg->block_obs_speed = data_record.to_decision.obstacle_info.obs_speed;
    monitor_msg->block_obs_heading = data_record.to_decision.obstacle_info.obs_heading;
    monitor_msg->per_start_s = data_record.to_decision.obstacle_info.per_start_s;
    monitor_msg->per_end_s = data_record.to_decision.obstacle_info.per_end_s;
    monitor_msg->per_start_l = data_record.to_decision.obstacle_info.per_start_l;
    monitor_msg->per_end_l = data_record.to_decision.obstacle_info.per_end_l;
    monitor_msg->mqtt_start_s = data_record.to_decision.obstacle_info.mqtt_start_s;
    monitor_msg->mqtt_end_s = data_record.to_decision.obstacle_info.mqtt_end_s;
    monitor_msg->mqtt_start_l = data_record.to_decision.obstacle_info.mqtt_start_l;
    monitor_msg->mqtt_end_l = data_record.to_decision.obstacle_info.mqtt_end_l;

    // 规划给mqtt
    monitor_msg->trajectory_length = data_record.to_mqtt.trajectory_length;

    // 规划给控制
    monitor_msg->plan_mode = data_record.to_control.plan_mode;

    // 规划内部信息
    monitor_msg->path_type = data_record.planning_data.path_type;
    monitor_msg->ref_index = data_record.planning_data.ref_index;

}

// 输入信息
void DataManager::get_localization_data(const gpscom::Gpscom& msg)
{
    data_record_.from_localization.position_x = msg.e;
    data_record_.from_localization.position_y = msg.n;
    data_record_.from_localization.heading = msg.Heading;
    data_record_.from_localization.speed = msg.vel;
}

void DataManager::get_chassis_data(const cansensor::chassis_state& msg)
{
    data_record_.from_chassis.gear = msg.ActualGear;
}

void DataManager::get_task_data(const common::TriggerDes2PlanTask& msg)
{
    data_record_.from_decision.task_id = msg.task_id;
    data_record_.from_decision.reference_offset = msg.reference_offset;
    data_record_.from_decision.auto_driving_detour_switch = msg.auto_driving_detour_switch;
    data_record_.from_decision.auto_parking_detour_switch = msg.auto_parking_detour_switch;
    data_record_.from_decision.perception_switch = msg.perception_switch;
    data_record_.from_decision.is_connected = msg.is_connected;
    data_record_.from_decision.sub_task_num = msg.sub_task.size();
    
    auto get_filename = [](const std::string& file_path) {
        std::filesystem::path path_(file_path);
        return path_.stem().string();
    };

    auto one_task_judge = [&get_filename](const common::TaskType& sub_task,
                             DataRecord& data_record) {
        switch (sub_task.type)
        {
        case 1:
            data_record.from_decision.road_sequence_name.clear();
            data_record.from_decision.road_sequence_speed.clear();
            for (auto& traj_info : sub_task.driving_info.traj_info)
            {
                data_record.from_decision.road_sequence_name.push_back(
                    get_filename(traj_info.traj_name));
                data_record.from_decision.road_sequence_speed.push_back(
                    traj_info.limit_vel);
            }
            data_record.from_decision.terminate_road = sub_task.driving_info.terminate_point.RoadCodeStr;
            data_record.from_decision.terminate_x = sub_task.driving_info.terminate_point.stop_pose.position_x;
            data_record.from_decision.terminate_y = sub_task.driving_info.terminate_point.stop_pose.position_y;
            data_record.from_decision.terminate_heading = sub_task.driving_info.terminate_point.stop_pose.heading;

            data_record.from_decision.region_id = 0;
            data_record.from_decision.target_type = 0;
            data_record.from_decision.start_x = 0;
            data_record.from_decision.start_y = 0;
            data_record.from_decision.start_heading = 0;
            data_record.from_decision.target_x = 0;
            data_record.from_decision.target_y = 0;
            data_record.from_decision.target_heading = 0;
            data_record.from_decision.grid_forward_speed = 0;
            data_record.from_decision.grid_backward_speed = 0;
            break;

        case 2:
            data_record.from_decision.region_id = sub_task.parking_info.region_id;
            data_record.from_decision.target_type = sub_task.parking_info.type;
            data_record.from_decision.start_x = sub_task.parking_info.start_pose.position_x;
            data_record.from_decision.start_y = sub_task.parking_info.start_pose.position_y;
            data_record.from_decision.start_heading = sub_task.parking_info.start_pose.heading;
            data_record.from_decision.target_x = sub_task.parking_info.target_pose.position_x;
            data_record.from_decision.target_y = sub_task.parking_info.target_pose.position_y;
            data_record.from_decision.target_heading = sub_task.parking_info.target_pose.heading;
            data_record.from_decision.grid_forward_speed = sub_task.parking_info.forward_limit_vel;
            data_record.from_decision.grid_backward_speed = sub_task.parking_info.backward_limit_vel;

            data_record.from_decision.road_sequence_name.clear();
            data_record.from_decision.road_sequence_speed.clear();
            data_record.from_decision.terminate_road = "";
            data_record.from_decision.terminate_x = 0;
            data_record.from_decision.terminate_y = 0;
            data_record.from_decision.terminate_heading = 0;
            break;

        case 3:
            data_record.from_decision.road_sequence_name.clear();
            data_record.from_decision.road_sequence_speed.clear();
            for (auto& traj_info : sub_task.mixing_info.traj_info)
            {
                data_record.from_decision.road_sequence_name.push_back(
                    get_filename(traj_info.traj_name));
                data_record.from_decision.road_sequence_speed.push_back(
                    traj_info.limit_vel);
            }
            data_record.from_decision.terminate_road = "";
            data_record.from_decision.terminate_x = 0;
            data_record.from_decision.terminate_y = 0;
            data_record.from_decision.terminate_heading = 0;

            data_record.from_decision.region_id = 0;
            data_record.from_decision.target_type = 0;
            data_record.from_decision.start_x = 0;
            data_record.from_decision.start_y = 0;
            data_record.from_decision.start_heading = 0;
            data_record.from_decision.target_x = 0;
            data_record.from_decision.target_y = 0;
            data_record.from_decision.target_heading = 0;
            data_record.from_decision.grid_forward_speed = 0;
            data_record.from_decision.grid_backward_speed = 0;
            break;

        default:
            data_record.from_decision.region_id = 0;
            data_record.from_decision.target_type = 0;
            data_record.from_decision.start_x = 0;
            data_record.from_decision.start_y = 0;
            data_record.from_decision.start_heading = 0;
            data_record.from_decision.target_x = 0;
            data_record.from_decision.target_y = 0;
            data_record.from_decision.target_heading = 0;
            data_record.from_decision.grid_forward_speed = 0;
            data_record.from_decision.grid_backward_speed = 0;
            data_record.from_decision.road_sequence_name.clear();
            data_record.from_decision.road_sequence_speed.clear();
            data_record.from_decision.terminate_road = "";
            data_record.from_decision.terminate_x = 0;
            data_record.from_decision.terminate_y = 0;
            data_record.from_decision.terminate_heading = 0;
            std::cout << "子任务类型错误:" << sub_task.type << std::endl;
            break;
        }
    };

    auto two_task_judge = [&get_filename](const common::TaskType& sub_task,
                             DataRecord& data_record) {
        switch (sub_task.type)
        {
        case 1:
            data_record.from_decision.road_sequence_name.clear();
            data_record.from_decision.road_sequence_speed.clear();
            for (auto& traj_info : sub_task.driving_info.traj_info)
            {
                data_record.from_decision.road_sequence_name.push_back(
                    get_filename(traj_info.traj_name));
                data_record.from_decision.road_sequence_speed.push_back(
                    traj_info.limit_vel);
            }
            data_record.from_decision.terminate_road = sub_task.driving_info.terminate_point.RoadCodeStr;
            data_record.from_decision.terminate_x = sub_task.driving_info.terminate_point.stop_pose.position_x;
            data_record.from_decision.terminate_y = sub_task.driving_info.terminate_point.stop_pose.position_y;
            data_record.from_decision.terminate_heading = sub_task.driving_info.terminate_point.stop_pose.heading;
            break;

        case 2:
            data_record.from_decision.region_id = sub_task.parking_info.region_id;
            data_record.from_decision.target_type = sub_task.parking_info.type;
            data_record.from_decision.start_x = sub_task.parking_info.start_pose.position_x;
            data_record.from_decision.start_y = sub_task.parking_info.start_pose.position_y;
            data_record.from_decision.start_heading = sub_task.parking_info.start_pose.heading;
            data_record.from_decision.target_x = sub_task.parking_info.target_pose.position_x;
            data_record.from_decision.target_y = sub_task.parking_info.target_pose.position_y;
            data_record.from_decision.target_heading = sub_task.parking_info.target_pose.heading;
            data_record.from_decision.grid_forward_speed = sub_task.parking_info.forward_limit_vel;
            data_record.from_decision.grid_backward_speed = sub_task.parking_info.backward_limit_vel;
            break;

        case 3:
            data_record.from_decision.road_sequence_name.clear();
            data_record.from_decision.road_sequence_speed.clear();
            for (auto& traj_info : sub_task.mixing_info.traj_info)
            {
                data_record.from_decision.road_sequence_name.push_back(
                    get_filename(traj_info.traj_name));
                data_record.from_decision.road_sequence_speed.push_back(
                    traj_info.limit_vel);
            }
            break;
            
        default:
            std::cout << "子任务类型错误:" << sub_task.type << std::endl;
            break;
        }
    };

    switch (msg.sub_task.size())
    {
    case 0:
        data_record_.from_decision.sub1_task_type = 0;
        data_record_.from_decision.sub2_task_type = 0;

        data_record_.from_decision.region_id = 0;
        data_record_.from_decision.target_type = 0;
        data_record_.from_decision.start_x = 0;
        data_record_.from_decision.start_y = 0;
        data_record_.from_decision.start_heading = 0;
        data_record_.from_decision.target_x = 0;
        data_record_.from_decision.target_y = 0;
        data_record_.from_decision.target_heading = 0;
        data_record_.from_decision.grid_forward_speed = 0;
        data_record_.from_decision.grid_backward_speed = 0;

        data_record_.from_decision.road_sequence_name.clear();
        data_record_.from_decision.road_sequence_speed.clear();
        data_record_.from_decision.terminate_road = "";
        data_record_.from_decision.terminate_x = 0;
        data_record_.from_decision.terminate_y = 0;
        data_record_.from_decision.terminate_heading = 0;

        // std::cout << "子任务数量错误:0" << std::endl;
        break;
    
    case 1:
        data_record_.from_decision.sub1_task_type = msg.sub_task[0].type;
        data_record_.from_decision.sub2_task_type = 0;
        one_task_judge(msg.sub_task[0], data_record_);
        break;

    case 2:
        data_record_.from_decision.sub1_task_type = msg.sub_task[0].type;
        data_record_.from_decision.sub2_task_type = msg.sub_task[1].type;
        two_task_judge(msg.sub_task[0], data_record_);
        two_task_judge(msg.sub_task[1], data_record_);
        break;

    default:
        if (msg.sub_task.size() > 2)
        {
            data_record_.from_decision.sub1_task_type = msg.sub_task[0].type;
            data_record_.from_decision.sub2_task_type = msg.sub_task[1].type;
            two_task_judge(msg.sub_task[0], data_record_);
            two_task_judge(msg.sub_task[1], data_record_);
        }
        break;
    }
}

void DataManager::get_cmd_data(const common::TriggerDes2PlanCommand& msg)
{
    data_record_.from_decision.cmd_type = msg.active_command.type;
    data_record_.from_decision.stop_x = msg.active_command.stop_pose.position_x;
    data_record_.from_decision.stop_y = msg.active_command.stop_pose.position_y;
    data_record_.from_decision.stop_heading = msg.active_command.stop_pose.heading;
}

void DataManager::get_param_data(const common::TriggerDes2PlanParam& msg)
{
    data_record_.from_decision.actual_speed_limit = msg.limit_vel;
}

void DataManager::get_mqtt_data(const common::Mqtt2Planning& msg)
{
    data_record_.from_mqtt.vehicle_num = msg.sub_vehicle.size();
}

// 输出信息
void DataManager::get_trajectory_data(const vehicle_plan::Plan_2_ctrl& trajectory)
{
    data_record_.to_control.plan_mode = trajectory.plan_mode;
    data_record_.to_control.max_v = trajectory.max_v;
    data_record_.to_control.min_v = trajectory.min_v;

    if (!trajectory.trajectory_points.empty())
    {
        data_record_.to_control.x = trajectory.trajectory_points[0].x;
        data_record_.to_control.y = trajectory.trajectory_points[0].y;
        data_record_.to_control.z = trajectory.trajectory_points[0].z;
        data_record_.to_control.yaw = trajectory.trajectory_points[0].yaw;
        data_record_.to_control.kappa = trajectory.trajectory_points[0].kappa;
        data_record_.to_control.s = trajectory.trajectory_points[0].s;
        data_record_.to_control.dkappa = trajectory.trajectory_points[0].dkappa;
        data_record_.to_control.ddkappa = trajectory.trajectory_points[0].ddkappa;
        data_record_.to_control.x_derivative = trajectory.trajectory_points[0].x_derivative;
        data_record_.to_control.y_derivative = trajectory.trajectory_points[0].y_derivative;
        data_record_.to_control.speed = trajectory.trajectory_points[0].speed;
        data_record_.to_control.a = trajectory.trajectory_points[0].a;
        data_record_.to_control.relative_time = trajectory.trajectory_points[0].relative_time;
        data_record_.to_control.da = trajectory.trajectory_points[0].da;
        data_record_.to_control.angle = trajectory.trajectory_points[0].angle;
        data_record_.to_control.d = trajectory.trajectory_points[0].d;
        data_record_.to_control.type = trajectory.trajectory_points[0].type;
        // data_record_.to_control.direction = trajectory.trajectory_points[0].direction;
    }
}

void DataManager::get_des_status_data(const common::Planning2Decision& des_status)
{
    data_record_.to_decision.task_id = des_status.task_id;
    data_record_.to_decision.task_status = des_status.task_status;
    data_record_.to_decision.current_sub_task_index = des_status.current_sub_task_index;
    data_record_.to_decision.finished_sub_task_index = des_status.finished_sub_task_index;
    data_record_.to_decision.primary_fault = des_status.primary_fault;
    data_record_.to_decision.secondary_fault = des_status.secondary_fault;
    data_record_.to_decision.current_speed_limit = des_status.current_speed_limit;
    data_record_.to_decision.live_cnt = des_status.live_cnt;

    data_record_.to_decision.planning_info.travelled_distance = des_status.plan_status.travelled_distance;
    data_record_.to_decision.planning_info.goal_dis = des_status.plan_status.goal_dis;
    data_record_.to_decision.planning_info.control_lat_error = des_status.plan_status.control_lat_error;
    data_record_.to_decision.planning_info.plan_lat_error = des_status.plan_status.plan_lat_error;
    data_record_.to_decision.planning_info.reference_offset = des_status.plan_status.reference_offset;
    data_record_.to_decision.planning_info.meet_flag = des_status.plan_status.meet_flag;
    data_record_.to_decision.planning_info.car_following_model = des_status.plan_status.car_following_model;
    data_record_.to_decision.planning_info.detour_flag = des_status.plan_status.detour_flag;
    data_record_.to_decision.planning_info.overtaking_flag = des_status.plan_status.overtaking_flag;
    data_record_.to_decision.planning_info.computing_time = des_status.plan_status.computing_time;
    data_record_.to_decision.planning_info.yaw_error = des_status.plan_status.yaw_error;
    data_record_.to_decision.planning_info.stop_dis = des_status.plan_status.stop_dis;
    data_record_.to_decision.planning_info.current_road_speed_limit = des_status.plan_status.current_road_limit.limit_vel;
    data_record_.to_decision.planning_info.current_road = des_status.plan_status.current_road_limit.traj_name;

    data_record_.to_decision.obstacle_info.obs_dis = des_status.obs_status.obs_dis;
    data_record_.to_decision.obstacle_info.per_start_s = des_status.obs_status.per_start_s;
    data_record_.to_decision.obstacle_info.per_end_s = des_status.obs_status.per_end_s;
    data_record_.to_decision.obstacle_info.per_start_l = des_status.obs_status.per_start_l;
    data_record_.to_decision.obstacle_info.per_end_l = des_status.obs_status.per_end_l;
    data_record_.to_decision.obstacle_info.mqtt_start_s = des_status.obs_status.mqtt_start_s;
    data_record_.to_decision.obstacle_info.mqtt_end_s = des_status.obs_status.mqtt_end_s;
    data_record_.to_decision.obstacle_info.mqtt_start_l = des_status.obs_status.mqtt_start_l;
    data_record_.to_decision.obstacle_info.mqtt_end_l = des_status.obs_status.mqtt_end_l;

    // 挡路障碍物详细信息（来自 obs_status.outline_obs）
    data_record_.to_decision.obstacle_info.obs_id = des_status.obs_status.outline_obs.id;
    data_record_.to_decision.obstacle_info.obs_type = des_status.obs_status.outline_obs.semantic.type;
    data_record_.to_decision.obstacle_info.obs_shape = des_status.obs_status.outline_obs.shape.type;
    data_record_.to_decision.obstacle_info.obs_speed = des_status.obs_status.outline_obs.state.twist_covariance.twist.linear.x;
    {
        const auto &q = des_status.obs_status.outline_obs.state.pose_covariance.pose.orientation;
        double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        data_record_.to_decision.obstacle_info.obs_heading = std::atan2(siny_cosp, cosy_cosp) * 180.0 / M_PI;
    }
}

void DataManager::get_mqtt_status_data(const common::Planning2Mqtt& mqtt_status)
{
    data_record_.to_mqtt.trajectory_length = mqtt_status.vehicle_info.unreached_trajectory.size();
}

// 中间信息
void DataManager::get_middle_data(const PlanningStatus& planning_status)
{
    data_record_.planning_data.path_type = planning_status.path_type;
    data_record_.planning_data.ref_index = planning_status.ref_index;
    data_record_.planning_data.has_reference_line = planning_status.has_reference_line;
    data_record_.planning_data.obs_num = planning_status.obs_num;
    data_record_.planning_data.original_obs_num = planning_status.original_obs_num;
    data_record_.planning_data.total_elapsed_time = planning_status.total_elapsed_time;
    data_record_.planning_data.routing_elapsed_time = planning_status.routing_elapsed_time;
    data_record_.planning_data.traffic_elapsed_time = planning_status.traffic_elapsed_time;
    data_record_.planning_data.plan_elapsed_time = planning_status.plan_elapsed_time;
}

}  // namespace planning
}  // namespace zpollo