#include "planning_data.h"


namespace zpollo {
namespace planning {

PlanningData::~PlanningData()
{
    if (csv_output_file_.is_open())
    {
        csv_output_file_.close();
    }
}

void PlanningData::write(const DataRecord& data)
{
    if (csv_filename == "") {
        csv_filename = generate_file_name();
    }
    
    // 每次打开文件时检查大小
    if (get_file_size(csv_filename) > 10 * 1024 * 1024) { // 如果文件大于 10MB
        csv_filename = generate_file_name(); // 创建新文件名
    }

    // 追加模式打开文件
    csv_output_file_.open(csv_filename, std::ios_base::app);
    if (!csv_output_file_.is_open()) {
        std::cerr << "Error opening file: " << csv_filename << std::endl;
        return;
    }

    // 写入 CSV 文件的表头，如果是新文件
    if (csv_output_file_.tellp() == 0) { // 文件为空
        csv_output_file_ << "date_time,"
                // FromLocalization
                << "position_x,"
                << "position_y,"
                << "heading,"
                << "speed,"
                // FromChassis
                << "gear,"
                // FromDecision
                << "des_task_id,"
                << "des_reference_offset,"
                << "des_auto_driving_detour_switch,"
                << "des_auto_parking_detour_switch,"
                << "des_perception_switch,"
                << "des_is_connected,"
                << "des_sub_task_num,"
                << "des_sub1_task_type,"
                << "des_sub2_task_type,"
                << "des_region_id,"
                << "des_target_type,"
                << "des_start_x,"
                << "des_start_y,"
                << "des_start_heading,"
                << "des_target_x,"
                << "des_target_y,"
                << "des_target_heading,"
                << "des_grid_forward_speed,"
                << "des_grid_backward_speed,"
                << "des_road_sequence_name,"
                << "des_road_sequence_speed,"
                << "des_terminate_road,"
                << "des_terminate_x,"
                << "des_terminate_y,"
                << "des_terminate_heading,"
                << "des_cmd_type,"
                << "des_stop_x,"
                << "des_stop_y,"
                << "des_stop_heading,"
                << "des_actual_speed_limit,"
                // FromMqtt
                << "mqtt_vehicle_num,"
                // ToDecision
                << "plan_task_id,"
                << "plan_task_status,"
                << "plan_current_sub_task_index,"
                << "plan_finished_sub_task_index,"
                << "plan_primary_fault,"
                << "plan_secondary_fault,"
                << "plan_current_speed_limit,"
                << "plan_live_cnt,"
                // ToDecision.PlanningInfo
                << "travelled_distance,"
                << "goal_dis,"
                << "control_lat_error,"
                << "plan_lat_error,"
                << "reference_offset,"
                << "meet_flag,"
                << "car_following_model,"
                << "detour_flag,"
                << "overtaking_flag,"
                << "computing_time,"
                << "yaw_error,"
                << "stop_dis,"
                << "current_road_speed_limit,"
                << "current_road,"
                // ToDecision.ObstacleInfo
                << "obs_type,"
                << "obs_id,"
                << "obs_num,"
                << "obs_num_original,"
                << "obs_shape,"
                << "obs_speed,"
                << "obs_heading,"
                << "obs_dis,"
                << "per_start_s,"
                << "per_end_s,"
                << "per_start_l,"
                << "per_end_l,"
                << "mqtt_start_s,"
                << "mqtt_end_s,"
                << "mqtt_start_l,"
                << "mqtt_end_l,"
                // ToMqtt
                << "plan_trajectory_length,"
                // ToControl
                << "plan_mode,"
                << "plan_max_v,"
                << "plan_min_v,"
                << "plan_x,"
                << "plan_y,"
                << "plan_z,"
                << "plan_yaw,"
                << "plan_kappa,"
                << "plan_s,"
                << "plan_dkappa,"
                << "plan_ddkappa,"
                << "plan_x_derivative,"
                << "plan_y_derivative,"
                << "plan_speed,"
                << "plan_a,"
                << "plan_relative_time,"
                << "plan_da,"
                << "plan_angle,"
                << "plan_d,"
                << "plan_type,"
                << "plan_direction,"
                // planning data
                << "path_type,"
                << "ref_index,"
                << "has_ref_line,"    
                << "total_elapsed_time,"
                << "routing_elapsed_time,"
                << "traffic_elapsed_time,"
                << "plan_elapsed_time\n";
    }
    
    // 写入消息数据
    std::lock_guard<std::mutex> guard(log_mutex_);
    // 获取当前时间
    auto current_time = std::chrono::high_resolution_clock::now();
    std::time_t t = std::chrono::system_clock::to_time_t(current_time);
    std::tm now_tm = *std::localtime(&t);
    // 设置浮点数输出格式  设置为固定格式和精度为6为小数
    csv_output_file_ << std::fixed << std::setprecision(6);

    csv_output_file_ << std::put_time(&now_tm, "%Y-%m-%d-%H-%M-%S") << ","
            // FromLocalization
            << data.from_localization.position_x << ","
            << data.from_localization.position_y << ","
            << data.from_localization.heading << ","
            << data.from_localization.speed << ","
            // FromChassis
            << data.from_chassis.gear << ","
            // FromDecision
            << data.from_decision.task_id << ","
            << data.from_decision.reference_offset << ","
            << (data.from_decision.auto_driving_detour_switch ? 1 : 0) << ","
            << (data.from_decision.auto_parking_detour_switch ? 1 : 0) << ","
            << (data.from_decision.perception_switch ? 1 : 0) << ","
            << (data.from_decision.is_connected ? 1 : 0) << ","
            << data.from_decision.sub_task_num << ","
            << data.from_decision.sub1_task_type << ","
            << data.from_decision.sub2_task_type << ","
            << data.from_decision.region_id << ","
            << data.from_decision.target_type << ","
            << data.from_decision.start_x << ","
            << data.from_decision.start_y << ","
            << data.from_decision.start_heading << ","
            << data.from_decision.target_x << ","
            << data.from_decision.target_y << ","
            << data.from_decision.target_heading << ","
            << data.from_decision.grid_forward_speed << ","
            << data.from_decision.grid_backward_speed << ","
            << vec_2_str(data.from_decision.road_sequence_name) << ","
            << vec_2_str(data.from_decision.road_sequence_speed) << ","
            << data.from_decision.terminate_road << ","
            << data.from_decision.terminate_x << ","
            << data.from_decision.terminate_y << ","
            << data.from_decision.terminate_heading << ","
            << data.from_decision.cmd_type << ","
            << data.from_decision.stop_x << ","
            << data.from_decision.stop_y << ","
            << data.from_decision.stop_heading << ","
            << data.from_decision.actual_speed_limit << ","
            // FromMqtt
            << data.from_mqtt.vehicle_num << ","
            // ToDecision
            << data.to_decision.task_id << ","
            << data.to_decision.task_status << ","
            << data.to_decision.current_sub_task_index << ","
            << data.to_decision.finished_sub_task_index << ","
            << data.to_decision.primary_fault << ","
            << data.to_decision.secondary_fault << ","
            << data.to_decision.current_speed_limit << ","
            << data.to_decision.live_cnt << ","
            // ToDecision.PlanningInfo
            << data.to_decision.planning_info.travelled_distance << ","
            << data.to_decision.planning_info.goal_dis << ","
            << data.to_decision.planning_info.control_lat_error << ","
            << data.to_decision.planning_info.plan_lat_error << ","
            << data.to_decision.planning_info.reference_offset << ","
            << (data.to_decision.planning_info.meet_flag ? 1 : 0) << ","
            << (data.to_decision.planning_info.car_following_model ? 1 : 0) << ","
            << (data.to_decision.planning_info.detour_flag ? 1 : 0) << ","
            << (data.to_decision.planning_info.overtaking_flag ? 1 : 0) << ","
            << data.to_decision.planning_info.computing_time << ","
            << data.to_decision.planning_info.yaw_error << ","
            << data.to_decision.planning_info.stop_dis << ","
            << data.to_decision.planning_info.current_road_speed_limit << ","
            << data.to_decision.planning_info.current_road << ","
            // ToDecision.ObstacleInfo
            << data.to_decision.obstacle_info.obs_type << ","
            << data.to_decision.obstacle_info.obs_id << ","
            << data.planning_data.obs_num << ","
            << data.planning_data.original_obs_num << ","
            << data.to_decision.obstacle_info.obs_shape << ","
            << data.to_decision.obstacle_info.obs_speed << ","
            << data.to_decision.obstacle_info.obs_heading << ","
            << data.to_decision.obstacle_info.obs_dis << ","
            << data.to_decision.obstacle_info.per_start_s << ","
            << data.to_decision.obstacle_info.per_end_s << ","
            << data.to_decision.obstacle_info.per_start_l << ","
            << data.to_decision.obstacle_info.per_end_l << ","
            << data.to_decision.obstacle_info.mqtt_start_s << ","
            << data.to_decision.obstacle_info.mqtt_end_s << ","
            << data.to_decision.obstacle_info.mqtt_start_l << ","
            << data.to_decision.obstacle_info.mqtt_end_l << ","
            // ToMqtt
            << data.to_mqtt.trajectory_length << ","
            // ToControl
            << data.to_control.plan_mode << ","
            << data.to_control.max_v << ","
            << data.to_control.min_v << ","
            << data.to_control.x << ","
            << data.to_control.y << ","
            << data.to_control.z << ","
            << data.to_control.yaw << ","
            << data.to_control.kappa << ","
            << data.to_control.s << ","
            << data.to_control.dkappa << ","
            << data.to_control.ddkappa << ","
            << data.to_control.x_derivative << ","
            << data.to_control.y_derivative << ","
            << data.to_control.speed << ","
            << data.to_control.a << ","
            << data.to_control.relative_time << ","
            << data.to_control.da << ","
            << data.to_control.angle << ","
            << data.to_control.d << ","
            << data.to_control.type << ","
            << data.to_control.direction << ","
            // planning data
            << data.planning_data.path_type << ","
            << data.planning_data.ref_index << ","
            << (data.planning_data.has_reference_line ? 1 : 0) << ","
            << data.planning_data.total_elapsed_time << ","
            << data.planning_data.routing_elapsed_time << ","
            << data.planning_data.traffic_elapsed_time << ","
            << data.planning_data.plan_elapsed_time << "\n";

    csv_output_file_.close();
}

namespace fs = std::filesystem;
void PlanningData::cleanup_logs() 
{
    // 检查目录是否存在，如果不存在则创建
    const std::string dir_path = "./logs/plan/";
    try
    {
        if (!fs::exists(dir_path))
        {
            fs::create_directory(dir_path);
        }
    }
    catch(const std::exception& e)
    {
        std::cerr << e.what() << '\n';
    }
    
    // 计算三天前的时间点，需使用file_time_type类型的时间才能和文件最后修改时间做比较
    auto three_days_ago = fs::file_time_type::clock::now() - std::chrono::hours(24 * 3);
    
    // 获取文件路径
    std::string source_path = "./logs/plan/";

    // 遍历指定目录
    for (const auto& entry : fs::directory_iterator(source_path)) 
    {
        // 获取文件的最后修改时间
        auto file_time = fs::last_write_time(entry);
        
        // 如果文件的修改时间早于三天前
        if (file_time <= three_days_ago)
        {
            try
            {
                if (fs::is_directory(entry.path())) {
                    // 删除目录
                    fs::remove_all(entry.path());
                } else {
                    // 删除文件
                    fs::remove(entry.path());
                }
                std::cout << "Deleted: " << entry.path() << std::endl;
            }
            catch (const std::exception& e)
            {
                std::cerr << "Error deleting " << entry.path() << ": " << e.what() << std::endl;
            }
        }
    }
}

std::string PlanningData::generate_file_name()
{
    // 检查目录是否存在，如果不存在则创建
    const std::string dir_path = "./logs/plan/";
    // std::cout << dir_path << std::endl;
    try
    {
        if (!fs::exists(dir_path))
        {
            fs::create_directory(dir_path);
        }
    }
    catch(const std::exception& e)
    {
        std::cerr << e.what() << '\n';
    }

    // 获取当前时间点
    auto now = std::chrono::system_clock::now();
    auto time_t_now = std::chrono::system_clock::to_time_t(now);
    std::tm tm_now = *std::localtime(&time_t_now);

    // 格式化文件名
    std::ostringstream filename;
    filename << std::put_time(&tm_now, "%Y-%m-%d-%H-%M-%S") << ".csv";
    // 文件路径：获取工作空间路径+拼接
    std::string full_file_name = "./logs/plan/" + filename.str();

    return full_file_name;
}

} // namespace planning
} // namespace zpollo
