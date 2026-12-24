
#include "path_detection.h"

PathDetection::PathDetection(const std::vector<common::TrajectoryPoint> &path,
                             const double width, const double rear_to_back,
                             const double rear_to_front, const double min_speed,
                             const double max_speed)
{
    ego_path_ = path;
    ego_width_ = width;
    ego_rear_to_back_ = rear_to_back;
    ego_rear_to_front_ = rear_to_front;
    min_speed_ = min_speed;
    max_speed_ = max_speed;
}

std::vector<std::pair<double, double>> PathDetection::calculateArrivalTimes(
    const std::vector<common::TrajectoryPoint> &path,
    double time_interval) const
{

    std::vector<std::pair<double, double>> arrival_times;
    // 使用最大速度和最小速度计算到达时间
    //        min_speed = 5.0;
    //        max_speed = 10.0;
    //        double min_speed_ms = min_speed_ / 3.6; // 转换为m/s
    //        double max_speed_ms = max_speed_ / 3.6; // 转换为m/s
    double min_speed_ms = 4.0 / 3.6; // 转换为m/s
    double max_speed_ms = 8.0 / 3.6; // 转换为m/s

    // 从起始时间开始
    double previous_time_min = 0.0;
    double previous_time_max = 0.0;
    arrival_times.push_back({0.2, 0.4}); // 初始到达时间

    // 计算每个路径点的到达时间
    for (size_t i = 1; i < path.size(); ++i)
    {
        double dx = path[i].x - path[i - 1].x;
        double dy = path[i].y - path[i - 1].y;
        double distance = std::sqrt(dx * dx + dy * dy);

        // 计算到达当前路径点的时间
        //            double min_time = previous_time_max + (distance / max_speed_ms);
        //            double max_time = previous_time_min + (distance / min_speed_ms);
        previous_time_min += (distance / max_speed_ms);
        previous_time_max += (distance / min_speed_ms);
        arrival_times.push_back({previous_time_min, previous_time_max}); // 添加到达时间
        //            cout << "1111:"<< distance << ","  << max_speed_ms << ","  << min_speed_ms << endl;
        //            cout << "0000:"<< distance / max_speed_ms << ","  << distance / min_speed_ms << endl;

        //            cout << "2222:"<< previous_time_min << ","  << previous_time_max << endl;

        // 更新前一个时间
        //            previous_time_min = min_time + time_interval;
        //            previous_time_max = max_time + time_interval;
    }
    // 返回每个路径点的最早和最晚到达时间
    return arrival_times;
}

bool PathDetection::checkPathConflict(const std::vector<Obstacle> &obstacles,
                                      double time_interval) const
{
    // 计算自车的到达时间列表
    auto self_arrival_times = calculateArrivalTimes(ego_path_, time_interval);
    std::string log_dir = "logs/plan/";
    std::string log_path = log_dir + "global_plan.log";
    std::fstream g_log;
    g_log.open(log_path,std::ios::out | std::ios::app);
    for (const Obstacle & obs: obstacles)
    {
        /*
        先检测是否在区域内部,以及一些其他筛选策略
        */
        //    if(!in_region){
        //     continue;
        //    }
        if (obs.is_moving == true){

        
        if (!obs.unreached_trajectory.empty()){
            g_log<<"车辆："<< obs.obstacle_id << "，路径起点："<< std::fixed << std::setprecision(8)<<  obs.unreached_trajectory[0].x << ","<< obs.unreached_trajectory[0].y << ","<< obs.unreached_trajectory[0].yaw*180/M_PI<< std::endl;
            g_log<<"车辆："<< obs.obstacle_id << "，路径终点："<< std::fixed << std::setprecision(8)<<  obs.unreached_trajectory.back().x << ","<< obs.unreached_trajectory.back().y << ","<< obs.unreached_trajectory.back().yaw*180/M_PI<< std::endl;
        }
        std::cout << "obs.unreached_trajectory.size(): " << obs.unreached_trajectory.size() << std::endl;
        // 计算其他车辆的到达时间列表
        auto other_arrival_times = calculateArrivalTimes(obs.unreached_trajectory,
                                                                       time_interval);

        std::cout << "ego_path_.size(): " << ego_path_.size() << std::endl;
        for (size_t i = 0; i < ego_path_.size(); ++i)
        {
            auto self_current_pose = ego_path_[i];
            PPose cur_ppose(ego_path_[i].x, ego_path_[i].y, ego_path_[i].yaw);
            auto self_outline = Math::GeometricMethod::calVehicleBox(cur_ppose,
                                                                    ego_rear_to_back_, ego_rear_to_front_, ego_width_);

            // 获取自车当前路径点的到达时间
            double self_min_time = self_arrival_times[i].first;
            double self_max_time = self_arrival_times[i].second;
            // std::cout << "self_min_time: " << self_min_time << std::endl;
            // std::cout << "self_max_time: " << self_max_time << std::endl;

            //  遍历其他车辆每个路径点
            for (size_t j = 0; j < obs.unreached_trajectory.size(); ++j)
            {
                // std::cout << "in in in"<<std::endl;
                // std::cout << "j: " << j << std::endl;
                auto other_current_pose = obs.unreached_trajectory[j];
                // cout << "in in in"<< other_vehicle.path.size() << std::endl;
                // std::cout <<"other_current_pose: "<< other_current_pose.x << "," << other_current_pose.y << std::endl;
                PPose path_point_ppose(other_current_pose.x, other_current_pose.y, other_current_pose.yaw);

                auto other_outline = Math::GeometricMethod::calVehicleBox(path_point_ppose,
                                                                         obs.obstacle_rear_to_back, obs.obstacle_rear_to_front,
                                                                         obs.obstacle_width);
                // cout << "in in in"<<std::endl;

                // 获取其他车辆当前路径点的到达时间
                double other_min_time = other_arrival_times[j].first;
                double other_max_time = other_arrival_times[j].second;
                // cout << "in in in 2"<<std::endl;

                // 检查时间重叠
                // cout << i << "," << j<< "," << self_max_time  << "<" << other_min_time << "," <<other_max_time << "<" << self_min_time << endl;
                if (!(self_max_time < other_min_time || other_max_time < self_min_time))
                {
                    // 时间重叠，检查轮廓是否碰撞
                    // cout << i << "," << j<< "," << self_max_time  << "<" << other_min_time << "," <<other_max_time << "<" << self_min_time << endl;
                    // cout <<  "pose" << "," << self_current_pose.x  << "," << self_current_pose.y << self_current_pose.yaw << "|" <<other_current_pose.x << "<" << other_current_pose.y << other_current_pose.yaw << endl;

                    if (Math::GeometricMethod::checkBoxCollision(self_outline, other_outline))
                    {
                        g_log<<"车辆："<< obs.obstacle_id << "，路径冲突点："<< std::fixed << std::setprecision(8)<<  obs.unreached_trajectory[j].x << ","<< obs.unreached_trajectory[j].y << ","<< obs.unreached_trajectory[j].yaw*180/M_PI<< std::endl;
                        g_log<<"自车路径冲突点："<< std::fixed << std::setprecision(8)<<  ego_path_[i].x << ","<< ego_path_[i].y << ","<< ego_path_[i].yaw*180/M_PI<< std::endl;
                        return true; // 存在冲突
                    }
                }
            }
        }
        }
    }
    g_log.close();
    return false; // 没有冲突
}


