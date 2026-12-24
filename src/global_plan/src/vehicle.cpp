#include <cmath>
#include <vector>
#include <limits>
#include <iostream>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Point.h>

// 定义车辆结构体
struct Vehicle {
    std::vector<geometry_msgs::Pose> path; // 车辆已知路径，后轮中心点
    double length; // 车辆长度
    double width; // 车辆宽度
    double min_speed; // 最小速度 (km/h)
    double max_speed; // 最大速度 (km/h)
    double front_to_rear; // 后轮中心到车头的距离
    double rear_to_tail; // 后轮中心到车尾的距离

    // 获取车辆轮廓
    std::vector<geometry_msgs::Point> getOutline(const geometry_msgs::Pose& vehicle_pose) const {
        std::vector<geometry_msgs::Point> outline(4);
        double theta = vehicle_pose.orientation.z; // 使用四元数或改变为角度的表示
        double half_width = width / 2.0;

        // 计算四个顶点的坐标
        outline[0].x = vehicle_pose.position.x - rear_to_tail * cos(theta) - half_width * sin(theta); // 左尾
        outline[0].y = vehicle_pose.position.y - rear_to_tail * sin(theta) + half_width * cos(theta);

        outline[1].x = vehicle_pose.position.x - rear_to_tail * cos(theta) + half_width * sin(theta); // 右尾
        outline[1].y = vehicle_pose.position.y - rear_to_tail * sin(theta) - half_width * cos(theta);

        outline[2].x = vehicle_pose.position.x + front_to_rear * cos(theta) + half_width * sin(theta); // 右头
        outline[2].y = vehicle_pose.position.y + front_to_rear * sin(theta) - half_width * cos(theta);

        outline[3].x = vehicle_pose.position.x + front_to_rear * cos(theta) - half_width * sin(theta); // 左头
        outline[3].y = vehicle_pose.position.y + front_to_rear * sin(theta) + half_width * cos(theta);

        return outline;
    }

    // 计算每个路径点的到达时间（最早和最晚）
    std::vector<std::pair<double, double>> calculateArrivalTimes(const std::vector<geometry_msgs::Pose>& path, double time_interval) const {
        std::vector<std::pair<double, double>> arrival_times;

        // 使用最大速度和最小速度计算到达时间
        double min_speed_ms = min_speed / 3.6; // 转换为m/s
        double max_speed_ms = max_speed / 3.6; // 转换为m/s

        // 从起始时间开始
        double accumulated_distance = 0.0;
        double previous_time_min = 0.0;
        double previous_time_max = 0.0;

        // 计算每个路径点的到达时间
        for (size_t i = 1; i < path.size(); ++i) {
            double dx = path[i].position.x - path[i - 1].position.x;
            double dy = path[i].position.y - path[i - 1].position.y;
            double distance = std::sqrt(dx * dx + dy * dy);

            // 计算到达当前路径点的时间
            double min_time = previous_time_max + (distance / max_speed_ms);
            double max_time = previous_time_min + (distance / min_speed_ms);

            arrival_times.push_back({min_time, max_time}); // 添加到达时间

            // 更新前一个时间
            previous_time_min = min_time;
            previous_time_max = max_time;

            // 添加时间间隔
            previous_time_min += time_interval;
            previous_time_max += time_interval;
        }

        // 返回每个路径点的最早和最晚到达时间
        return arrival_times;
    }


// 计算两辆车的轮廓是否碰撞
bool checkCollision(const std::vector<geometry_msgs::Point>& outline1, const std::vector<geometry_msgs::Point>& outline2) {
    // 矩形相交检测
    double min1_x = std::min({outline1[0].x, outline1[1].x, outline1[2].x, outline1[3].x});
    double max1_x = std::max({outline1[0].x, outline1[1].x, outline1[2].x, outline1[3].x});
    double min1_y = std::min({outline1[0].y, outline1[1].y, outline1[2].y, outline1[3].y});
    double max1_y = std::max({outline1[0].y, outline1[1].y, outline1[2].y, outline1[3].y});

    double min2_x = std::min({outline2[0].x, outline2[1].x, outline2[2].x, outline2[3].x});
    double max2_x = std::max({outline2[0].x, outline2[1].x, outline2[2].x, outline2[3].x});
    double min2_y = std::min({outline2[0].y, outline2[1].y, outline2[2].y, outline2[3].y});
    double max2_y = std::max({outline2[0].y, outline2[1].y, outline2[2].y, outline2[3].y});

    return !(max1_x < min2_x || min1_x > max2_x || max1_y < min2_y || min1_y > max2_y);
}

// 检查路径冲突
bool checkPathConflict(const Vehicle& self_vehicle, const std::vector<Vehicle>& other_vehicles, double time_interval) {
    // 计算自车的到达时间列表
    auto self_arrival_times = self_vehicle.calculateArrivalTimes(self_vehicle.path, time_interval);

    // 遍历自车每个路径点
    for (size_t i = 0; i < self_vehicle.path.size(); ++i) {
        auto self_current_pose = self_vehicle.path[i];
        auto self_outline = self_vehicle.getOutline(self_current_pose);

        // 获取自车当前路径点的到达时间
        double self_min_time = self_arrival_times[i].first;
        double self_max_time = self_arrival_times[i].second;

        for (const auto& other_vehicle : other_vehicles) {
            // 对于每一辆其他车辆，获取其到达时间
            auto other_arrival_times = other_vehicle.calculateArrivalTimes(other_vehicle.path, time_interval);

            // 遍历其他车辆每个路径点
            for (size_t j = 0; j < other_vehicle.path.size(); ++j) {
                auto other_current_pose = other_vehicle.path[j];
                auto other_outline = other_vehicle.getOutline(other_current_pose);

                // 获取其他车辆当前路径点的到达时间
                double other_min_time = other_arrival_times[j].first;
                double other_max_time = other_arrival_times[j].second;

                // 检查时间重叠
                if (!(self_max_time < other_min_time || other_max_time < self_min_time)) {
                    // 时间重叠，检查轮廓是否碰撞
                    if (checkCollision(self_outline, other_outline)) {
                        return true; // 存在冲突
                    }
                }
            }
        }
    }
    return false; // 没有冲突
}
}

// 主程序示例
int main() {
    // 假设路径已知

    // 初始化自车
    Vehicle self_vehicle;
    self_vehicle.path.push_back({{0.0, 0.0, 0.0}, {0, 0, 1, 0}}); // 起点位置，四元数表示的旋转
    self_vehicle.path.push_back({{5.0, 0.0, 0.0}, {0, 0, 1, 0}}); // 直线移动
    self_vehicle.length = 10.0;
    self_vehicle.width = 5.0;
    self_vehicle.min_speed = 4.0; // 最小速度 (km/h)
    self_vehicle.max_speed = 10.0; // 最大速度 (km/h)
    self_vehicle.front_to_rear = 7.0;
    self_vehicle.rear_to_tail = 3.0;

    // 初始化其他车辆
    std::vector<Vehicle> other_vehicles;
    Vehicle other_vehicle1;
    other_vehicle1.path.push_back({{6.0, 1.0, 0.0}, {0, 0, 1, 0}});
    other_vehicle1.path.push_back({{6.0, -1.0, 0.0}, {0, 0, 1, 0}});
    other_vehicle1.length = 10.0;
    other_vehicle1.width = 5.0;
    other_vehicle1.min_speed = 4.0; // 最小速度
    other_vehicle1.max_speed = 10.0; // 最大速度
    other_vehicle1.front_to_rear = 7.0;
    other_vehicle1.rear_to_tail = 3.0;

    other_vehicles.push_back(other_vehicle1);

    // 检查路径冲突
    if (checkPathConflict(self_vehicle, other_vehicles, 0.0)) { // 每个路径点时间间隔为1秒
        std::cout << "Path conflict detected!" << std::endl;
    } else {
        std::cout << "No path conflict." << std::endl;
    }

    return 0;
}
