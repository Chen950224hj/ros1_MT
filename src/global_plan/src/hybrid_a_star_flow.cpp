#include "hybrid_a_star/hybrid_a_star_flow.h"
#include "hybrid_a_star/cubic_spline.h"
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include <model_predictive_control/tracking_control.h>
#include <vehicle_plan/Plan_2_desion.h>
#include <ctime>
#include <fstream>
#include <iomanip>
#include "vehicle_plan/Plan_2_mqtt.h"
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <cmath>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/Point.h>
#include <deque>
#include "vehicle_plan/Point.h" // 替换为适当的包含路径
#include "vehicle_plan/TrajectoryPoint.h"

ros::Publisher grid_path_pub_;

gpscom::Gpscom gps_info;
double mpc_range;
decision::msg_Decision2Plan_Trigger plan_trigger;
ros::Publisher init_pose_pub_;
ros::Publisher goal_pose_pub_;
ros::Publisher trigger_pub_;
ros::Publisher map_pub_;
ros::Publisher path_pub_oth1;
ros::Publisher path_pub_oth2;
ros::Publisher path_pub_oth3;
ros::Time mqtt_pub_time_1;
ros::Time mqtt_pub_time_2;
ros::Time mqtt_pub_time_3;
ros::Time path_pub_time_1;
ros::Time path_pub_time_2;
ros::Time path_pub_time_3;
bool path1_pause;
bool path2_pause;
bool path3_pause;

mqtt::GPSData digger1;
mqtt::GPSData digger2;
mqtt::GPSData truck1;
mqtt::GPSData truck2;
mqtt::GPSData truck3;
vehicle_plan::Plan_2_desion veh_plan;
bool state_plan ;
std::vector<std::vector<double>> w_h_points(2);
std::vector<std::vector<double>> w_h_points_1(2);
std::vector<std::vector<double>> w_h_points_2(2);
std::vector<std::vector<double>> w_h_points_3(2);

nav_msgs::OccupancyGrid map_1;
vehicle_plan::Plan_2_mqtt path1;
vehicle_plan::Plan_2_mqtt path2;
vehicle_plan::Plan_2_mqtt path3;
bool conflict_flag;
geometry_msgs::PoseStamped goal_pose_stamped;
geometry_msgs::PoseWithCovarianceStamped init_pose_stamped;

std::deque<std::pair<double, double>> position_history_;
std::deque<std::pair<double, double>> position_history_1;
std::deque<std::pair<double, double>> position_history_2;

std::deque<vehicle_plan::Plan_2_mqtt> path1_msg_queue;  // 队列用于存储历史path3_msg数据
std::deque<vehicle_plan::Plan_2_mqtt> path2_msg_queue;  // 队列用于存储历史path2_msg数据
std::deque<vehicle_plan::Plan_2_mqtt> path3_msg_queue;  // 队列用于存储历史path3_msg数据

struct Grid {
    nav_msgs::OccupancyGrid occupancyGrid;

    // 检查栅格是否被占用
    bool isOccupied(int x, int y) {
        if (x < 0 || x >= occupancyGrid.info.width ||
            y < 0 || y >= occupancyGrid.info.height) {
            return true; // 超出边界视为占用
        }
        int index = x + y * occupancyGrid.info.width;
        return occupancyGrid.data[index] > 0; // >0 表示被占用
    }

    // 将_world_坐标转换为栅格坐标
    void worldToGrid(double x, double y, int& grid_x, int& grid_y) {
        grid_x = static_cast<int>(std::round((x - occupancyGrid.info.origin.position.x) / occupancyGrid.info.resolution));
        grid_y = static_cast<int>(std::round((y - occupancyGrid.info.origin.position.y) / occupancyGrid.info.resolution));
    }

    // 根据给定点、航向和范围检查障碍物
    bool hasObstacleInFront(geometry_msgs::Point point, double yaw) {
        double forward_distance = 8.0;  // 前方 8 米
        for (double d = 0; d <= forward_distance; d += 0.1) { // 每 0.1 米检查一次
            double x = point.x + d * cos(yaw);
            double y = point.y + d * sin(yaw);
            int grid_x, grid_y;
            worldToGrid(x, y, grid_x, grid_y);
            if (isOccupied(grid_x, grid_y)) {
                return true; // 找到障碍物
            }
        }
        return false; // 未找到障碍物
    }

    bool hasObstacleInRear(geometry_msgs::Point point, double yaw) {
        double backward_distance = 4.0;  // 后方 4 米
        for (double d = 0; d <= backward_distance; d += 0.1) { // 每 0.1 米检查一次
            double x = point.x - d * cos(yaw);
            double y = point.y - d * sin(yaw);
            int grid_x, grid_y;
            worldToGrid(x, y, grid_x, grid_y);
            if (isOccupied(grid_x, grid_y)) {
                return true; // 找到障碍物
            }
        }
        return false; // 未找到障碍物
    }

    bool hasObstacleOnSides(geometry_msgs::Point point, double yaw) {
        double side_distance = 3.0;  // 左右各 3 米
        double left_yaw = yaw + M_PI / 2;  // 左侧方向
        double right_yaw = yaw - M_PI / 2; // 右侧方向

        // 检查左侧
        for (double d = 0; d <= side_distance; d += 0.1) { // 每 0.1 米检查一次
            double x_left = point.x + d * cos(left_yaw);
            double y_left = point.y + d * sin(left_yaw);
            int grid_x, grid_y;
            worldToGrid(x_left, y_left, grid_x, grid_y);
            if (isOccupied(grid_x, grid_y)) {
                return true; // 找到障碍物
            }
        }
        // 检查右侧
        for (double d = 0; d <= side_distance; d += 0.1) { // 每 0.1 米检查一次
            double x_right = point.x + d * cos(right_yaw);
            double y_right = point.y + d * sin(right_yaw);
            int grid_x, grid_y;
            worldToGrid(x_right, y_right, grid_x, grid_y);
            if (isOccupied(grid_x, grid_y)) {
                return true; // 找到障碍物
            }
        }
        return false; // 左右都未找到障碍物
    }
    // 综合检测前后左右范围是否有障碍物
    bool hasObstacleInRange(const geometry_msgs::Point& point, double yaw) {
        return hasObstacleInFront(point, yaw) ||
               hasObstacleInRear(point, yaw) ||
               hasObstacleOnSides(point, yaw);
    }
};
Grid grid;


double calculateDistance(double x1, double y1, double x2, double y2) {
    return std::sqrt(std::pow(x2 - x1, 2) + std::pow(y2 - y1, 2)); // 欧几里得距离
}

struct Vehicle {
    std::vector<vehicle_plan::TrajectoryPoint> path; // 车辆已知路径，后轮中心点
    double length = 10.0; // 车辆长度
    double width = 5.0; // 车辆宽度
    double min_speed = 2.0; // 最小速度 (km/h)
    double max_speed = 10.0; // 最大速度 (km/h)
    double front_to_rear = 3.0; // 后轮中心到车头的距离
    double rear_to_tail = 7.0; // 后轮中心到车尾的距离

    // 获取车辆轮廓
    std::vector<geometry_msgs::Point> getOutline(const vehicle_plan::TrajectoryPoint& vehicle_point) const {
        std::vector<geometry_msgs::Point> outline(4);
        double theta = vehicle_point.yaw; // 使用 yaw 作为车辆朝向
        double half_width = width / 2.0;

        // 计算四个顶点的坐标
        outline[0].x = vehicle_point.x - rear_to_tail * cos(theta) - half_width * sin(theta); // 左尾
        outline[0].y = vehicle_point.y - rear_to_tail * sin(theta) + half_width * cos(theta);

        outline[1].x = vehicle_point.x - rear_to_tail * cos(theta) + half_width * sin(theta); // 右尾
        outline[1].y = vehicle_point.y - rear_to_tail * sin(theta) - half_width * cos(theta);

        outline[2].x = vehicle_point.x + front_to_rear * cos(theta) + half_width * sin(theta); // 右头
        outline[2].y = vehicle_point.y + front_to_rear * sin(theta) - half_width * cos(theta);

        outline[3].x = vehicle_point.x + front_to_rear * cos(theta) - half_width * sin(theta); // 左头
        outline[3].y = vehicle_point.y + front_to_rear * sin(theta) + half_width * cos(theta);

        return outline;
    }

    // 计算每个路径点的到达时间（最早和最晚）
    std::vector<std::pair<double, double>> calculateArrivalTimes(const std::vector<vehicle_plan::TrajectoryPoint>& path, double time_interval) const {
        std::vector<std::pair<double, double>> arrival_times;

        // 使用最大速度和最小速度计算到达时间
//        min_speed = 5.0;
//        max_speed = 10.0;
//        double min_speed_ms = min_speed / 3.6; // 转换为m/s
//        double max_speed_ms = max_speed / 3.6; // 转换为m/s
        double min_speed_ms = 4.0 / 3.6; // 转换为m/s
        double max_speed_ms = 8.0 / 3.6; // 转换为m/s

        // 从起始时间开始
        double previous_time_min = 0.0;
        double previous_time_max = 0.0;
        arrival_times.push_back({0.2, 0.4}); // 初始到达时间

        // 计算每个路径点的到达时间
        for (size_t i = 1; i < path.size(); ++i) {
            double dx = path[i].x - path[i - 1].x;
            double dy = path[i].y - path[i - 1].y;
            double distance = std::sqrt(dx * dx + dy * dy);

            // 计算到达当前路径点的时间
//            double min_time = previous_time_max + (distance / max_speed_ms);
//            double max_time = previous_time_min + (distance / min_speed_ms);
            previous_time_min +=(distance / max_speed_ms);
            previous_time_max +=(distance / min_speed_ms);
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
};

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
bool checkPathConflict(const Vehicle& self_vehicle, const Vehicle& other_vehicle, double time_interval) {
    // 计算自车的到达时间列表
    auto self_arrival_times = self_vehicle.calculateArrivalTimes(self_vehicle.path, time_interval);

    // 计算其他车辆的到达时间列表
    auto other_arrival_times = other_vehicle.calculateArrivalTimes(other_vehicle.path, time_interval);

    // 遍历自车每个路径点
    for (size_t i = 0; i < self_vehicle.path.size(); ++i) {
        auto self_current_pose = self_vehicle.path[i];
        auto self_outline = self_vehicle.getOutline(self_current_pose);

        // 获取自车当前路径点的到达时间
        double self_min_time = self_arrival_times[i].first;
        double self_max_time = self_arrival_times[i].second;
        //cout << "in in in"<<std::endl;
        // 遍历其他车辆每个路径点
        for (size_t j = 0; j < other_vehicle.path.size(); ++j) {

            auto other_current_pose = other_vehicle.path[j];
            //cout << "in in in"<< other_vehicle.path.size() << std::endl;

            auto other_outline = other_vehicle.getOutline(other_current_pose);
            //cout << "in in in"<<std::endl;

            // 获取其他车辆当前路径点的到达时间
            double other_min_time = other_arrival_times[j].first;
            double other_max_time = other_arrival_times[j].second;
            //cout << "in in in 2"<<std::endl;

            // 检查时间重叠
            //cout << i << "," << j<< "," << self_max_time  << "<" << other_min_time << "," <<other_max_time << "<" << self_min_time << endl;
            if (!(self_max_time < other_min_time || other_max_time < self_min_time)) {
                // 时间重叠，检查轮廓是否碰撞
                //cout << i << "," << j<< "," << self_max_time  << "<" << other_min_time << "," <<other_max_time << "<" << self_min_time << endl;
                //cout <<  "pose" << "," << self_current_pose.x  << "," << self_current_pose.y << self_current_pose.yaw << "|" <<other_current_pose.x << "<" << other_current_pose.y << other_current_pose.yaw << endl;

                if (checkCollision(self_outline, other_outline)) {
                    return true; // 存在冲突
                }
            }
        }
    }

    return false; // 没有冲突
}


Vehicle self_vehicle;
Vehicle other_vehicle1;
Vehicle other_vehicle2;
Vehicle other_vehicle3;


//std::vector<Vehicle> other_vehicles;

double Mod2Pi(const double &x) {
    double v = fmod(x, 2 * M_PI);

    if (v < -M_PI) {
        v += 2.0 * M_PI;
    } else if (v > M_PI) {
        v -= 2.0 * M_PI;
    }

    return v;
}

void updateOccupancyGrid(nav_msgs::OccupancyGrid& global_map_1, const std::vector<std::vector<double>>& points) {
    // 确保点的数量大于0
    if (points.empty()) {
        std::cerr << "No points to update." << std::endl;
        return;
    }
    // 确保 grid 数据有效
    if (global_map_1.data.size() == 0) {
        ROS_WARN("Occupancy grid data is empty!");
        return;
    }
    // 地图的宽度和高度
    int width = global_map_1.info.width;
    int height = global_map_1.info.height;

    // 循环每个点
    for(int i = 0; i < points[0].size(); i ++){
        // 假定 point[0] 是 x, point[1] 是 y
        double x = points[0][i];
        double y = points[1][i];

        // 将地图坐标转换为数组索引
        // 假设地图的原点在中心并且使用的是地图的分辨率
        int grid_x = static_cast<int>((x - global_map_1.info.origin.position.x) / global_map_1.info.resolution);
        int grid_y = static_cast<int>((y - global_map_1.info.origin.position.y) / global_map_1.info.resolution);
        if (grid_x >= 0 && grid_x < global_map_1.info.width &&
            grid_y >= 0 && grid_y < global_map_1.info.height) {
            // 将栅格标记为占据（值为100）
            //ROS_INFO("DFDGGA");
            map_1.data[grid_y * global_map_1.info.width + grid_x] = 100;
        }
    }
}

void update_no_OccupancyGrid(nav_msgs::OccupancyGrid& global_map_1, const std::vector<std::vector<double>>& points) {
    // 确保点的数量大于0
    if (points.empty()) {
        std::cerr << "No points to update." << std::endl;
        return;
    }
    // 确保 grid 数据有效
    if (global_map_1.data.size() == 0) {
        ROS_WARN("Occupancy grid data is empty!");
        return;
    }
    // 地图的宽度和高度
    int width = global_map_1.info.width;
    int height = global_map_1.info.height;

    // 循环每个点
    for(int i = 0; i < points[0].size(); i ++){
        // 假定 point[0] 是 x, point[1] 是 y
        double x = points[0][i];
        double y = points[1][i];

        // 将地图坐标转换为数组索引
        // 假设地图的原点在中心并且使用的是地图的分辨率
        int grid_x = static_cast<int>((x - global_map_1.info.origin.position.x) / global_map_1.info.resolution);
        int grid_y = static_cast<int>((y - global_map_1.info.origin.position.y) / global_map_1.info.resolution);
        if (grid_x >= 0 && grid_x < global_map_1.info.width &&
            grid_y >= 0 && grid_y < global_map_1.info.height) {
            // 将栅格标记为占据（值为100）
            //ROS_INFO("DFDGGA");
            map_1.data[grid_y * global_map_1.info.width + grid_x] = 0;
        }
    }
}

void set_wall_out(double x , double y , double yaw)
{
    for (float i = 0;i<=30.0;i+=0.2)
    {
        w_h_points_2[0].push_back((x-3.15*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points_2[1].push_back((y-3.15*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points_2[0].push_back((x-3.15*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points_2[1].push_back((y-3.15*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points_2[0].push_back((x-3.2*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points_2[1].push_back((y-3.2*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points_2[0].push_back((x-3.2*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points_2[1].push_back((y-3.2*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
    }
}

void set_wall(double x , double y , double yaw)
{
    for (float i = 0;i<=6.0;i+=0.2)
    {
        w_h_points[0].push_back((x-3.15*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-3.15*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x-3.15*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-3.15*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x-3.2*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-3.2*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x-3.2*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-3.2*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
    }
}

void set_wall_2(double x , double y , double yaw)
{
    for (float i = 0;i<=6.5;i+=0.2)
    {
        w_h_points[0].push_back((x-3.15*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-3.15*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x-3.15*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-3.15*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x-3.2*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-3.2*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x-3.2*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-3.2*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
    }
}

void set_wall_1(double x , double y , double yaw)
{
    for (float i = 4;i<=35.0;i+=0.2)
    {
        w_h_points[0].push_back((x+4*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y+4*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x+4*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y+4*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x+4*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y+4*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x+4*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y+4*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
    }
}

void set_veh(double x , double y , double yaw)
{
    for (float i = 0;i<=4.2;i+=0.2)
    {
        w_h_points[0].push_back((x-4.8*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-4.8*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x-4.8*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-4.8*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x+9.0*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y+9.0*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x+9.0*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y+9.0*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
    }
    for (float i = 0;i<=4.8;i+=0.2)
    {
        w_h_points[0].push_back((x-4.2*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y-4.2*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
        w_h_points[0].push_back((x+4.2*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y+4.2*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
    }
    for (float i = 0;i<=9.0;i+=0.2)
    {
        w_h_points[0].push_back((x-4.2*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y-4.2*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
        w_h_points[0].push_back((x+4.2*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y+4.2*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
    }
}

void set_veh_init(double x , double y , double yaw)
{
        for (float j = 0;j<=6.0;j+=0.01)
        {
            for (float i = 0;i<=3.0;i+=0.01)
            {
                w_h_points_3[0].push_back((x +2*std::cos(yaw*M_PI/180.0) -j*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
                w_h_points_3[1].push_back((y +2*std::sin(yaw*M_PI/180.0) -j*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
                w_h_points_3[0].push_back((x +2*std::cos(yaw*M_PI/180.0) -j*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
                w_h_points_3[1].push_back((y +2*std::sin(yaw*M_PI/180.0) -j*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
                w_h_points_3[0].push_back((x +2*std::cos(yaw*M_PI/180.0) +j*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
                w_h_points_3[1].push_back((y +2*std::sin(yaw*M_PI/180.0) +j*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
                w_h_points_3[0].push_back((x +2*std::cos(yaw*M_PI/180.0) +j*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
                w_h_points_3[1].push_back((y +2*std::sin(yaw*M_PI/180.0) +j*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
            }
        }

}

void set_veh_init_p(double x , double y , double yaw)
{
        for (float j = 0;j<=5;j+=0.1)
        {
            for (float i = 0;i<=3.3;i+=0.1)
            {
                w_h_points_1[0].push_back((x +2*std::cos(yaw*M_PI/180.0) -j*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
                w_h_points_1[1].push_back((y +2*std::sin(yaw*M_PI/180.0) -j*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
                w_h_points_1[0].push_back((x +2*std::cos(yaw*M_PI/180.0) -j*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
                w_h_points_1[1].push_back((y +2*std::sin(yaw*M_PI/180.0) -j*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
                w_h_points_1[0].push_back((x +2*std::cos(yaw*M_PI/180.0) +j*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
                w_h_points_1[1].push_back((y +2*std::sin(yaw*M_PI/180.0) +j*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
                w_h_points_1[0].push_back((x +2*std::cos(yaw*M_PI/180.0) +j*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
                w_h_points_1[1].push_back((y +2*std::sin(yaw*M_PI/180.0) +j*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
            }
        }

}

void set_shape_1(double x , double y , double yaw)
{
    for (float i = 0;i<=3.1;i+=0.2)
    {
        w_h_points[0].push_back((x-3.2*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y-3.2*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
        w_h_points[0].push_back((x+3.2*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y+3.2*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
    }
    for (float i = 0;i<=4;i+=0.2)
    {
        w_h_points[0].push_back((x-3.2*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y-3.2*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
        w_h_points[0].push_back((x+3.2*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y+3.2*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
    }
}

void set_shape_2(double x , double y , double yaw , double temp)
{
    for (float i = 0;i<=3.1;i+=0.5)
    {
        w_h_points_2[0].push_back((x-2.7*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points_2[1].push_back((y-2.7*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
        w_h_points_2[0].push_back((x+2.7*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points_2[1].push_back((y+2.7*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
    }
    for (float i = 0;i<=temp;i+=0.5)
    {
        w_h_points_2[0].push_back((x-2.7*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points_2[1].push_back((y-2.7*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
        w_h_points_2[0].push_back((x+2.7*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points_2[1].push_back((y+2.7*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
    }
}
void set_shape_l(double x , double y , double yaw , double temp)
{
    for (float i = 0;i<=3.1;i+=0.5)
    {
        w_h_points_2[0].push_back((x+2.7*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points_2[1].push_back((y+2.7*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
    }
    for (float i = 0;i<=temp;i+=0.5)
    {
        w_h_points_2[0].push_back((x+2.7*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points_2[1].push_back((y+2.7*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
    }
}

void set_veh_vir(double x , double y , double yaw)
{
    for (float i = 0;i<=4.2;i+=0.2)
    {
        w_h_points[0].push_back((x-4.8*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-4.8*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x-4.8*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-4.8*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x+9.0*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y+9.0*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x+9.0*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y+9.0*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
    }
    for (float i = 0;i<=4.8;i+=0.2)
    {
        w_h_points[0].push_back((x-4.2*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y-4.2*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
        w_h_points[0].push_back((x+4.2*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y+4.2*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
    }
    for (float i = 0;i<=9.0;i+=0.2)
    {
        w_h_points[0].push_back((x-4.2*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y-4.2*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
        w_h_points[0].push_back((x+4.2*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y+4.2*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
    }
}

void set_shape_r(double x , double y , double yaw , double temp)
{
    for (float i = 0;i<=3.1;i+=0.5)
    {
        w_h_points_2[0].push_back((x-2.7*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points_2[1].push_back((y-2.7*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
    }
    for (float i = 0;i<=temp;i+=0.5)
    {
        w_h_points_2[0].push_back((x-2.7*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points_2[1].push_back((y-2.7*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
    }
}

void set_shape_3(double x , double y , double yaw , double temp)
{
    for (float i = 0;i<=3.1;i+=0.2)
    {
        w_h_points_2[0].push_back((x-2.7*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points_2[1].push_back((y-2.7*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
        w_h_points_2[0].push_back((x+2.7*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points_2[1].push_back((y+2.7*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
    }
    for (float i = 0;i<=temp;i+=0.2)
    {
        w_h_points_2[0].push_back((x-2.7*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points_2[1].push_back((y-2.7*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
        w_h_points_2[0].push_back((x+2.7*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points_2[1].push_back((y+2.7*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
    }
}


void set_digger(double x , double y , double yaw , double w , double l)
{
    for (float i = 0;i<=w;i+=0.2)
    {
        w_h_points[0].push_back((x-l*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-l*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x-l*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-l*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x+l*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y+l*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x+l*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y+l*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
    }
    for (float i = 0;i<=l;i+=0.2)
    {
        w_h_points[0].push_back((x-w*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y-w*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
        w_h_points[0].push_back((x+w*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y+w*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
        w_h_points[0].push_back((x-w*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y-w*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
        w_h_points[0].push_back((x+w*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y+w*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
    }
}

void digger1_CallBack(const mqtt::GPSData & Gps_data)
{
    digger1 = Gps_data;
}
void digger2_CallBack(const mqtt::GPSData & Gps_data)
{
    digger2 = Gps_data;
}
void truck1_CallBack(const mqtt::GPSData & Gps_data)
{
    truck1 = Gps_data;
    mqtt_pub_time_1 = ros::Time::now();
}
void truck2_CallBack(const mqtt::GPSData & Gps_data)
{
    truck2 = Gps_data;
    mqtt_pub_time_2 = ros::Time::now();

}
void truck3_CallBack(const mqtt::GPSData & Gps_data)
{
    truck3 = Gps_data;
    mqtt_pub_time_3 = ros::Time::now();

}

bool path_pause(const vehicle_plan::Plan_2_mqtt& path3_msg) {
//    double current_x = path3_msg.current_x;
//    double current_y = path3_msg.current_y;
//    position_history_.emplace_back(current_x, current_y);
//    if (position_history_.size() > 10) {
//        position_history_.pop_front();
//    }
//    if (position_history_.size() == 10) {
//        const auto& oldest_position = position_history_.front(); // 最旧的点为队列的第一个元素
//        //cout << oldest_position.first << "," << current_x << "," << oldest_position.second << "," << current_y << "|" << calculateDistance(oldest_position.first , current_x , oldest_position.second ,current_y ) <<endl;

//        if ((calculateDistance(oldest_position.first , oldest_position.second ,current_x  ,current_y )<=0.15) && (!path3_msg.unreached_trajectory.empty())) {
//                cout << "Current position matches the oldest position in the history && !unreached_trajectory.empty() " <<endl;
//                return false;
//        } else {
//        }
//    }
    // 将当前的path3_msg添加到队列
    path1_msg_queue.push_back(path3_msg);
    // 如果队列中存储的路径数量超过10个，移除队列头部的数据
    if (path1_msg_queue.size() > 60) {
        path1_msg_queue.pop_front();
    }
    // 判断队列中是否至少有10个数据并进行比较
    if (path1_msg_queue.size() == 60) {
        // 获取最新的path3_msg和第10个path3_msg
        const vehicle_plan::Plan_2_mqtt& latest_msg = path1_msg_queue.back();
        const vehicle_plan::Plan_2_mqtt& tenth_msg = path1_msg_queue.front();

        // 比较unreached_trajectory的大小
        if (latest_msg.unreached_trajectory.size() == tenth_msg.unreached_trajectory.size()) {
            //path_pub_time_1 = ros::Time::now();
            return false;  // 如果大小相同，返回false
        }
    }
    return true;
}

bool path_pause_1(const vehicle_plan::Plan_2_mqtt& path3_msg) {
//    double current_x = path3_msg.current_x;
//    double current_y = path3_msg.current_y;
//    position_history_1.emplace_back(current_x, current_y);
//    if (position_history_1.size() > 10) {
//        position_history_1.pop_front();
//    }
//    if (position_history_1.size() == 10) {
//        const auto& oldest_position = position_history_1.front(); // 最旧的点为队列的第一个元素
//        //cout << oldest_position.first << "," << current_x << "," << oldest_position.second << "," << current_y << "|" << calculateDistance(oldest_position.first , current_x , oldest_position.second ,current_y ) <<endl;

//        if ((calculateDistance(oldest_position.first , oldest_position.second ,current_x  ,current_y )<=0.15) && (!path3_msg.unreached_trajectory.empty())) {
//            cout << "Current position matches the oldest position in the history && !unreached_trajectory.empty() " <<endl;
//                return false;
//        } else {
//        }
//    }
    // 将当前的path3_msg添加到队列
    path2_msg_queue.push_back(path3_msg);
    // 如果队列中存储的路径数量超过10个，移除队列头部的数据
    if (path2_msg_queue.size() > 60) {
        path2_msg_queue.pop_front();
    }
    // 判断队列中是否至少有10个数据并进行比较
    if (path2_msg_queue.size() == 60) {
        // 获取最新的path3_msg和第10个path3_msg
        const vehicle_plan::Plan_2_mqtt& latest_msg = path2_msg_queue.back();
        const vehicle_plan::Plan_2_mqtt& tenth_msg = path2_msg_queue.front();

        // 比较unreached_trajectory的大小
        if (latest_msg.unreached_trajectory.size() == tenth_msg.unreached_trajectory.size()) {
            path_pub_time_2 = ros::Time::now();
            return false;  // 如果大小相同，返回false
        }
    }
    return true;
}

bool path_pause_2(const vehicle_plan::Plan_2_mqtt& path3_msg) {
//    double current_x = path3_msg.current_x;
//    double current_y = path3_msg.current_y;
//    position_history_2.emplace_back(current_x, current_y);
//    if (position_history_2.size() > 10) {
//        position_history_2.pop_front();
//    }
//    if (position_history_2.size() == 10) {
//        const auto& oldest_position = position_history_2.front(); // 最旧的点为队列的第一个元素
//        //cout << oldest_position.first << "," << current_x << "," << oldest_position.second << "," << current_y << "|" << calculateDistance(oldest_position.first , current_x , oldest_position.second ,current_y ) <<endl;
//        if ((calculateDistance(oldest_position.first , oldest_position.second ,current_x  ,current_y )<=0.15) && (!path3_msg.unreached_trajectory.empty())) {
//            cout << "Current position matches the oldest position in the history && !unreached_trajectory.empty() " <<endl;
//                return false;
//        } else {
//        }
//    }
    // 将当前的path3_msg添加到队列
    path3_msg_queue.push_back(path3_msg);
    // 如果队列中存储的路径数量超过10个，移除队列头部的数据
    if (path3_msg_queue.size() > 60) {
        path3_msg_queue.pop_front();
    }
    // 判断队列中是否至少有10个数据并进行比较
    if (path3_msg_queue.size() == 60) {
        // 获取最新的path3_msg和第10个path3_msg
        const vehicle_plan::Plan_2_mqtt& latest_msg = path3_msg_queue.back();
        const vehicle_plan::Plan_2_mqtt& tenth_msg = path3_msg_queue.front();

        // 比较unreached_trajectory的大小
        if (latest_msg.unreached_trajectory.size() == tenth_msg.unreached_trajectory.size()) {
            path_pub_time_3 = ros::Time::now();
            return false;  // 如果大小相同，返回false
        }
    }
    return true;
}

void handle_messages( ) {
    // std::cout << "----------------other_vehicle3.path:" << other_vehicle3.path.size() << std::endl;

    // if ((ros::Time::now() - mqtt_pub_time_1).toSec() >= 60.0 )
    // {
    //     truck1.position[0] = 0.0;
    //     truck1.position[1] = 0.0;
    //     std::fstream g_log;
    //     g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
    //     g_log<< "-->truck1数据卡顿超过60s,清理位置" <<endl;
    //     g_log.close();
    // }
    // if ((ros::Time::now() - mqtt_pub_time_2).toSec() >= 60.0 )
    // {
    //     truck2.position[0] = 0.0;
    //     truck2.position[1] = 0.0;
    //     std::fstream g_log;
    //     g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
    //     g_log<< "-->truck2数据卡顿超过60s,清理位置" <<endl;
    //     g_log.close();
    // }
    // if ((ros::Time::now() - mqtt_pub_time_3).toSec() >= 60.0 )
    // {
    //     truck3.position[0] = 0.0;
    //     truck3.position[1] = 0.0;
    //     std::fstream g_log;
    //     g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
    //     g_log<< "-->truck3数据卡顿超过60s,清理位置" <<endl;
    //     g_log.close();
    // }
    // std::fstream g_log;
    // g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
    // g_log<< "conflict_flag:"  << conflict_flag <<endl;
    // g_log.close();
    if(conflict_flag == true   )
    {
        {
            std::fstream g_log;
            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
            g_log<< "-->handle_messages" <<endl;
            g_log.close();
        }

        if ((ros::Time::now() - mqtt_pub_time_1).toSec() >= 60.0 )
        {
            truck1.position[0] = 0.0;
            truck1.position[1] = 0.0;
            std::fstream g_log;
            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
            g_log<< "-->truck1数据卡顿超过60s,清理位置" <<endl;
            g_log.close();
        }
        if ((ros::Time::now() - mqtt_pub_time_2).toSec() >= 60.0 )
        {
            truck2.position[0] = 0.0;
            truck2.position[1] = 0.0;
            std::fstream g_log;
            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
            g_log<< "-->truck2数据卡顿超过60s,清理位置" <<endl;
            g_log.close();
        }
        if ((ros::Time::now() - mqtt_pub_time_3).toSec() >= 60.0 )
        {
            truck3.position[0] = 0.0;
            truck3.position[1] = 0.0;
            std::fstream g_log;
            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
            g_log<< "-->truck3数据卡顿超过60s,清理位置" <<endl;
            g_log.close();
        }

        if ((ros::Time::now() - path_pub_time_1).toSec() >= 60.0 )
        {
            path1_pause = true;
            std::fstream g_log;
            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
            g_log<< "-->truck_path-1数据卡顿超过60s,清理path" <<endl;
            g_log.close();
        }
        if ((ros::Time::now() - path_pub_time_2).toSec() >= 60.0 )
        {
            path2_pause = true;
            std::fstream g_log;
            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
            g_log<< "-->truck_path-2数据卡顿超过60s,清理path" <<endl;
            g_log.close();
        }
        if ((ros::Time::now() - path_pub_time_3).toSec() >= 60.0 )
        {
            path3_pause = true;
            std::fstream g_log;
            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
            g_log<< "-->truck_path-3数据卡顿超过60s,清理path" <<endl;
            g_log.close();
        }


            if(path1_pause )  ////path_pause(path1)
            {
                std::fstream g_log;
                g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                g_log<< "-->有其他车辆1卡住不动，无法协同,清理路径" <<endl;
                    global_plan::grid_plan grid_path;
                    grid_path.header.frame_id = "map";
                    //grid_path.header.stamp = timestamp_;
                    grid_path.Plan_Status = 6;
                    grid_path_pub_.publish(grid_path);
                    g_log.close();
                    other_vehicle1.path.clear();
            }
            if( path2_pause ) //path_pause_1(path2)
            {
                std::fstream g_log;
                g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                g_log<< "-->有其他车辆2卡住不动，无法协同,清理路径" <<endl;
                    global_plan::grid_plan grid_path;
                    grid_path.header.frame_id = "map";
                    //grid_path.header.stamp = timestamp_;
                    grid_path.Plan_Status = 6;
                    grid_path_pub_.publish(grid_path);
                    g_log.close();
                    other_vehicle2.path.clear();

            }
            if(path3_pause)  //path_pause_2(path3)
            {
                std::fstream g_log;
                g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                g_log<< "-->有其他车辆3卡住不动，无法协同,清理路径" <<endl;
                    global_plan::grid_plan grid_path;
                    grid_path.header.frame_id = "map";
                    //grid_path.header.stamp = timestamp_;
                    grid_path.Plan_Status = 6;
                    grid_path_pub_.publish(grid_path);
                    g_log.close();
                    other_vehicle3.path.clear();
            }
        w_h_points[0].clear();
        w_h_points[1].clear();
        double temp;
        if (plan_trigger.tgt_type == 2  )
        {
            set_wall(plan_trigger.tgt_x , plan_trigger.tgt_y , plan_trigger.tgt_yaw);
            //set_shape_3(plan_trigger.tgt_x , plan_trigger.tgt_y , plan_trigger.tgt_yaw , 7);
        }
        if (plan_trigger.tgt_type == 4 &&  plan_trigger.tgt_y > 5474600)
        {
            set_wall_2(plan_trigger.tgt_x , plan_trigger.tgt_y , plan_trigger.tgt_yaw);
            //set_shape_3(plan_trigger.tgt_x , plan_trigger.tgt_y , plan_trigger.tgt_yaw , 7);
            //set_wall_1(plan_trigger.tgt_x , plan_trigger.tgt_y , plan_trigger.tgt_yaw);
        }
        if (plan_trigger.tgt_type == 4 &&  plan_trigger.tgt_y < 5474600)
        {
            set_wall_2(plan_trigger.tgt_x , plan_trigger.tgt_y , plan_trigger.tgt_yaw);
            //set_shape_3(plan_trigger.tgt_x , plan_trigger.tgt_y , plan_trigger.tgt_yaw , 7);

            //set_wall_1(plan_trigger.tgt_x , plan_trigger.tgt_y , plan_trigger.tgt_yaw);
        }
        set_veh_init(gps_info.e , gps_info.n , gps_info.Heading);

        if ( plan_trigger.tgt_type == 5 )
        {
            set_wall_out(gps_info.e , gps_info.n , gps_info.Heading);
            set_veh_vir(520155,5474730,90);
            set_veh_vir(520146,5474730,90);

        }
                    if (other_vehicle1.path.empty())
                    {
                        set_veh(truck1.position[0],truck1.position[1],truck1.position[3]);
                    }
                    if (other_vehicle2.path.empty())
                    {
                        set_veh(truck2.position[0],truck2.position[1],truck2.position[3]);
                    }
                    if (other_vehicle3.path.empty())
                    {
                        set_veh(truck3.position[0],truck3.position[1],truck3.position[3]);
                    }

                    vehicle_plan::TrajectoryPoint self_current_pose;
                    self_current_pose.x = gps_info.e;
                    self_current_pose.y = gps_info.n;
                    self_current_pose.yaw = (gps_info.Heading*M_PI)/180.0;
                    auto self_outline = self_vehicle.getOutline(self_current_pose);
                    if (!other_vehicle1.path.empty())
                    {
                    auto last_point = path1.unreached_trajectory.back();
                    auto other_vehicle1_outline = other_vehicle1.getOutline(last_point);
                        if ( !checkCollision(self_outline, other_vehicle1_outline) )
                        {
                            set_veh_vir(last_point.x,last_point.y,last_point.yaw*57.3);
            
                        }
                        else
                        {
                            std::fstream g_log;
                            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                            g_log.seekg(0,g_log.end);
                            g_log<<"other_vehicle1 back 点与当前车位置冲突，不作考虑"<< endl;
                        }
                    }
                    if (!other_vehicle2.path.empty())
                    {
                    auto last_point = path2.unreached_trajectory.back();
                    auto other_vehicle2_outline = other_vehicle2.getOutline(last_point);
            
                    if ( !checkCollision(self_outline, other_vehicle2_outline) )
                    {
                        set_veh_vir(last_point.x,last_point.y,last_point.yaw*57.3);
            
                    }
                    else
                    {
                        std::fstream g_log;
                        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                        g_log.seekg(0,g_log.end);
                        g_log<<"other_vehicle2 back 点与当前车位置冲突，不作考虑"<< endl;
                    }
                    }
                    if (!other_vehicle3.path.empty())
                    {
                    auto last_point = path3.unreached_trajectory.back();
                    auto other_vehicle3_outline = other_vehicle3.getOutline(last_point);
            
                    if ( !checkCollision(self_outline, other_vehicle3_outline) )
                    {
                        set_veh_vir(last_point.x,last_point.y,last_point.yaw*57.3);
            
                    }
                    else
                    {
                        std::fstream g_log;
                        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                        g_log.seekg(0,g_log.end);
                        g_log<<"other_vehicle3 back 点与当前车位置冲突，不作考虑"<< endl;
                    }
                    }

                    std::fstream g_log;
                    g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                    g_log.seekg(0,g_log.end);
                        // g_log<<1900+nowtime->tm_year<<"-"<<1+nowtime->tm_mon<<"-"<< nowtime->tm_mday<<"-"<<nowtime->tm_hour<< ":" << nowtime->tm_min << ":" << nowtime->tm_sec<<endl;
                        // int type =  msg_Decision2Plan.tgt_type;
                        // g_log << "handle conflict: "<<"目标点类型："<< type << endl;
                        // g_log<<"初始位置："<< fixed << setprecision(8)<<gps_info.e << ","<< init_pose_stamped.pose.pose.position.y << ","<< gps_info.Heading<<endl;
                        // g_log<<"目标位置："<< fixed << setprecision(8)<< msg_Decision2Plan.tgt_x << ","<< msg_Decision2Plan.tgt_y << ","<< msg_Decision2Plan.tgt_yaw << endl;
                        g_log<<"truck1："<< fixed << setprecision(8)<< truck1.position[0] << ","<< truck1.position[1] << ","<< truck1.position[3] << endl;
                        g_log<<"truck2："<< fixed << setprecision(8)<< truck2.position[0] << ","<< truck2.position[1] << ","<< truck2.position[3] << endl;
                        g_log<<"truck3："<< fixed << setprecision(8)<< truck3.position[0] << ","<< truck3.position[1] << ","<< truck3.position[3] << endl;
                    if (!other_vehicle1.path.empty())
                    {
                        g_log<<"path_truck1："<< fixed << setprecision(8)<<  path1.unreached_trajectory.back().x << ","<< path1.unreached_trajectory.back().y << ","<< path1.unreached_trajectory.back().yaw*57.3 << endl;
                    }
                    if (!other_vehicle2.path.empty())
                    {
                        g_log<<"path_truck2："<< fixed << setprecision(8)<<  path2.unreached_trajectory.back().x << ","<< path2.unreached_trajectory.back().y << ","<< path2.unreached_trajectory.back().yaw*57.3<< endl;
                    }
                    if (!other_vehicle3.path.empty())
                    {
                        g_log<<"path_truck3："<< fixed << setprecision(8)<<  path3.unreached_trajectory.back().x << ","<< path3.unreached_trajectory.back().y << ","<< path3.unreached_trajectory.back().yaw*57.3 << endl;
                    }
                    g_log<<"path_truck1.size："<< fixed << setprecision(8)<<  other_vehicle1.path.size() << endl;
                    g_log<<"path_truck2.size："<< fixed << setprecision(8)<<  other_vehicle2.path.size() << endl;
                    g_log<<"path_truck3.size："<< fixed << setprecision(8)<<  other_vehicle3.path.size() << endl;

                    g_log.close();



        set_digger(digger2.position[0],digger2.position[1],digger2.position[3] , 3 , 3 );
        init_pose_pub_.publish(init_pose_stamped);
        goal_pose_pub_.publish(goal_pose_stamped);

    }
//    if(conflict_flag == true && (!path_pause(path1) || !path_pause_1(path2) || !path_pause_2(path3))  )
//    {
//        std::fstream g_log;
//        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
//        g_log<< "-->有其他车辆卡住不动，无法协同,清理路径" <<endl;
//            global_plan::grid_plan grid_path;
//            grid_path.header.frame_id = "map";
//            //grid_path.header.stamp = timestamp_;
//            grid_path.Plan_Status = 6;
//            grid_path_pub_.publish(grid_path);
//            g_log.close();
//            other_vehicle1.path.clear();
//            other_vehicle2.path.clear();
//            other_vehicle3.path.clear();
//    }


    conflict_flag = false;

}

void path1_callback(const vehicle_plan::Plan_2_mqttConstPtr& msg) {

    path1 = *msg;
    geometry_msgs::Pose pose_stamped;
    geometry_msgs::PoseStamped pose_stamped_1;
    nav_msgs::Path nav_path_oth1;
    //other_vehicle1.path.clear();
    path_pub_time_1 = ros::Time::now();

     if( path_pause(path1) )
   // if( true )
    {
        // std::vector<vehicle_plan::TrajectoryPoint> path_temp;
        path1_pause = false;
        other_vehicle1.path = path1.unreached_trajectory;

            for (const auto &pose: path1.unreached_trajectory) {
    //        pose_stamped.position.x = pose.x;
    //        pose_stamped.position.y = pose.y;
    //        pose_stamped.position.z = pose.yaw;
            //other_vehicle1.path.emplace_back(pose);

            pose_stamped_1.header.frame_id = "map";
            pose_stamped_1.pose.position.x = pose.x;
            pose_stamped_1.pose.position.y = pose.y;
            pose_stamped_1.pose.position.z = 0.5;
            pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(pose.yaw);
            nav_path_oth1.poses.emplace_back(pose_stamped_1);
        }

    }else {

        path1_pause = true;
        nav_path_oth1.poses.clear();
           // std::fstream g_log;
           // g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
            //g_log<< "-->有其他车辆1卡住不动，无法协同,清理路径" <<endl;
              //  global_plan::grid_plan grid_path;
                //grid_path.header.frame_id = "map";
                //grid_path.header.stamp = timestamp_;
                //grid_path.Plan_Status = 6;
                //grid_path_pub_.publish(grid_path);
                //g_log.close();
    }

    other_vehicle1.length = 12.0;
    other_vehicle1.width = 6.0;
    other_vehicle1.min_speed = 2.0; // 最小速度
    other_vehicle1.max_speed = 10.0; // 最大速度
    other_vehicle1.front_to_rear = 8.0;
    other_vehicle1.rear_to_tail = 4.0;
    nav_path_oth1.header.frame_id = "map";
    nav_path_oth1.header.stamp = ros::Time::now();
    path_pub_oth1.publish(nav_path_oth1);
    handle_messages(); // 尝试进行处理
}

void path2_callback(const vehicle_plan::Plan_2_mqttConstPtr& msg) {

    path2 = *msg;
    geometry_msgs::Pose pose_stamped;
    geometry_msgs::PoseStamped pose_stamped_1;
    nav_msgs::Path nav_path_oth2;
    //other_vehicle2.path.clear();
    path_pub_time_2 = ros::Time::now();

     if( path_pause_1(path2) )
            {
                path2_pause = false;
                other_vehicle2.path = path2.unreached_trajectory;

                for (const auto &pose: path2.unreached_trajectory) {
            //        pose_stamped.position.x = pose.x;
            //        pose_stamped.position.y = pose.y;
            //        pose_stamped.position.z = pose.yaw;
                    // other_vehicle2.path.emplace_back(pose);

                    pose_stamped_1.header.frame_id = "map";
                    pose_stamped_1.pose.position.x = pose.x;
                    pose_stamped_1.pose.position.y = pose.y;
                    pose_stamped_1.pose.position.z = 0.5;
                    pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(pose.yaw);
                    nav_path_oth2.poses.emplace_back(pose_stamped_1);
                }

            }else {


                path2_pause = true;
                nav_path_oth2.poses.clear();
                   // std::fstream g_log;
                   // g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                    //g_log<< "-->有其他车辆2卡住不动，无法协同,清理路径" <<endl;
                      //  global_plan::grid_plan grid_path;
                       // grid_path.header.frame_id = "map";
                        //grid_path.header.stamp = timestamp_;
                       // grid_path.Plan_Status = 6;
                       // grid_path_pub_.publish(grid_path);
                       // g_log.close();
            }



    other_vehicle2.length = 12.0;
    other_vehicle2.width = 6.0;
    other_vehicle2.min_speed = 2.0; // 最小速度
    other_vehicle2.max_speed = 10.0; // 最大速度
    other_vehicle2.front_to_rear = 8.0;
    other_vehicle2.rear_to_tail = 4.0;
    nav_path_oth2.header.frame_id = "map";
    nav_path_oth2.header.stamp = ros::Time::now();
    path_pub_oth2.publish(nav_path_oth2);
    handle_messages(); // 尝试进行处理
}

void path3_callback(const vehicle_plan::Plan_2_mqttConstPtr& msg) {

        path3 = *msg;
        geometry_msgs::Pose pose_stamped;
        geometry_msgs::PoseStamped pose_stamped_1;
        nav_msgs::Path nav_path_oth3;
        // other_vehicle3.path.clear();
        path_pub_time_3 = ros::Time::now();

   if( path_pause_2(path3) )

        {
            path3_pause = false;
            other_vehicle3.path = path3.unreached_trajectory;

            for (const auto &pose: path3.unreached_trajectory) {
    //            pose_stamped.position.x = pose.x;
    //            pose_stamped.position.y = pose.y;
    //            pose_stamped.position.z = pose.yaw;
                // other_vehicle3.path.emplace_back(pose);

                pose_stamped_1.header.frame_id = "map";
                pose_stamped_1.pose.position.x = pose.x;
                pose_stamped_1.pose.position.y = pose.y;
                pose_stamped_1.pose.position.z = 0.5;
                pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(pose.yaw);
                nav_path_oth3.poses.emplace_back(pose_stamped_1);
            }

        }else {

            path3_pause = true;
            nav_path_oth3.poses.clear();

              //  std::fstream g_log;
               // g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
               // g_log<< "-->有其他车辆3卡住不动，无法协同,清理路径" <<endl;
                 //   global_plan::grid_plan grid_path;
                 //   grid_path.header.frame_id = "map";
                    //grid_path.header.stamp = timestamp_;
                  //  grid_path.Plan_Status = 6;
                  //  grid_path_pub_.publish(grid_path);
                   // g_log.close();
        }

        other_vehicle3.length = 12.0;
        other_vehicle3.width = 6.0;
        other_vehicle3.min_speed = 2.0; // 最小速度
        other_vehicle3.max_speed = 10.0; // 最大速度
        other_vehicle3.front_to_rear = 8.0;
        other_vehicle3.rear_to_tail = 4.0;
        nav_path_oth3.header.frame_id = "map";
        nav_path_oth3.header.stamp = ros::Time::now();
        path_pub_oth3.publish(nav_path_oth3);

    handle_messages(); // 尝试进行处理
}



// 计算航向差 (绝对值，单位为度)
double calculateYawDifference(double yaw1, double yaw2) {
    return std::fabs((Mod2Pi(yaw2 - yaw1)));
}
// 计算两点之间的转向角（离散转向角）
double calculateDiscreteSteer(double x_current, double y_current, double yaw_current,
                               double x_next, double y_next, double yaw_next, double wheelbase) {
    // 计算相邻两点之间的距离
    double dx = x_next - x_current;
    double dy = y_next - y_current;
    double distance = sqrt(dx * dx + dy * dy);
    double heading_angle_difference = Mod2Pi(yaw_next - yaw_current);
    return std::atan2(wheelbase * heading_angle_difference, distance);
}
// 查找危险点并返回符合条件的点以及头尾点
std::vector<std::vector<double>> findPoints(const std::vector<std::vector<double>>& path_raw, double wheelbase , Grid& grid) {
    std::vector<std::vector<double>> results;
    std::set<std::pair<double, double>> unique_points; // 用于存储唯一的点

    // 获取第一个和最后一个点的航向
    double start_yaw = path_raw[2][0]; // 第一个点航向
    double goal_yaw = path_raw[2].back(); // 最后一个点航向
    double overall_yaw_diff = calculateYawDifference(start_yaw, goal_yaw); // 计算航向差
    std::cout<< "overall_yaw_diff" << overall_yaw_diff << std::endl;

    // 添加起始的两个点
    for (int i = 0; i < 2; ++i) {
        results.push_back({path_raw[0][i], path_raw[1][i], std::nan("")}); // 添加起始点，距离值为NaN
        unique_points.insert({path_raw[0][i], path_raw[1][i]}); // 添加到唯一集合
    }

    for(int i = 0; i < int(path_raw[0].size()); i ++)
    {
        //std::cout<< "ddd" << std::endl;
        geometry_msgs::Point point;
        point.x = path_raw[0][i]; // x
        point.y = path_raw[1][i]; // y


        // 检查指定范围内是否有障碍物
        if (grid.hasObstacleInRange(point, path_raw[2][i])) {
            // 检查是否已经存在该点
            bool is_unique = unique_points.insert({point.x, point.y}).second; // 只有在集合中不存在才返回 true

            if (is_unique) {
                // 如果是唯一点，再检查与结果中的点的距离
                bool is_within_range = false;

                // 遍历结果中的点，检查距离
                for (const auto& result : results) {
                    double distance = std::sqrt(std::pow(result[0] - point.x, 2) + std::pow(result[1] - point.y, 2));
                    if (distance <= 1.0) {
                        is_within_range = true; // 如果在1米范围内，标记为已存在
                        break; // 找到一个在范围内的点，可以停止遍历
                    }
                }

                // 只有在结果中没有在1米范围内的点时，才添加当前点
                if (!is_within_range) {
                    results.push_back({point.x, point.y, 1}); // 存储点，距离值为NaN
                }
            }
        }
    }

                int j;
                if (path_raw[0].size() < 40)
                {
                     j  = 2;
                }
                else  {
                    j  = (path_raw[0].size()-4)/8;
                }

                for(int i = 1+j; i < int((path_raw[0].size()) - 3); i +=j)
                {

                    double discrete_steer = calculateDiscreteSteer(
                        path_raw[0][i - 1], path_raw[1][i - 1], path_raw[2][i - 1], // 当前点
                        path_raw[0][i], path_raw[1][i], path_raw[2][i],              // 下一点
                        wheelbase);  // 这里是正确的调用，只有六个参数
                    double discrete_steer_1 = calculateDiscreteSteer(
                        path_raw[0][i ], path_raw[1][i ], path_raw[2][i ], // 当前点
                        path_raw[0][i+1], path_raw[1][i+1], path_raw[2][i+1],              // 下一点
                        wheelbase);  // 这里是正确的调用，只有六个参数
                    if (unique_points.insert({path_raw[0][i], path_raw[1][i]}).second && (std::fabs(std::fabs(discrete_steer_1*57.3)-std::fabs(discrete_steer*57.3)) < 10.0)) {
                        results.push_back({path_raw[0][i], path_raw[1][i], 555}); // 添加结束点，距离值为0
                    }
                }

    // 添加最后的两个点
    for (size_t i = path_raw[0].size() - 2; i < path_raw[0].size(); ++i) {
        // 检查是否已经存在该点

        if (unique_points.insert({path_raw[0][i], path_raw[1][i]}).second ) {
            results.push_back({path_raw[0][i], path_raw[1][i], 0}); // 添加结束点，距离值为0
        }
    }


    // 在这里排序 `results`
    std::sort(results.begin(), results.end(), [&](const std::vector<double>& a, const std::vector<double>& b) {
        // Compare based on the original index from path_raw
        int index_a = std::find(path_raw[0].begin(), path_raw[0].end(), a[0]) - path_raw[0].begin();
        int index_b = std::find(path_raw[0].begin(), path_raw[0].end(), b[0]) - path_raw[0].begin();
        return index_a < index_b; // Ascending order
    });

    return results;
}

void globalCallBack(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
    //map_1 = *msg;
    grid.occupancyGrid = *msg;
}

void gpsCallBack(const gpscom::Gpscom & Gps_data)
{
    gps_info = Gps_data;
}


void planCallBack(const vehicle_plan::Plan_2_desion & p)
{
    veh_plan = p;
    if (plan_trigger.plan_mode == 1 && p.present_index == p.path_point_num-1 && (p.current_path_num > 0 && p.current_path_num != p.total_path_num  ) )
    {
        if(plan_trigger.tgt_type == 4 )
        {
            plan_trigger.tgt_type = 0;
        }
      //trigger_pub_.publish(plan_trigger);
    }
}
void mpcCallBack(const model_predictive_control::tracking_control & data)
{
    double theta;
    theta = Mod2Pi(std::atan2(data.tar_y-data.cur_y ,data.tar_x - data.cur_x ));
        theta = std::abs(Mod2Pi(Mod2Pi(theta) - Mod2Pi(data.cur_yaw)));
        theta = std::abs(std::sin(theta));
        if (theta*sqrt(pow(data.cur_x - data.tar_x,2) + pow(data.cur_y - data.tar_y,2)) >1.3 )
        {
        //ROS_INFO( "\033[1;32m  -->mpc_out_of_range:%f \033[0m\n" ,theta*sqrt(pow(data.cur_x - data.tar_x,2) + pow(data.cur_y - data.tar_y,2)) );
        time_t curtime;
    	time(&curtime);
    	tm* nowtime = localtime(&curtime);
    	std::fstream g_log;
        g_log.open("../work/Mining_truck_ws/logs/range_error.log",std::ios::out | std::ios::app);
    	g_log.seekg(0,g_log.end);
    	g_log<<1900+nowtime->tm_year<<"-"<<1+nowtime->tm_mon<<"-"<< nowtime->tm_mday<<"-"<<nowtime->tm_hour<< ":" << nowtime->tm_min << ":" << nowtime->tm_sec<< std::endl;
    	g_log<<"误差:"<< theta*sqrt(pow(data.cur_x - data.tar_x,2) + pow(data.cur_y - data.tar_y,2)) << ";tar_angle:" << data.tar_angle << ";ctl_angle:" << data.ctr_angle << ";tar_v:" << data.tar_vel <<  ";ctl_v:" << data.ctr_vel << "mode:" << veh_plan.global_plan_status  << std::endl;  
    	g_log.close();
        }
}

void decisionCallBack(const decision::msg_Decision2Plan_Trigger & msg_Decision2Plan)
{
    //long double i;
    if ((ros::Time::now() - mqtt_pub_time_1).toSec() >= 60.0 )
    {
        truck1.position[0] = 0.0;
        truck1.position[1] = 0.0;
        std::fstream g_log;
        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
        g_log<< "-->truck1数据卡顿超过60s,清理位置" <<endl;
        g_log.close();
    }
    if ((ros::Time::now() - mqtt_pub_time_2).toSec() >= 60.0 )
    {
        truck2.position[0] = 0.0;
        truck2.position[1] = 0.0;
        std::fstream g_log;
        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
        g_log<< "-->truck2数据卡顿超过60s,清理位置" <<endl;
        g_log.close();
    }
    if ((ros::Time::now() - mqtt_pub_time_3).toSec() >= 60.0 )
    {
        truck3.position[0] = 0.0;
        truck3.position[1] = 0.0;
        std::fstream g_log;
        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
        g_log<< "-->truck3数据卡顿超过60s,清理位置" <<endl;
        g_log.close();
    }

    if ((ros::Time::now() - path_pub_time_1).toSec() >= 60.0 )
    {
        path1_pause = true;
        std::fstream g_log;
        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
        g_log<< "-->truck_path-1数据卡顿超过60s,清理path" <<endl;
        g_log.close();
    }
    if ((ros::Time::now() - path_pub_time_2).toSec() >= 60.0 )
    {
        path2_pause = true;
        std::fstream g_log;
        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
        g_log<< "-->truck_path-2数据卡顿超过60s,清理path" <<endl;
        g_log.close();
    }
    if ((ros::Time::now() - path_pub_time_3).toSec() >= 60.0 )
    {
        path3_pause = true;
        std::fstream g_log;
        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
        g_log<< "-->truck_path-3数据卡顿超过60s,清理path" <<endl;
        g_log.close();
    }


    if(msg_Decision2Plan.plan_mode == 1 || msg_Decision2Plan.plan_mode == 5)
    {
        plan_trigger = msg_Decision2Plan;
        float covariance[36] = {0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.06853892326654787};  // large covariance on rot z 
        init_pose_stamped.header.frame_id = "map";
        init_pose_stamped.header.stamp = ros::Time::now();
        init_pose_stamped.pose.pose.position.x = gps_info.e;
        //i = gps_info.e;
        init_pose_stamped.pose.pose.position.y = gps_info.n;
        init_pose_stamped.pose.pose.orientation = tf::createQuaternionMsgFromYaw(gps_info.Heading*M_PI/180.0);
         for(int i = 0; i < 36; i++)
     {
         init_pose_stamped.pose.covariance[i] = covariance[i];
     } 
        goal_pose_stamped.header.frame_id = "map";
        goal_pose_stamped.header.stamp = ros::Time::now();
        goal_pose_stamped.pose.position.x = msg_Decision2Plan.tgt_x;
        goal_pose_stamped.pose.position.y = msg_Decision2Plan.tgt_y;
        goal_pose_stamped.pose.orientation = tf::createQuaternionMsgFromYaw(msg_Decision2Plan.tgt_yaw*M_PI/180.0);
        init_pose_pub_.publish(init_pose_stamped);
        goal_pose_pub_.publish(goal_pose_stamped);
        w_h_points[0].clear();
        w_h_points[1].clear();
        double temp;
        if (msg_Decision2Plan.tgt_type == 2  )
        {
            set_wall(msg_Decision2Plan.tgt_x , msg_Decision2Plan.tgt_y , msg_Decision2Plan.tgt_yaw);
            //set_shape_3(msg_Decision2Plan.tgt_x , msg_Decision2Plan.tgt_y , msg_Decision2Plan.tgt_yaw , 7);
        }
        if (msg_Decision2Plan.tgt_type == 4 &&  msg_Decision2Plan.tgt_y > 5474600)
        {
            set_wall_2(msg_Decision2Plan.tgt_x , msg_Decision2Plan.tgt_y , msg_Decision2Plan.tgt_yaw);
            //set_shape_3(msg_Decision2Plan.tgt_x , msg_Decision2Plan.tgt_y , msg_Decision2Plan.tgt_yaw , 7);
            //set_wall_1(msg_Decision2Plan.tgt_x , msg_Decision2Plan.tgt_y , msg_Decision2Plan.tgt_yaw);
        }
        if (msg_Decision2Plan.tgt_type == 4 &&  msg_Decision2Plan.tgt_y < 5474600)
        {
            set_wall_2(msg_Decision2Plan.tgt_x , msg_Decision2Plan.tgt_y , msg_Decision2Plan.tgt_yaw);
            //set_shape_3(msg_Decision2Plan.tgt_x , msg_Decision2Plan.tgt_y , msg_Decision2Plan.tgt_yaw , 7);
            //set_veh_init(msg_Decision2Plan.tgt_x , msg_Decision2Plan.tgt_y , msg_Decision2Plan.tgt_yaw);
            //set_wall_1(msg_Decision2Plan.tgt_x , msg_Decision2Plan.tgt_y , msg_Decision2Plan.tgt_yaw);
        }
        if ( msg_Decision2Plan.tgt_type == 5 )
        {
            set_wall_out(gps_info.e , gps_info.n , gps_info.Heading);
            set_veh_vir(520155,5474730,90);
            set_veh_vir(520146,5474730,90);
//            set_veh_vir(520153,5474715,90);
//            set_veh_vir(520146,5474715,90);

        }
        set_veh_init(gps_info.e , gps_info.n , gps_info.Heading);

        //std::cout << "----------------other_vehicle3.path:" << other_vehicle3.path.size() << std::endl;

        if ( path1_pause )
        {
            other_vehicle1.path.clear();
            std::fstream g_log;
            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
            g_log<< "-->truck1_path数据卡顿为true,清理" <<endl;
            g_log.close();
        }
        if ( path2_pause )
        {
            other_vehicle2.path.clear();
            std::fstream g_log;
            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
            g_log<< "-->truck2_path数据卡顿为true,清理" <<endl;
            g_log.close();
        }
        if ( path3_pause )
        {
            other_vehicle3.path.clear();
            std::fstream g_log;
            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
            g_log<< "-->truck3_path数据卡顿为true,清理" <<endl;
            g_log.close();
        }

        if (other_vehicle1.path.empty())
        {
            set_veh(truck1.position[0],truck1.position[1],truck1.position[3]);
        }
        if (other_vehicle2.path.empty())
        {
            set_veh(truck2.position[0],truck2.position[1],truck2.position[3]);
        }
        if (other_vehicle3.path.empty())
        {
            set_veh(truck3.position[0],truck3.position[1],truck3.position[3]);
        }
        vehicle_plan::TrajectoryPoint self_current_pose;
        self_current_pose.x = gps_info.e;
        self_current_pose.y = gps_info.n;
        self_current_pose.yaw = (gps_info.Heading*M_PI)/180.0;
        auto self_outline = self_vehicle.getOutline(self_current_pose);
        if (!other_vehicle1.path.empty())
        {
	    auto last_point = path1.unreached_trajectory.back();
        auto other_vehicle1_outline = other_vehicle1.getOutline(last_point);
            if ( !checkCollision(self_outline, other_vehicle1_outline) )
            {
                set_veh_vir(last_point.x,last_point.y,last_point.yaw*57.3);

            }
            else
            {
                std::fstream g_log;
                g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                g_log.seekg(0,g_log.end);
                g_log<<"other_vehicle1 back 点与当前车位置冲突，不作考虑"<< endl;
            }
        }
        if (!other_vehicle2.path.empty())
        {
	    auto last_point = path2.unreached_trajectory.back();
        auto other_vehicle2_outline = other_vehicle2.getOutline(last_point);

        if ( !checkCollision(self_outline, other_vehicle2_outline) )
        {
            set_veh_vir(last_point.x,last_point.y,last_point.yaw*57.3);

        }
        else
        {
            std::fstream g_log;
            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
            g_log.seekg(0,g_log.end);
            g_log<<"other_vehicle2 back 点与当前车位置冲突，不作考虑"<< endl;
        }
        }
        if (!other_vehicle3.path.empty())
        {
	    auto last_point = path3.unreached_trajectory.back();
        auto other_vehicle3_outline = other_vehicle3.getOutline(last_point);

        if ( !checkCollision(self_outline, other_vehicle3_outline) )
        {
            set_veh_vir(last_point.x,last_point.y,last_point.yaw*57.3);

        }
        else
        {
            std::fstream g_log;
            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
            g_log.seekg(0,g_log.end);
            g_log<<"other_vehicle3 back 点与当前车位置冲突，不作考虑"<< endl;
        }
        }

//        path1.unreached_trajectory.clear();
//        path2.unreached_trajectory.clear();
//        path3.unreached_trajectory.clear();

        set_digger(digger2.position[0],digger2.position[1],digger2.position[3] , 3 , 3 );
        time_t curtime;
        time(&curtime);
        tm* nowtime = localtime(&curtime);
        std::fstream g_log;
        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
        g_log.seekg(0,g_log.end);
        int buf_len = g_log.tellg();
        static std::ofstream f_log;
        if (buf_len/1024 < 6000)
        {
            g_log<<1900+nowtime->tm_year<<"-"<<1+nowtime->tm_mon<<"-"<< nowtime->tm_mday<<"-"<<nowtime->tm_hour<< ":" << nowtime->tm_min << ":" << nowtime->tm_sec<<endl;
            int type =  msg_Decision2Plan.tgt_type;
            g_log<<"目标点类型："<< type << endl;
            g_log<<"初始位置："<< fixed << setprecision(8)<<gps_info.e << ","<< init_pose_stamped.pose.pose.position.y << ","<< gps_info.Heading<<endl;
            g_log<<"目标位置："<< fixed << setprecision(8)<< msg_Decision2Plan.tgt_x << ","<< msg_Decision2Plan.tgt_y << ","<< msg_Decision2Plan.tgt_yaw << endl;
            g_log<<"truck1："<< fixed << setprecision(8)<< truck1.position[0] << ","<< truck1.position[1] << ","<< truck1.position[3] << endl;
            g_log<<"truck2："<< fixed << setprecision(8)<< truck2.position[0] << ","<< truck2.position[1] << ","<< truck2.position[3] << endl;
            g_log<<"truck3："<< fixed << setprecision(8)<< truck3.position[0] << ","<< truck3.position[1] << ","<< truck3.position[3] << endl;
        if (!other_vehicle1.path.empty())
        {
            g_log<<"path_truck1："<< fixed << setprecision(8)<<  path1.unreached_trajectory.back().x << ","<< path1.unreached_trajectory.back().y << ","<< path1.unreached_trajectory.back().yaw*57.3 << endl;
        }
        if (!other_vehicle2.path.empty())
        {
            g_log<<"path_truck2："<< fixed << setprecision(8)<<  path2.unreached_trajectory.back().x << ","<< path2.unreached_trajectory.back().y << ","<< path2.unreached_trajectory.back().yaw*57.3 << endl;
        }
        if (!other_vehicle3.path.empty())
        {
            g_log<<"path_truck3："<< fixed << setprecision(8)<<  path3.unreached_trajectory.back().x << ","<< path3.unreached_trajectory.back().y << ","<< path3.unreached_trajectory.back().yaw*57.3  << endl;
        }

        }
        else
        {
            f_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out);
            f_log<<1900+nowtime->tm_year<<"-"<<1+nowtime->tm_mon<<"-"<< nowtime->tm_mday<<"-"<<nowtime->tm_hour<< ":" << nowtime->tm_min << ":" << nowtime->tm_sec<<endl;
            int type =  msg_Decision2Plan.tgt_type;
            f_log<<"目标点类型："<< type << endl;
            f_log<<"初始位置："<< fixed << setprecision(10)<<init_pose_stamped.pose.pose.position.x << ","<< init_pose_stamped.pose.pose.position.y << ","<< gps_info.Heading<<endl;
            f_log<<"目标位置："<< fixed << setprecision(10)<< msg_Decision2Plan.tgt_x << ","<< msg_Decision2Plan.tgt_y << ","<< msg_Decision2Plan.tgt_yaw << endl;
            f_log<<"truck1："<< fixed << setprecision(8)<< truck1.position[0] << ","<< truck1.position[1] << ","<< truck1.position[3] << endl;
            f_log<<"truck2："<< fixed << setprecision(8)<< truck2.position[0] << ","<< truck2.position[1] << ","<< truck2.position[3] << endl;
            f_log<<"truck3："<< fixed << setprecision(8)<< truck3.position[0] << ","<< truck3.position[1] << ","<< truck3.position[3] << endl;
         if (!other_vehicle1.path.empty())
        {
            f_log<<"path_truck1："<< fixed << setprecision(8)<<  path1.unreached_trajectory.back().x << ","<< path1.unreached_trajectory.back().y << ","<< path1.unreached_trajectory.back().yaw*57.3  << endl;
        }
        if (!other_vehicle2.path.empty())
        {
            f_log<<"path_truck2："<< fixed << setprecision(8)<<  path2.unreached_trajectory.back().x << ","<< path2.unreached_trajectory.back().y << ","<< path2.unreached_trajectory.back().yaw*57.3 << endl;
        }
        if (!other_vehicle3.path.empty())
        {
            f_log<<"path_truck3："<< fixed << setprecision(8)<<  path3.unreached_trajectory.back().x << ","<< path3.unreached_trajectory.back().y << ","<< path3.unreached_trajectory.back().yaw*57.3  << endl;
        }
        }
        g_log.close();
        f_log.close();
        cout<< "global_plan版本：1.1.3" <<endl;
        cout<< "\033[4;34;43m" <<"时间:"<<1900+nowtime->tm_year<<"-"<<1+nowtime->tm_mon<<"-"<< nowtime->tm_mday<<"-"<<nowtime->tm_hour<< ":" << nowtime->tm_min << ":" << nowtime->tm_sec<<endl;
        cout<< "\033[4;34;43m" <<"初始位置e："<< fixed << setprecision(10) << init_pose_stamped.pose.pose.position.x << ","<< init_pose_stamped.pose.pose.position.y << ","<< gps_info.Heading<<endl;
        cout<< "\033[4;34;43m" <<"目标位置："<< fixed << setprecision(10)<< msg_Decision2Plan.tgt_x << ","<< msg_Decision2Plan.tgt_y << ","<< msg_Decision2Plan.tgt_yaw << endl;
    }
}

HybridAStarFlow::HybridAStarFlow(ros::NodeHandle &nh) {
    double steering_angle = nh.param("planner/steering_angle", 10);
    int steering_angle_discrete_num = nh.param("planner/steering_angle_discrete_num", 1);
    double wheel_base = nh.param("planner/wheel_base", 1.0);
    double segment_length = nh.param("planner/segment_length", 1.6);
    int segment_length_discrete_num = nh.param("planner/segment_length_discrete_num", 8);
    double steering_penalty = nh.param("planner/steering_penalty", 1.05);
    double steering_change_penalty = nh.param("planner/steering_change_penalty", 1.5);
    double reversing_penalty = nh.param("planner/reversing_penalty", 2.0);
    double shot_distance = nh.param("planner/shot_distance", 5.0);
    conflict_flag = false;
    kinodynamic_astar_searcher_ptr_ = std::make_shared<HybridAStar>(
            steering_angle, steering_angle_discrete_num, segment_length, segment_length_discrete_num, wheel_base,
            steering_penalty, reversing_penalty, steering_change_penalty, shot_distance
    );
    kinodynamic_astar_searcher_ptr_1 = std::make_shared<HybridAStar>(
            steering_angle, steering_angle_discrete_num, 7.0, 8, wheel_base,
            1.05, 10.0, 1.5, 45.0
    );
    kinodynamic_astar_searcher_ptr_2 = std::make_shared<HybridAStar>(
            steering_angle, steering_angle_discrete_num, 1.5, 8, wheel_base,
            1.0, 1.0, 2.0, 45.0
    );
    // /move_base/local_costmap/costmap
    costmap_sub_ptr_ = std::make_shared<CostMapSubscriber>(nh, "/global/map", 1); // /move_base/global_costmap/costmap
    init_pose_sub_ptr_ = std::make_shared<InitPoseSubscriber2D>(nh, "/initialpose_1", 1);
    goal_pose_sub_ptr_ = std::make_shared<GoalPoseSubscriber2D>(nh, "/move_base_simple/goal_1", 1);

    gps_sub = nh.subscribe("/gps_data" ,1, gpsCallBack);  
    Decision2Plan_sub = nh.subscribe("/msg_decision2plan_trigger" ,1, decisionCallBack);
    //mpc_sub = nh.subscribe("/Data_test" ,1, mpcCallBack);
    //Plan_sub = nh.subscribe("/plan_info_des" ,1, planCallBack);
    global_sub = nh.subscribe("/map" ,1, globalCallBack);

    digger1_sub = nh.subscribe("/digger1_pos" ,1, digger1_CallBack);
    digger2_sub = nh.subscribe("/digger2_pos" ,1, digger2_CallBack);
    truck1_sub = nh.subscribe("/truck1_pos" ,1, truck1_CallBack);
    truck2_sub = nh.subscribe("/truck2_pos" ,1, truck2_CallBack);
    truck3_sub = nh.subscribe("/truck3_pos" ,1, truck3_CallBack);

    path1_sub = nh.subscribe("/path1_pos" ,1, path1_callback);
    path2_sub = nh.subscribe("/path2_pos" ,1, path2_callback);
    path3_sub = nh.subscribe("/path3_pos" ,1, path3_callback);
    mqtt_pub_time_1 = ros::Time::now();
    mqtt_pub_time_2 = ros::Time::now();
    mqtt_pub_time_3 = ros::Time::now();
    path_pub_time_1 = ros::Time::now();
    path_pub_time_2 = ros::Time::now();
    path_pub_time_3 = ros::Time::now();
    path1_pause = false;
    path2_pause = false;
    path3_pause = false;

    self_vehicle.length = 9.6;
    self_vehicle.width = 4.4;
    self_vehicle.min_speed = 2.0; // 最小速度
    self_vehicle.max_speed = 10.0; // 最大速度
    self_vehicle.front_to_rear = 6.8;
    self_vehicle.rear_to_tail = 2.8;
//     message_filters::Subscriber<vehicle_plan::Plan_2_mqtt> path1_sub(nh, "/path1_pos", 1);
//     message_filters::Subscriber<vehicle_plan::Plan_2_mqtt> path2_sub(nh, "/path2_pos", 1);
//     message_filters::Subscriber<vehicle_plan::Plan_2_mqtt> path3_sub(nh, "/path3_pos", 1);
//     message_filters::Synchronizer<message_filters::sync_policies::ExactTime<vehicle_plan::Plan_2_mqtt,
//                                                                             vehicle_plan::Plan_2_mqtt,
//                                                                             vehicle_plan::Plan_2_mqtt>> sync(
//     message_filters::sync_policies::ExactTime<vehicle_plan::Plan_2_mqtt,
//                                                    vehicle_plan::Plan_2_mqtt,
//                                                    vehicle_plan::Plan_2_mqtt>(10), path1_sub, path2_sub, path3_sub);
//     sync.registerCallback(path_all_callback);

    path_pub_ = nh.advertise<nav_msgs::Path>("searched_path", 1);
    path_pub_1 = nh.advertise<nav_msgs::Path>("searched_path_1", 1);
    path_pub_oth1 = nh.advertise<nav_msgs::Path>("other_path_1", 1);
    path_pub_oth2 = nh.advertise<nav_msgs::Path>("other_path_2", 1);
    path_pub_oth3 = nh.advertise<nav_msgs::Path>("other_path_3", 1);


    searched_tree_pub_ = nh.advertise<visualization_msgs::Marker>("searched_tree", 1);
    vehicle_path_pub_ = nh.advertise<visualization_msgs::MarkerArray>("vehicle_path", 1);
    grid_path_pub_ = nh.advertise<global_plan::grid_plan>("grid_path", 1);
    alive_pub_ = nh.advertise<global_plan::grid_plan>("AliveMode", 1);
    init_pose_pub_ = nh.advertise<geometry_msgs::PoseWithCovarianceStamped>("/initialpose_1", 10);
    goal_pose_pub_ = nh.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal_1", 10);
    map_pub_ = nh.advertise<nav_msgs::OccupancyGrid>("/map", 10);
    trigger_pub_ = nh.advertise<decision::msg_Decision2Plan_Trigger>("/msg_decision2plan_trigger", 10);
    has_map_ = false;
}

global_plan::grid_plan smoothPath(const VectorVec3d &path) {
   nav_msgs::Path nav_path;
   global_plan::grid_plan grid_path;
   global_plan::grid_plan grid_path_1;
   std::vector<std::vector<double>> path_raw(3);
   std::vector<std::vector<double>> path_raw_(3);
   geometry_msgs::PoseStamped pose_stamped;
   nav_msgs::Path nav_path_1;
   geometry_msgs::PoseStamped pose_stamped_1;
   for (const auto &pose: path) {
       pose_stamped.header.frame_id = "map";
       pose_stamped.pose.position.x = pose.x();
       pose_stamped.pose.position.y = pose.y();
       //cout<< pose_stamped.pose.position.x << "," <<  pose_stamped.pose.position.y << endl;
       pose_stamped.pose.position.z = 0.5;
       pose_stamped.pose.orientation = tf::createQuaternionMsgFromYaw(pose.z());
       nav_path.poses.emplace_back(pose_stamped);
       pose_stamped.pose.position.z = pose.z();
       grid_path.poses.emplace_back(pose_stamped);
       path_raw_[0].push_back(pose.x() );
       path_raw_[1].push_back(pose.y()   );
       path_raw_[2].push_back(pose.z());
       //ROS_INFO( "HEADING:%f" , pose.z()*57.3);
   }
   double discrete_steer;
   //smooth
   double tracking_angle_1;
   double tracking_angle_2;
   path_raw[0].clear();
   path_raw[1].clear();
   path_raw[2].clear();
   for(int i = 0; i < (path_raw_[0].size()) - 1; i += 1){
       //ROS_INFO( "HEADING:%f" , path_raw_[2][i-1]);
       //tracking_angle_3 = std::atan2(path_raw_[1][i-1] - path_raw_[1][i-2],path_raw_[0][i-1] - path_raw_[0][i-2]);
       tracking_angle_1 =Mod2Pi( std::atan2(path_raw_[1][i] - path_raw_[1][i-1],path_raw_[0][i] - path_raw_[0][i-1]));
       tracking_angle_2 =Mod2Pi( std::atan2(path_raw_[1][i+1] - path_raw_[1][i],path_raw_[0][i+1] - path_raw_[0][i]));
               path_raw[0].push_back(path_raw_[0][i]);
               path_raw[1].push_back(path_raw_[1][i]);
               path_raw[2].push_back(path_raw_[2][i]);
   if ( (std::abs(Mod2Pi(tracking_angle_2 - tracking_angle_1)) > (M_PI_2)) && path_raw[0].size() <=2 )
   {
       path_raw[0].clear();
       path_raw[1].clear();
       path_raw[2].clear();
       path_raw[0].push_back(path_raw_[0][i]);
       path_raw[1].push_back(path_raw_[1][i]);
       path_raw[2].push_back(path_raw_[2][i]);
   }

   if ( (std::abs(Mod2Pi(tracking_angle_2 - tracking_angle_1)) > (M_PI_2)) && path_raw[0].size() >2 )

   {
       ROS_INFO("SIZE_of_path_raw:%d",path_raw[0].size());

           vector<vector<double>> sp_path_(4);
           if (true)
           {
               std::vector<std::vector<double>> path_raw_4;
               std::vector<std::vector<double>> path_raw_1(3);
               path_raw_4 = findPoints(path_raw, 4.725 ,  grid);
               //ROS_INFO("SIZE_of_path_raw_1:%d",path_raw_1[0].size());
               for (const auto& p : path_raw_4) {
                   //std::cout << "(" << p[0] << ", " << p[1] << ", " << (std::isnan(p[2]) ? "NaN" : std::to_string(p[2])) << ")\n";
                   path_raw_1[0].push_back(p[0]);
                   path_raw_1[1].push_back(p[1]);

               }
           CubicSpline2D my_spline2D(path_raw_1[0],path_raw_1[1]);
           sp_path_ = my_spline2D.calc_path_with_xy_yaw_curv(0.4);
           }
           else {
                           for(int i = 0; i < int((path_raw[0].size()) ); i ++)
                           {
                               sp_path_[0].push_back(path_raw[0][i]);
                               sp_path_[1].push_back(path_raw[1][i]);
                               sp_path_[2].push_back(path_raw[2][i]);
                           }
           }




           if (std::abs(Mod2Pi(tracking_angle_1 - Mod2Pi(path_raw_[2][i]))) < (M_PI_2))
           {
               for(int i = 0; i < sp_path_[0].size(); i ++){
                 pose_stamped_1.header.frame_id = "map";
                 pose_stamped_1.pose.position.x = sp_path_[0][i];
                 pose_stamped_1.pose.position.y = sp_path_[1][i];
                 pose_stamped_1.pose.position.z = 0.5;
                 pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(sp_path_[2][i]);
                 //double discrete_steer;
                 discrete_steer = 57.3*std::atan(Mod2Pi(Mod2Pi(sp_path_[2][i+1]) - Mod2Pi(sp_path_[2][i])) *4.725 / sqrt(pow((sp_path_[1][i+1] - sp_path_[1][i]),2)+pow((sp_path_[0][i+1] - sp_path_[0][i]),2)));
                 if (i == sp_path_[0].size()-1)
                 {
                     discrete_steer = 57.3*std::atan(Mod2Pi(Mod2Pi(sp_path_[2][i]) - Mod2Pi(sp_path_[2][i-1])) *4.725 / sqrt(pow((sp_path_[1][i] - sp_path_[1][i-1]),2)+pow((sp_path_[0][i] - sp_path_[0][i-1]),2)));
                 }

                 nav_path_1.poses.emplace_back(pose_stamped_1);
                 pose_stamped_1.pose.position.z = Mod2Pi(sp_path_[2][i]);
                 grid_path_1.poses.emplace_back(pose_stamped_1);
                 grid_path_1.directions.emplace_back(0);
                 grid_path_1.phi.emplace_back(discrete_steer);
                 //ROS_INFO( "discrete_steer:0,%f,%f,%f , %f " , sp_path_[0][i] , sp_path_[1][i] , pose_stamped_1.pose.position.z*57.3, discrete_steer);



               }
           }
           else
           {
               for(int i = 0; i < sp_path_[0].size(); i ++){
                 pose_stamped_1.header.frame_id = "map";
                 pose_stamped_1.pose.position.x = sp_path_[0][i];
                 pose_stamped_1.pose.position.y = sp_path_[1][i];
                 pose_stamped_1.pose.position.z = 0.5;
                 if(true)
                 {
                     pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(sp_path_[2][i]+M_PI);
                     //double discrete_steer;
                     discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i+1]+M_PI) - Mod2Pi(sp_path_[2][i]+M_PI)) *4.725 / sqrt(pow((sp_path_[1][i+1] - sp_path_[1][i]),2)+pow((sp_path_[0][i+1] - sp_path_[0][i]),2)));
                     if (i == sp_path_[0].size()-1)
                     {
                         discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i] + M_PI) - Mod2Pi(sp_path_[2][i-1]+ M_PI)) *4.725 / sqrt(pow((sp_path_[1][i] - sp_path_[1][i-1]),2)+pow((sp_path_[0][i] - sp_path_[0][i-1]),2)));
                     }
                     nav_path_1.poses.emplace_back(pose_stamped_1);
                     pose_stamped_1.pose.position.z = Mod2Pi(sp_path_[2][i]+M_PI);
                     grid_path_1.poses.emplace_back(pose_stamped_1);
                     grid_path_1.directions.emplace_back(1);
                     grid_path_1.phi.emplace_back(discrete_steer);
                     //ROS_INFO( "discrete_steer:1,%f,%f,%f , %f " , sp_path_[0][i] , sp_path_[1][i] , pose_stamped_1.pose.position.z*57.3, discrete_steer);
                 }
                 else {
                     pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(sp_path_[2][i]);
                     //double discrete_steer;
                     discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i+1]) - Mod2Pi(sp_path_[2][i])) *4.725 / sqrt(pow((sp_path_[1][i+1] - sp_path_[1][i]),2)+pow((sp_path_[0][i+1] - sp_path_[0][i]),2)));
                     if (i == sp_path_[0].size()-1)
                     {
                         discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i] ) - Mod2Pi(sp_path_[2][i-1])) *4.725 / sqrt(pow((sp_path_[1][i] - sp_path_[1][i-1]),2)+pow((sp_path_[0][i] - sp_path_[0][i-1]),2)));
                     }
                     nav_path_1.poses.emplace_back(pose_stamped_1);
                     pose_stamped_1.pose.position.z = Mod2Pi(sp_path_[2][i]);
                     grid_path_1.poses.emplace_back(pose_stamped_1);
                     grid_path_1.directions.emplace_back(1);
                     grid_path_1.phi.emplace_back(discrete_steer);
                     //ROS_INFO( "discrete_steer:1,%f,%f,%f , %f " , sp_path_[0][i] , sp_path_[1][i] , pose_stamped_1.pose.position.z*57.3, discrete_steer);
                 }

               }
           }
       path_raw[0].clear();
       path_raw[1].clear();
       path_raw[2].clear();


           path_raw[0].push_back(path_raw_[0][i]);
           path_raw[1].push_back(path_raw_[1][i]);
           path_raw[2].push_back(path_raw_[2][i]);

       }
   else if ( i == (path_raw_[0].size()) -2 &&  path_raw_[0].size() > 2  )
   {

           path_raw[0].push_back(path_raw_[0][(path_raw_[0].size()) -1]);
           path_raw[1].push_back(path_raw_[1][(path_raw_[0].size()) -1]);
           path_raw[2].push_back(path_raw_[2][(path_raw_[0].size()) -1]);
           ROS_INFO("SIZE_of_path_raw_end:%d",path_raw[0].size());
           vector<vector<double>> sp_path_(4);
           if (true)
           {
               std::vector<std::vector<double>> path_raw_4;
               std::vector<std::vector<double>> path_raw_1(3);
               path_raw_4 = findPoints(path_raw, 4.725 ,  grid);
               //ROS_INFO("SIZE_of_path_raw_1:%d",path_raw_1[0].size());
               for (const auto& p : path_raw_4) {
                   //std::cout << "(" << p[0] << ", " << p[1] << ", " << (std::isnan(p[2]) ? "NaN" : std::to_string(p[2])) << ")\n";
                   path_raw_1[0].push_back(p[0]);
                   path_raw_1[1].push_back(p[1]);

               }
           CubicSpline2D my_spline2D(path_raw_1[0],path_raw_1[1]);
           sp_path_ = my_spline2D.calc_path_with_xy_yaw_curv(0.4);
           }
           else {
                           for(int i = 0; i < int((path_raw[0].size()) ); i ++)
                           {
                               sp_path_[0].push_back(path_raw[0][i]);
                               sp_path_[1].push_back(path_raw[1][i]);
                               sp_path_[2].push_back(path_raw[2][i]);
                           }
           }


       if (std::abs(Mod2Pi(tracking_angle_2 -Mod2Pi( path_raw_[2][i]))) < (M_PI_2) )
       {

           for(int i = 0; i < sp_path_[0].size(); i ++){
             pose_stamped_1.header.frame_id = "map";
             pose_stamped_1.pose.position.x = sp_path_[0][i];
             pose_stamped_1.pose.position.y = sp_path_[1][i];
             pose_stamped_1.pose.position.z = 0.5;
             pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(sp_path_[2][i]);
             discrete_steer = 57.3*std::atan(Mod2Pi(Mod2Pi(sp_path_[2][i+1]) - Mod2Pi(sp_path_[2][i])) *4.725 / sqrt(pow((sp_path_[1][i+1] - sp_path_[1][i]),2)+pow((sp_path_[0][i+1] - sp_path_[0][i]),2)));
             if (i == sp_path_[0].size()-1)
             {
                 discrete_steer = 57.3*std::atan(Mod2Pi(Mod2Pi(sp_path_[2][i]) - Mod2Pi(sp_path_[2][i-1])) *4.725 / sqrt(pow((sp_path_[1][i] - sp_path_[1][i-1]),2)+pow((sp_path_[0][i] - sp_path_[0][i-1]),2)));
             }
             nav_path_1.poses.emplace_back(pose_stamped_1);
             pose_stamped_1.pose.position.z = Mod2Pi(sp_path_[2][i]);
             grid_path_1.poses.emplace_back(pose_stamped_1);
             grid_path_1.directions.emplace_back(0);
             grid_path_1.phi.emplace_back(discrete_steer);
             //ROS_INFO( "discrete_steer:0,%f,%f,%f , %f " , sp_path_[0][i] , sp_path_[1][i] , pose_stamped_1.pose.position.z*57.3, discrete_steer);


           }
       }
       else
       {
           for(int i = 0; i < sp_path_[0].size(); i ++){
             pose_stamped_1.header.frame_id = "map";
             pose_stamped_1.pose.position.x = sp_path_[0][i];
             pose_stamped_1.pose.position.y = sp_path_[1][i];
             pose_stamped_1.pose.position.z = 0.5;
              if(true)
              {
                  pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(sp_path_[2][i]+M_PI);
                  //double discrete_steer;
                  discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i+1]+M_PI) - Mod2Pi(sp_path_[2][i]+M_PI)) *4.725 / sqrt(pow((sp_path_[1][i+1] - sp_path_[1][i]),2)+pow((sp_path_[0][i+1] - sp_path_[0][i]),2)));
                  if (i == sp_path_[0].size()-1)
                  {
                      discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i] + M_PI) - Mod2Pi(sp_path_[2][i-1]+ M_PI)) *4.725 / sqrt(pow((sp_path_[1][i] - sp_path_[1][i-1]),2)+pow((sp_path_[0][i] - sp_path_[0][i-1]),2)));
                  }
                  nav_path_1.poses.emplace_back(pose_stamped_1);
                  pose_stamped_1.pose.position.z = Mod2Pi(sp_path_[2][i]+M_PI);
                  grid_path_1.poses.emplace_back(pose_stamped_1);
                  grid_path_1.directions.emplace_back(1);
                  grid_path_1.phi.emplace_back(discrete_steer);
                  //ROS_INFO( "discrete_steer:1,%f,%f,%f , %f " , sp_path_[0][i] , sp_path_[1][i] , pose_stamped_1.pose.position.z*57.3, discrete_steer);
              }
              else {
                  pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(sp_path_[2][i]);
                  //double discrete_steer;
                  discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i+1]) - Mod2Pi(sp_path_[2][i])) *4.725 / sqrt(pow((sp_path_[1][i+1] - sp_path_[1][i]),2)+pow((sp_path_[0][i+1] - sp_path_[0][i]),2)));
                  if (i == sp_path_[0].size()-1)
                  {
                      discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i] ) - Mod2Pi(sp_path_[2][i-1])) *4.725 / sqrt(pow((sp_path_[1][i] - sp_path_[1][i-1]),2)+pow((sp_path_[0][i] - sp_path_[0][i-1]),2)));
                  }
                  nav_path_1.poses.emplace_back(pose_stamped_1);
                  pose_stamped_1.pose.position.z = Mod2Pi(sp_path_[2][i]);
                  grid_path_1.poses.emplace_back(pose_stamped_1);
                  grid_path_1.directions.emplace_back(1);
                  grid_path_1.phi.emplace_back(discrete_steer);
                  //ROS_INFO( "discrete_steer:1,%f,%f,%f , %f " , sp_path_[0][i] , sp_path_[1][i] , pose_stamped_1.pose.position.z*57.3, discrete_steer);
              }




           }
       }
       path_raw[0].clear();
       path_raw[1].clear();
       path_raw[2].clear();
       break;
   }

   }
   return(grid_path);
}

double Dis(const Vec3d& p1, const Vec3d& p2) {
    return std::sqrt(std::pow(p1[0] - p2[0], 2) + std::pow(p1[1] - p2[1], 2));
}

void HybridAStarFlow::Run() {
    AliveMode.Alive_Mode += 1;
    if (AliveMode.Alive_Mode == 61)
    {
        AliveMode.Alive_Mode = 1;
    }
    alive_pub_.publish(AliveMode);
                    // if(!path_pause(path1)   )
                    // {
                    //     //std::fstream g_log;
                    //     //g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                    //     //g_log<< "-->有其他车辆1卡住不动，无法协同,清理路径" <<endl;
                    //         //global_plan::grid_plan grid_path;
                    //         //grid_path.header.frame_id = "map";
                    //         //grid_path.header.stamp = timestamp_;
                    //         //grid_path.Plan_Status = 6;
                    //         //grid_path_pub_.publish(grid_path);
                    //         //g_log.close();
                    //         //other_vehicle1.path.clear();
                    // }
                    // if( !path_pause_1(path2) )
                    // {
                    //     //std::fstream g_log;
                    //     //g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                    //     //g_log<< "-->有其他车辆2卡住不动，无法协同,清理路径" <<endl;
                    //         //global_plan::grid_plan grid_path;
                    //         //grid_path.header.frame_id = "map";
                    //         //grid_path.header.stamp = timestamp_;
                    //         //grid_path.Plan_Status = 6;
                    //         //grid_path_pub_.publish(grid_path);
                    //         //g_log.close();
                    //         //other_vehicle2.path.clear();

                    // }
                    // if(!path_pause_2(path3))
                    // {
                    //     //std::fstream g_log;
                    //     //g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                    //     //g_log<< "-->有其他车辆3卡住不动，无法协同,清理路径" <<endl;
                    //         //global_plan::grid_plan grid_path;
                    //         //grid_path.header.frame_id = "map";
                    //         //grid_path.header.stamp = timestamp_;
                    //         //grid_path.Plan_Status = 6;
                    //         //grid_path_pub_.publish(grid_path);
                    //         //g_log.close();
                    //         //std::cout << "卡住"<< std::endl;
                    //         //other_vehicle3.path.clear();
                    // }
    ReadData();
    if (!has_map_) {
        if (costmap_deque_.empty()) {

            return;
        }
        current_costmap_ptr_ = costmap_deque_.front();
        costmap_deque_.pop_front();
        const double map_resolution = 0.2;

        kinodynamic_astar_searcher_ptr_->Init(
                0.0,
                current_costmap_ptr_->info.width * current_costmap_ptr_->info.resolution ,
                0.0,
                current_costmap_ptr_->info.height * current_costmap_ptr_->info.resolution  ,
                current_costmap_ptr_->info.resolution,
                map_resolution
        );

        kinodynamic_astar_searcher_ptr_1->Init(
                0.0,
                current_costmap_ptr_->info.width * current_costmap_ptr_->info.resolution ,
                0.0,
                current_costmap_ptr_->info.height * current_costmap_ptr_->info.resolution  ,
                current_costmap_ptr_->info.resolution,
                map_resolution
        );

        kinodynamic_astar_searcher_ptr_2->Init(
                0.0,
                current_costmap_ptr_->info.width * current_costmap_ptr_->info.resolution ,
                0.0,
                current_costmap_ptr_->info.height * current_costmap_ptr_->info.resolution  ,
                current_costmap_ptr_->info.resolution,
                map_resolution
        );

        unsigned int map_w = std::floor((current_costmap_ptr_->info.width * current_costmap_ptr_->info.resolution )/ map_resolution);
        unsigned int map_h = std::floor((current_costmap_ptr_->info.height* current_costmap_ptr_->info.resolution ) / map_resolution);
        for (unsigned int w = 0; w < map_w; ++w) {
            for (unsigned int h = 0; h < map_h; ++h) {
                auto x = static_cast<unsigned int> ((w + 0.5) * map_resolution
                                                    / current_costmap_ptr_->info.resolution) ;
                auto y = static_cast<unsigned int> ((h + 0.5) * map_resolution
                                                    / current_costmap_ptr_->info.resolution) ;

                if (current_costmap_ptr_->data[y * current_costmap_ptr_->info.width + x]) {
                    kinodynamic_astar_searcher_ptr_->SetObstacle(w, h);
                    kinodynamic_astar_searcher_ptr_1->SetObstacle(w, h);
                    kinodynamic_astar_searcher_ptr_2->SetObstacle(w, h);


                }
            }
        }

        has_map_ = true;
    }
    costmap_deque_.clear();

    while (HasStartPose() && HasGoalPose()) {
        std::fstream g_log;
        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
        g_log<< "-->收到目标点并进入规划" <<endl;
        cout<< "-->收到目标点并进入规划" <<endl;


        g_log.close();
        InitPoseData();
        double start_yaw = tf::getYaw(current_init_pose_ptr_->pose.pose.orientation);
        double goal_yaw = tf::getYaw(current_goal_pose_ptr_->pose.orientation);

        Vec3d start_state = Vec3d(
                    current_init_pose_ptr_->pose.pose.position.x - current_costmap_ptr_->info.origin.position.x,
                    current_init_pose_ptr_->pose.pose.position.y - current_costmap_ptr_->info.origin.position.y,
                start_yaw
        );
        Vec3d goal_state = Vec3d(
                    current_goal_pose_ptr_->pose.position.x - current_costmap_ptr_->info.origin.position.x,
                    current_goal_pose_ptr_->pose.position.y - current_costmap_ptr_->info.origin.position.y,
                goal_yaw
        );

        // 计算 x 和 y 的变化距离
        double distance = calculateDistance(gps_info.e, gps_info.n,  current_init_pose_ptr_->pose.pose.position.x, current_init_pose_ptr_->pose.pose.position.y);
        // 判断是否变化
        if (distance < 0.20)
        {
        }
        else
        {
            global_plan::grid_plan grid_path;
            grid_path.header.frame_id = "map";
            grid_path.header.stamp = timestamp_;
            grid_path.Plan_Status = 4;
            grid_path_pub_.publish(grid_path);
            std::cout << "自车位置发生移动，规划起始点与当前点距离超过20cm" << std::endl;
        g_log<< "-->自车位置发生移动，规划起始点与当前点距离超过20cm" <<endl;
        break;
        }

        if (plan_trigger.tgt_type == 4 || plan_trigger.tgt_type == 2 )
        {
            std::cout << "装/卸点规划" << std::endl;
            for(int i = 0; i < w_h_points[0].size(); i ++){
                     kinodynamic_astar_searcher_ptr_->SetObstacle(w_h_points[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points[1][i] - current_costmap_ptr_->info.origin.position.y);
            }

            for(int i = 0; i < w_h_points_3[0].size(); i ++){
                kinodynamic_astar_searcher_ptr_->SetNoObstacle(w_h_points_3[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_3[1][i] - current_costmap_ptr_->info.origin.position.y);
            }

            for(int i = 0; i < w_h_points_2[0].size(); i ++){
                     kinodynamic_astar_searcher_ptr_->SetObstacle(w_h_points_2[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_2[1][i] - current_costmap_ptr_->info.origin.position.y);
                 }


            int pose_f = 0;

            if (!kinodynamic_astar_searcher_ptr_->CheckCollision(current_goal_pose_ptr_->pose.position.x - current_costmap_ptr_->info.origin.position.x, current_goal_pose_ptr_->pose.position.y - current_costmap_ptr_->info.origin.position.y, goal_yaw))
            {
                std::cout << "goal_out" << std::endl;
                pose_f = 2;

            }

            if (!kinodynamic_astar_searcher_ptr_->CheckCollision(current_init_pose_ptr_->pose.pose.position.x - current_costmap_ptr_->info.origin.position.x, current_init_pose_ptr_->pose.pose.position.y - current_costmap_ptr_->info.origin.position.y, start_yaw))
            {
                pose_f = 1;
                std::cout << "init_out" << std::endl;

            }
                        if (kinodynamic_astar_searcher_ptr_->Search(start_state, goal_state)) {
                            auto path = kinodynamic_astar_searcher_ptr_->GetPath();
                            vehicle_plan::TrajectoryPoint pose_stamped;
                            self_vehicle.path.clear();
                            global_plan::grid_plan g_path = smoothPath(path);
                            for (const auto &pose: g_path.poses) {
                                pose_stamped.x = pose.pose.position.x+current_costmap_ptr_->info.origin.position.x;
                                pose_stamped.y = pose.pose.position.y+current_costmap_ptr_->info.origin.position.y;
                                pose_stamped.yaw = pose.pose.position.z;
                                self_vehicle.path.emplace_back(pose_stamped);
                                //cout << pose_stamped.x << "," << pose_stamped.y << "," << pose_stamped.yaw << endl;

                            }
                            // 检查路径冲突
                            if (checkPathConflict(self_vehicle, other_vehicle1, 0.0) || checkPathConflict(self_vehicle, other_vehicle2, 0.0) || checkPathConflict(self_vehicle, other_vehicle3, 0.0)) {
                                std::cout << "other Paths conflict detected and cannot avoid" << std::endl;
                                conflict_flag = true;
                                std::fstream g_log;
                                g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                                g_log<< "-->other Paths conflict detected and cannot avoid" <<endl;
                                    global_plan::grid_plan grid_path;
                                    grid_path.header.frame_id = "map";
                                    grid_path.header.stamp = timestamp_;
                                    grid_path.Plan_Status = 5;
                                    grid_path_pub_.publish(grid_path);
                                    g_log.close();
                                    break;
                            } else {
                                std::cout << "No path conflict." << std::endl;
                                conflict_flag = false;
                                PublishPath(path);
                            }
                            map_1 = *current_costmap_ptr_;
                            update_no_OccupancyGrid(map_1,w_h_points_3);

                            updateOccupancyGrid(map_1,w_h_points);
                            updateOccupancyGrid(map_1,w_h_points_1);
                            updateOccupancyGrid(map_1,w_h_points_2);

                            map_pub_.publish(map_1);

                        }
                        else
                        {
                                std::cout << "装/卸泊车规划：车位不合理：重规划" << std::endl;

                                for(int i = 0; i < w_h_points[0].size(); i ++){
                                         kinodynamic_astar_searcher_ptr_2->SetObstacle(w_h_points[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points[1][i] - current_costmap_ptr_->info.origin.position.y);
                                }

                                for(int i = 0; i < w_h_points_3[0].size(); i ++){
                                    kinodynamic_astar_searcher_ptr_2->SetNoObstacle(w_h_points_3[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_3[1][i] - current_costmap_ptr_->info.origin.position.y);
                                }
                                for(int i = 0; i < w_h_points_2[0].size(); i ++){
                                         kinodynamic_astar_searcher_ptr_2->SetObstacle(w_h_points_2[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_2[1][i] - current_costmap_ptr_->info.origin.position.y);
                                     }

                                int pose_f = 0;

                                if (!kinodynamic_astar_searcher_ptr_2->CheckCollision(current_goal_pose_ptr_->pose.position.x - current_costmap_ptr_->info.origin.position.x, current_goal_pose_ptr_->pose.position.y - current_costmap_ptr_->info.origin.position.y, goal_yaw))
                                {
                                    std::cout << "goal_out" << std::endl;
                                    pose_f = 2;

                                }

                                if (!kinodynamic_astar_searcher_ptr_2->CheckCollision(current_init_pose_ptr_->pose.pose.position.x - current_costmap_ptr_->info.origin.position.x, current_init_pose_ptr_->pose.pose.position.y - current_costmap_ptr_->info.origin.position.y, start_yaw))
                                {
                                    pose_f = 1;
                                    std::cout << "init_out" << std::endl;

                                }

                                            if (kinodynamic_astar_searcher_ptr_2->Search(start_state, goal_state)) {
                                                auto path = kinodynamic_astar_searcher_ptr_2->GetPath();
                                                vehicle_plan::TrajectoryPoint pose_stamped;
                                                self_vehicle.path.clear();
                                                global_plan::grid_plan g_path = smoothPath(path);
                                                for (const auto &pose: g_path.poses) {
                                                    pose_stamped.x = pose.pose.position.x+current_costmap_ptr_->info.origin.position.x;
                                                    pose_stamped.y = pose.pose.position.y+current_costmap_ptr_->info.origin.position.y;
                                                    pose_stamped.yaw = pose.pose.position.z;
                                                    self_vehicle.path.emplace_back(pose_stamped);
                                                    //cout << pose_stamped.x << "," << pose_stamped.y << "," << pose_stamped.yaw << endl;

                                                }
                                                // 检查路径冲突
                                                if (checkPathConflict(self_vehicle, other_vehicle1, 0.0) || checkPathConflict(self_vehicle, other_vehicle2, 0.0) || checkPathConflict(self_vehicle, other_vehicle3, 0.0)) {
                                                    std::cout << "other Paths conflict detected and cannot avoid!" << std::endl;
                                                    conflict_flag = true;
                                                    std::fstream g_log;
                                                    g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                                                    g_log<< "-->other Paths conflict detected and cannot avoid" <<endl;
                                                        global_plan::grid_plan grid_path;
                                                        grid_path.header.frame_id = "map";
                                                        grid_path.header.stamp = timestamp_;
                                                        grid_path.Plan_Status = 5;
                                                        grid_path_pub_.publish(grid_path);
                                                        g_log.close();
                                                        break;
                                                } else {
                                                    std::cout << "No path conflict." << std::endl;
                                                    conflict_flag = false;
                                                    PublishPath(path);
                                                }
                                                map_1 = *current_costmap_ptr_;
                                                update_no_OccupancyGrid(map_1,w_h_points_3);

                                                updateOccupancyGrid(map_1,w_h_points);
                                                updateOccupancyGrid(map_1,w_h_points_1);
                                                updateOccupancyGrid(map_1,w_h_points_2);

                                                map_pub_.publish(map_1);
                                            }
                                            else
                                            {
                                                cout<< "更换参数" <<endl;
                                                kinodynamic_astar_searcher_ptr_2->Reset();
                                                for(int i = 0; i < w_h_points_2[0].size(); i ++){
                                                         kinodynamic_astar_searcher_ptr_2->SetNoObstacle(w_h_points_2[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_2[1][i] - current_costmap_ptr_->info.origin.position.y);
                                                     }
                                                     for(int i = 0; i < w_h_points_3[0].size(); i ++){
                                                        kinodynamic_astar_searcher_ptr_2->SetNoObstacle(w_h_points_3[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_3[1][i] - current_costmap_ptr_->info.origin.position.y);
                                                    }

                                                for(int i = 0; i < w_h_points[0].size(); i ++){
                                                         kinodynamic_astar_searcher_ptr_2->SetObstacle(w_h_points[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points[1][i] - current_costmap_ptr_->info.origin.position.y);
                                                }



                                                for(int i = 0; i < int(w_h_points_1[0].size()); i ++){
                                                         kinodynamic_astar_searcher_ptr_2->SetNoObstacle(w_h_points_1[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_1[1][i] - current_costmap_ptr_->info.origin.position.y);
                                                     }
                                                w_h_points_1[0].clear();
                                                w_h_points_1[1].clear();
                                                if (kinodynamic_astar_searcher_ptr_2->Search(start_state, goal_state)) {
                                                    auto path = kinodynamic_astar_searcher_ptr_2->GetPath();
                                                    vehicle_plan::TrajectoryPoint pose_stamped;
                                                    self_vehicle.path.clear();
                                                    global_plan::grid_plan g_path = smoothPath(path);
                                                    for (const auto &pose: g_path.poses) {
                                                        pose_stamped.x = pose.pose.position.x+current_costmap_ptr_->info.origin.position.x;
                                                        pose_stamped.y = pose.pose.position.y+current_costmap_ptr_->info.origin.position.y;
                                                        pose_stamped.yaw = pose.pose.position.z;
                                                        self_vehicle.path.emplace_back(pose_stamped);
                                                        //cout << pose_stamped.x << "," << pose_stamped.y << "," << pose_stamped.yaw << endl;

                                                    }
                                                    // 检查路径冲突
                                                    if (checkPathConflict(self_vehicle, other_vehicle1, 0.0) || checkPathConflict(self_vehicle, other_vehicle2, 0.0) || checkPathConflict(self_vehicle, other_vehicle3, 0.0)) {
                                                        std::cout << "other Paths conflict detected and cannot avoid!" << std::endl;
                                                        conflict_flag = true;
                                                        std::fstream g_log;
                                                        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                                                        g_log<< "-->other Paths conflict detected and cannot avoid" <<endl;
                                                            global_plan::grid_plan grid_path;
                                                            grid_path.header.frame_id = "map";
                                                            grid_path.header.stamp = timestamp_;
                                                            grid_path.Plan_Status = 5;
                                                            grid_path_pub_.publish(grid_path);
                                                            g_log.close();
                                                            break;
                                                    } else {
                                                        std::cout << "No path conflict." << std::endl;
                                                        conflict_flag = false;
                                                        PublishPath(path);
                                                    }
                                                    map_1 = *current_costmap_ptr_;
                                                    update_no_OccupancyGrid(map_1,w_h_points_3);

                                                    updateOccupancyGrid(map_1,w_h_points);

                                                    map_pub_.publish(map_1);

                                                }
                                                else
                                                {
                                                    if (pose_f == 0)
                                                    {
                                                        global_plan::grid_plan grid_path;
                                                        grid_path.header.frame_id = "map";
                                                        grid_path.header.stamp = timestamp_;
                                                        grid_path.Plan_Status = 0;
                                                        grid_path_pub_.publish(grid_path);
                                                        std::fstream g_log;
                                                        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                                                        g_log<< "错误:流程错误，规划失败" <<endl;
                                                        g_log.close();
                                                        cout<< "错误:流程错误，规划失败" <<endl;
                                                        map_1 = *current_costmap_ptr_;

                                                        update_no_OccupancyGrid(map_1,w_h_points_3);

                                                        updateOccupancyGrid(map_1,w_h_points);

                                                        //updateOccupancyGrid(map_1,w_h_points_1);
                                                        //updateOccupancyGrid(map_1,w_h_points_2);
                                                        map_pub_.publish(map_1);
                                                    }
                                                    if (pose_f == 1)
                                                    {
                                                        global_plan::grid_plan grid_path;
                                                        grid_path.header.frame_id = "map";
                                                        grid_path.header.stamp = timestamp_;
                                                        grid_path.Plan_Status = 2;
                                                        grid_path_pub_.publish(grid_path);
                                                        std::fstream g_log;
                                                        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                                                        g_log<< "warning:当前起点靠近边界" <<endl;
                                                        g_log.close();
                                                        cout<< "异常：当前起点有碰撞风险，观看三维界面，引导安全员驶离" <<endl;
                                                        map_1 = *current_costmap_ptr_;

                                                        update_no_OccupancyGrid(map_1,w_h_points_3);

                                                        updateOccupancyGrid(map_1,w_h_points);

                                                        //updateOccupancyGrid(map_1,w_h_points_1);
                                                        //updateOccupancyGrid(map_1,w_h_points_2);
                                                        map_pub_.publish(map_1);
                                                    }
                                                    if (pose_f == 2)
                                                    {
                                                        global_plan::grid_plan grid_path;
                                                        grid_path.header.frame_id = "map";
                                                        grid_path.header.stamp = timestamp_;
                                                        grid_path.Plan_Status = 3;
                                                        grid_path_pub_.publish(grid_path);
                                                        std::fstream g_log;
                                                        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                                                        g_log<< "目标点靠近边界" <<endl;
                                                        g_log.close();
                                                        cout<< "异常：目标位姿有碰撞风险，需重新放点" <<endl;
                                                        map_1 = *current_costmap_ptr_;

                                                        update_no_OccupancyGrid(map_1,w_h_points_3);

                                                        updateOccupancyGrid(map_1,w_h_points);

                                                        //updateOccupancyGrid(map_1,w_h_points_1);
                                                        //updateOccupancyGrid(map_1,w_h_points_2);
                                                        map_pub_.publish(map_1);
                                                    }


                                                }

                                            }
                                for(int i = 0; i < w_h_points[0].size(); i ++){
                                         kinodynamic_astar_searcher_ptr_2->SetNoObstacle(w_h_points[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points[1][i] - current_costmap_ptr_->info.origin.position.y);
                                     }
                                for(int i = 0; i < w_h_points_2[0].size(); i ++){
                                         kinodynamic_astar_searcher_ptr_2->SetNoObstacle(w_h_points_2[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_2[1][i] - current_costmap_ptr_->info.origin.position.y);
                                     }
                                w_h_points[0].clear();
                                w_h_points[1].clear();
                                w_h_points_2[0].clear();
                                w_h_points_2[1].clear();
                                w_h_points_3[0].clear();
                                w_h_points_3[1].clear();
                                 kinodynamic_astar_searcher_ptr_2->Reset();


                            }
            for(int i = 0; i < w_h_points[0].size(); i ++){
                     kinodynamic_astar_searcher_ptr_->SetNoObstacle(w_h_points[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points[1][i] - current_costmap_ptr_->info.origin.position.y);
                 }
            for(int i = 0; i < w_h_points_2[0].size(); i ++){
                     kinodynamic_astar_searcher_ptr_->SetNoObstacle(w_h_points_2[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_2[1][i] - current_costmap_ptr_->info.origin.position.y);
                 }
            w_h_points[0].clear();
            w_h_points[1].clear();
            w_h_points_2[0].clear();
            w_h_points_2[1].clear();
            w_h_points_3[0].clear();
            w_h_points_3[1].clear();
             kinodynamic_astar_searcher_ptr_->Reset();

        }
        else
        {
            std::cout << "非装/卸点规划" << std::endl;

            for(int i = 0; i < w_h_points[0].size(); i ++){
                     kinodynamic_astar_searcher_ptr_1->SetObstacle(w_h_points[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points[1][i] - current_costmap_ptr_->info.origin.position.y);
            }

            for(int i = 0; i < w_h_points_3[0].size(); i ++){
                kinodynamic_astar_searcher_ptr_2->SetNoObstacle(w_h_points_3[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_3[1][i] - current_costmap_ptr_->info.origin.position.y);
            }

            for(int i = 0; i < w_h_points_2[0].size(); i ++){
                     kinodynamic_astar_searcher_ptr_1->SetObstacle(w_h_points_2[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_2[1][i] - current_costmap_ptr_->info.origin.position.y);
                 }
            int pose_f = 0;

            if (!kinodynamic_astar_searcher_ptr_1->CheckCollision(current_goal_pose_ptr_->pose.position.x - current_costmap_ptr_->info.origin.position.x, current_goal_pose_ptr_->pose.position.y - current_costmap_ptr_->info.origin.position.y, goal_yaw))
            {
                std::cout << "goal_out" << std::endl;
                pose_f = 2;

            }

            if (!kinodynamic_astar_searcher_ptr_1->CheckCollision(current_init_pose_ptr_->pose.pose.position.x - current_costmap_ptr_->info.origin.position.x, current_init_pose_ptr_->pose.pose.position.y - current_costmap_ptr_->info.origin.position.y, start_yaw))
            {
                pose_f = 1;
                std::cout << "init_out" << std::endl;

            }
            Vec3d intermediate_point = Vec3d(520163- current_costmap_ptr_->info.origin.position.x  , 5474730 - current_costmap_ptr_->info.origin.position.y, -1.67); // 中间目标点，角度为190
            Vec3d reference_point = Vec3d(520130.28100000- current_costmap_ptr_->info.origin.position.x, 5474714.5- current_costmap_ptr_->info.origin.position.y, 0.0); //520130.2810000000,5474714.5000000000,96.1200000000
            Vec3d goal_state_temp = goal_state;
            VectorVec3d path;
            const double DIST_THRESHOLD = 1.0;  // 可根据需要调整阈
            if (Dis(goal_state_temp, reference_point) < DIST_THRESHOLD)
            {
                  goal_state = intermediate_point;
            }
            std:cout<< "DISTANCE" << Dis(goal_state_temp, reference_point) <<std::endl;
            if (kinodynamic_astar_searcher_ptr_1->Search(start_state, goal_state) && kinodynamic_astar_searcher_ptr_1->isPathValid()  ) {
                if (Dis(goal_state_temp, reference_point) < DIST_THRESHOLD)
                {
                    auto path_to_intermediate = kinodynamic_astar_searcher_ptr_1->GetPath();
                    kinodynamic_astar_searcher_ptr_1->Search(goal_state, goal_state_temp);
                    auto path_to_goal = kinodynamic_astar_searcher_ptr_1->GetPath();
                    //auto path;
                    // 拼接路径：先拼接 path_to_intermediate（包括第一个点）
                    path.insert(path.end(), path_to_intermediate.begin(), path_to_intermediate.end());
                    // 然后拼接 path_to_goal（跳过第一个点，即中间目标点）
                    path.insert(path.end(), path_to_goal.begin() + 1, path_to_goal.end());

                }
                else {
                    path = kinodynamic_astar_searcher_ptr_1->GetPath();
                }
                            vehicle_plan::TrajectoryPoint pose_stamped;
                            self_vehicle.path.clear();
                            global_plan::grid_plan g_path = smoothPath(path);
                            for (const auto &pose: g_path.poses) {
                                pose_stamped.x = pose.pose.position.x+current_costmap_ptr_->info.origin.position.x;
                                pose_stamped.y = pose.pose.position.y+current_costmap_ptr_->info.origin.position.y;
                                pose_stamped.yaw = pose.pose.position.z;
                                self_vehicle.path.emplace_back(pose_stamped);
                                //cout << pose_stamped.x << "," << pose_stamped.y << "," << pose_stamped.yaw << endl;

                            }
                            // 检查路径冲突
                            if (checkPathConflict(self_vehicle, other_vehicle1, 0.0) || checkPathConflict(self_vehicle, other_vehicle2, 0.0) || checkPathConflict(self_vehicle, other_vehicle3, 0.0)) {
                                std::cout << "other Paths conflict detected and cannot avoid!" << std::endl;
                                conflict_flag = true;
                                std::fstream g_log;
                                g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                                g_log<< "-->other Paths conflict detected and cannot avoid" <<endl;
                                    global_plan::grid_plan grid_path;
                                    grid_path.header.frame_id = "map";
                                    grid_path.header.stamp = timestamp_;
                                    grid_path.Plan_Status = 5;
                                    grid_path_pub_.publish(grid_path);
                                    g_log.close();
                                    break;
                            } else {
                                std::cout << "No path conflict." << std::endl;
                                conflict_flag = false;
                                PublishPath(path);
                            }
                            map_1 = *current_costmap_ptr_;
                            updateOccupancyGrid(map_1,w_h_points);
                            updateOccupancyGrid(map_1,w_h_points_1);
                            updateOccupancyGrid(map_1,w_h_points_2);
                            map_pub_.publish(map_1);

                        }
                        else
                       {

                            {
                                    std::cout << "前往出口挡墙不合理,非装/卸点规划参数不合理：重规划" << std::endl;
                                    for(int i = 0; i < w_h_points[0].size(); i ++){
                                             kinodynamic_astar_searcher_ptr_2->SetObstacle(w_h_points[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points[1][i] - current_costmap_ptr_->info.origin.position.y);
                                    }
                                                     for(int i = 0; i < w_h_points_3[0].size(); i ++){
                                                        kinodynamic_astar_searcher_ptr_2->SetNoObstacle(w_h_points_3[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_3[1][i] - current_costmap_ptr_->info.origin.position.y);
                                                    }

                                    for(int i = 0; i < w_h_points_2[0].size(); i ++){
                                             kinodynamic_astar_searcher_ptr_2->SetObstacle(w_h_points_2[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_2[1][i] - current_costmap_ptr_->info.origin.position.y);
                                         }
                                    int pose_f = 0;

                                    if (!kinodynamic_astar_searcher_ptr_2->CheckCollision(current_goal_pose_ptr_->pose.position.x - current_costmap_ptr_->info.origin.position.x, current_goal_pose_ptr_->pose.position.y - current_costmap_ptr_->info.origin.position.y, goal_yaw))
                                    {
                                        std::cout << "goal_out" << std::endl;
                                        pose_f = 2;

                                    }

                                    if (!kinodynamic_astar_searcher_ptr_2->CheckCollision(current_init_pose_ptr_->pose.pose.position.x - current_costmap_ptr_->info.origin.position.x, current_init_pose_ptr_->pose.pose.position.y - current_costmap_ptr_->info.origin.position.y, start_yaw))
                                    {
                                        pose_f = 1;
                                        std::cout << "init_out" << std::endl;

                                    }

                                                if ( kinodynamic_astar_searcher_ptr_2->Search(start_state, goal_state) ) {
                                                    if (Dis(goal_state_temp, reference_point) < DIST_THRESHOLD)
                                                    {
                                                        auto path_to_intermediate = kinodynamic_astar_searcher_ptr_2->GetPath();
                                                        kinodynamic_astar_searcher_ptr_2->Search(goal_state, goal_state_temp);
                                                        auto path_to_goal = kinodynamic_astar_searcher_ptr_2->GetPath();
                                                        //auto path;
                                                        // 拼接路径：先拼接 path_to_intermediate（包括第一个点）
                                                        path.insert(path.end(), path_to_intermediate.begin(), path_to_intermediate.end());
                                                        // 然后拼接 path_to_goal（跳过第一个点，即中间目标点）
                                                        path.insert(path.end(), path_to_goal.begin() + 1, path_to_goal.end());

                                                    }
                                                    else {
                                                        path = kinodynamic_astar_searcher_ptr_2->GetPath();
                                                    }
                                                    vehicle_plan::TrajectoryPoint pose_stamped;
                                                    self_vehicle.path.clear();
                                                    global_plan::grid_plan g_path = smoothPath(path);
                                                    for (const auto &pose: g_path.poses) {
                                                        pose_stamped.x = pose.pose.position.x+current_costmap_ptr_->info.origin.position.x;
                                                        pose_stamped.y = pose.pose.position.y+current_costmap_ptr_->info.origin.position.y;
                                                        pose_stamped.yaw = pose.pose.position.z;
                                                        self_vehicle.path.emplace_back(pose_stamped);
                                                        //cout << pose_stamped.x << "," << pose_stamped.y << "," << pose_stamped.yaw << endl;

                                                    }
                                                    // 检查路径冲突
                                                    if (checkPathConflict(self_vehicle, other_vehicle1, 0.0) || checkPathConflict(self_vehicle, other_vehicle2, 0.0) || checkPathConflict(self_vehicle, other_vehicle3, 0.0)) {
                                                        std::cout << "other Paths conflict detected and cannot avoid!" << std::endl;
                                                        conflict_flag = true;
                                                        std::fstream g_log;
                                                        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                                                        g_log<< "-->other Paths conflict detected and cannot avoid" <<endl;
                                                            global_plan::grid_plan grid_path;
                                                            grid_path.header.frame_id = "map";
                                                            grid_path.header.stamp = timestamp_;
                                                            grid_path.Plan_Status = 5;
                                                            grid_path_pub_.publish(grid_path);
                                                            g_log.close();
                                                            break;
                                                    } else {
                                                        std::cout << "No path conflict." << std::endl;
                                                        conflict_flag = false;
                                                        PublishPath(path);
                                                    }
                                                    map_1 = *current_costmap_ptr_;
                                                    updateOccupancyGrid(map_1,w_h_points);
                                                    updateOccupancyGrid(map_1,w_h_points_1);
                                                    updateOccupancyGrid(map_1,w_h_points_2);
                                                    map_pub_.publish(map_1);

                                                }
                                                else
                                                {
                                                    cout<< "clear wall-2" <<endl;
                                                    kinodynamic_astar_searcher_ptr_2->Reset();
                                                    for(int i = 0; i < w_h_points_2[0].size(); i ++){
                                                             kinodynamic_astar_searcher_ptr_2->SetNoObstacle(w_h_points_2[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_2[1][i] - current_costmap_ptr_->info.origin.position.y);
                                                         }

                                                         for(int i = 0; i < w_h_points_3[0].size(); i ++){
                                                            kinodynamic_astar_searcher_ptr_2->SetNoObstacle(w_h_points_3[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_3[1][i] - current_costmap_ptr_->info.origin.position.y);
                                                        }
                                                    for(int i = 0; i < w_h_points[0].size(); i ++){
                                                             kinodynamic_astar_searcher_ptr_2->SetObstacle(w_h_points[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points[1][i] - current_costmap_ptr_->info.origin.position.y);
                                                    }

                                                    for(int i = 0; i < int(w_h_points_1[0].size()); i ++){
                                                             kinodynamic_astar_searcher_ptr_2->SetNoObstacle(w_h_points_1[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_1[1][i] - current_costmap_ptr_->info.origin.position.y);
                                                         }
                                                    w_h_points_1[0].clear();
                                                    w_h_points_1[1].clear();

                                                    if (kinodynamic_astar_searcher_ptr_2->Search(start_state, goal_state)) {
                                                        if (Dis(goal_state_temp, reference_point) < DIST_THRESHOLD)
                                                        {
                                                            auto path_to_intermediate = kinodynamic_astar_searcher_ptr_2->GetPath();
                                                            kinodynamic_astar_searcher_ptr_2->Search(goal_state, goal_state_temp);
                                                            auto path_to_goal = kinodynamic_astar_searcher_ptr_2->GetPath();
                                                            //auto path;
                                                            // 拼接路径：先拼接 path_to_intermediate（包括第一个点）
                                                            path.insert(path.end(), path_to_intermediate.begin(), path_to_intermediate.end());
                                                            // 然后拼接 path_to_goal（跳过第一个点，即中间目标点）
                                                            path.insert(path.end(), path_to_goal.begin() + 1, path_to_goal.end());

                                                        }
                                                        else {
                                                            path = kinodynamic_astar_searcher_ptr_2->GetPath();
                                                        }
                                                        vehicle_plan::TrajectoryPoint pose_stamped;
                                                        self_vehicle.path.clear();
                                                        global_plan::grid_plan g_path = smoothPath(path);
                                                        for (const auto &pose: g_path.poses) {
                                                            pose_stamped.x = pose.pose.position.x+current_costmap_ptr_->info.origin.position.x;
                                                            pose_stamped.y = pose.pose.position.y+current_costmap_ptr_->info.origin.position.y;
                                                            pose_stamped.yaw = pose.pose.position.z;
                                                            self_vehicle.path.emplace_back(pose_stamped);
                                                            //cout << pose_stamped.x << "," << pose_stamped.y << "," << pose_stamped.yaw << endl;

                                                        }
                                                        // 检查路径冲突
                                                        if (checkPathConflict(self_vehicle, other_vehicle1, 0.0) || checkPathConflict(self_vehicle, other_vehicle2, 0.0) || checkPathConflict(self_vehicle, other_vehicle3, 0.0)) {
                                                            std::cout << "other Paths conflict detected and cannot avoid!" << std::endl;
                                                            conflict_flag = true;
                                                            std::fstream g_log;
                                                            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                                                            g_log<< "-->other Paths conflict detected and cannot avoid" <<endl;
                                                                global_plan::grid_plan grid_path;
                                                                grid_path.header.frame_id = "map";
                                                                grid_path.header.stamp = timestamp_;
                                                                grid_path.Plan_Status = 5;
                                                                grid_path_pub_.publish(grid_path);
                                                                g_log.close();
                                                                break;
                                                        } else {
                                                            std::cout << "No path conflict." << std::endl;
                                                            conflict_flag = false;
                                                            PublishPath(path);
                                                        }
                                                        map_1 = *current_costmap_ptr_;
                                                        updateOccupancyGrid(map_1,w_h_points);
                                                        //updateOccupancyGrid(map_1,w_h_points_1);
                                                        //updateOccupancyGrid(map_1,w_h_points_2);
                                                        map_pub_.publish(map_1);

                                                    }
                                                    else
                                                    {
                                                        if (pose_f == 0)
                                                        {
                                                            global_plan::grid_plan grid_path;
                                                            grid_path.header.frame_id = "map";
                                                            grid_path.header.stamp = timestamp_;
                                                            grid_path.Plan_Status = 0;
                                                            grid_path_pub_.publish(grid_path);
                                                            std::fstream g_log;
                                                            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                                                            g_log<< "错误:流程错误，规划失败" <<endl;
                                                            g_log.close();
                                                            cout<< "错误:流程错误，规划失败" <<endl;
                                                        }
                                                        if (pose_f == 1)
                                                        {
                                                            global_plan::grid_plan grid_path;
                                                            grid_path.header.frame_id = "map";
                                                            grid_path.header.stamp = timestamp_;
                                                            grid_path.Plan_Status = 2;
                                                            grid_path_pub_.publish(grid_path);
                                                            std::fstream g_log;
                                                            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                                                            g_log<< "warning:当前起点靠近边界" <<endl;
                                                            g_log.close();
                                                            cout<< "异常：当前起点有碰撞风险，观看三维界面，引导安全员驶离" <<endl;
                                                        }
                                                        if (pose_f == 2)
                                                        {
                                                            global_plan::grid_plan grid_path;
                                                            grid_path.header.frame_id = "map";
                                                            grid_path.header.stamp = timestamp_;
                                                            grid_path.Plan_Status = 3;
                                                            grid_path_pub_.publish(grid_path);
                                                            std::fstream g_log;
                                                            g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                                                            g_log<< "目标点靠近边界" <<endl;
                                                            g_log.close();
                                                            cout<< "异常：目标位姿有碰撞风险，需重新放点" <<endl;
                                                        }


                                                    }

                                                }
                                    for(int i = 0; i < w_h_points[0].size(); i ++){
                                             kinodynamic_astar_searcher_ptr_2->SetNoObstacle(w_h_points[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points[1][i] - current_costmap_ptr_->info.origin.position.y);
                                         }
                                    for(int i = 0; i < w_h_points_2[0].size(); i ++){
                                             kinodynamic_astar_searcher_ptr_2->SetNoObstacle(w_h_points_2[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_2[1][i] - current_costmap_ptr_->info.origin.position.y);
                                         }
                                    w_h_points[0].clear();
                                    w_h_points[1].clear();
                                    w_h_points_2[0].clear();
                                    w_h_points_2[1].clear();
                                     kinodynamic_astar_searcher_ptr_2->Reset();




                            }

                        }
            for(int i = 0; i < w_h_points[0].size(); i ++){
                     kinodynamic_astar_searcher_ptr_1->SetNoObstacle(w_h_points[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points[1][i] - current_costmap_ptr_->info.origin.position.y);
                 }
            for(int i = 0; i < w_h_points_2[0].size(); i ++){
                     kinodynamic_astar_searcher_ptr_1->SetNoObstacle(w_h_points_2[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_2[1][i] - current_costmap_ptr_->info.origin.position.y);
                 }
            w_h_points[0].clear();
            w_h_points[1].clear();
            w_h_points_2[0].clear();
            w_h_points_2[1].clear();
             kinodynamic_astar_searcher_ptr_1->Reset();


        }


    }
}


void HybridAStarFlow::ReadData() {
    costmap_sub_ptr_->ParseData(costmap_deque_);
    init_pose_sub_ptr_->ParseData(init_pose_deque_);
    goal_pose_sub_ptr_->ParseData(goal_pose_deque_);

}

void HybridAStarFlow::InitPoseData() {
    current_init_pose_ptr_ = init_pose_deque_.front();
    init_pose_deque_.pop_front();

    current_goal_pose_ptr_ = goal_pose_deque_.front();
    goal_pose_deque_.pop_front();
}

bool HybridAStarFlow::HasGoalPose() {
    return !goal_pose_deque_.empty();
}

bool HybridAStarFlow::HasStartPose() {
    return !init_pose_deque_.empty();
}


// 将Hybrid A*计算的轨迹结果，按照行驶的正反方向切换，分割为数段，
// 并完善轨迹的静态、动态信息
// bool TrajectoryPartition(
//     const VectorVec3d &result,
//     global_plan::grid_plan &partitioned_result)
// {
//     const auto &x = result.x;
//     const auto &y = result.y;
//     const auto &phi = result.z;
//     if (x.size() != y.size() || x.size() != phi.size())
//     {
//         std::cout << "states sizes are not equal when do trajectory partitioning of "
//                      "Hybrid A Star result";
//         return false;
//     }
//     size_t horizon = x.size();
//     double heading_angle =   phi.front();
//     double tracking_angle = std::atan2(y[1] - y[0], x[1] - x[0]);
//     bool current_gear =
//         std::abs(tracking_angle - heading_angle) <
//         (M_PI_2);
//         partitioned_result.directions[0] = 0;
//     // 此时的result只有路径静态信息，x,y,phi
//     // 将Hybrid A*计算的轨迹结果，按照行驶的正反方向切换，分割为数段
//     //  std::atan2(y_, x_);
//     for (size_t i = 0; i < horizon - 1; ++i)
//     {
//         heading_angle = phi[i];
//         tracking_angle = std::atan2(y[i + 1] - y[i], x[i + 1] - x[i]);
//         //  路径朝向和车身朝向的夹角来判断“前进”还是“倒退”
//         bool gear =
//             std::abs(common::math::NormalizeAngle(tracking_angle - heading_angle)) <
//             (M_PI_2);
//         // 换 gear，这一段轨迹就完成了，重启一段
//         if (gear)
//         {
//         partitioned_result.directions[i] = 0;
//         }
//         else
//         {
//                     partitioned_result.directions[i] = 1;
//         }
//     }
//     return true;
//     }
  double NormalizeAngle(const double angle)
    {
      double a = std::fmod(angle + M_PI, 2.0 * M_PI);
      if (a < 0.0)
      {
        a += (2.0 * M_PI);
      }
      return a - M_PI;
    }



void HybridAStarFlow::PublishPath(const VectorVec3d &path) {
    nav_msgs::Path nav_path;
    global_plan::grid_plan grid_path; 
    global_plan::grid_plan grid_path_1;
        std::fstream g_log;
        g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
    std::vector<std::vector<double>> path_raw(3);
    std::vector<std::vector<double>> path_raw_(3);
    geometry_msgs::PoseStamped pose_stamped;
    nav_msgs::Path nav_path_1;
    geometry_msgs::PoseStamped pose_stamped_1;
    for (const auto &pose: path) {
       // std::cout << "theta:" << pose.z()*57.3 << std::endl;
        pose_stamped.header.frame_id = "map";
        pose_stamped.pose.position.x = pose.x()+current_costmap_ptr_->info.origin.position.x;
        pose_stamped.pose.position.y = pose.y()+current_costmap_ptr_->info.origin.position.y;
        //cout<< pose_stamped.pose.position.x << "," <<  pose_stamped.pose.position.y << endl;
        pose_stamped.pose.position.z = 0.5;
        pose_stamped.pose.orientation = tf::createQuaternionMsgFromYaw(pose.z());
        nav_path.poses.emplace_back(pose_stamped);
        pose_stamped.pose.position.z = pose.z();
        grid_path.poses.emplace_back(pose_stamped);   
        path_raw_[0].push_back(pose.x()+ current_costmap_ptr_->info.origin.position.x );
        path_raw_[1].push_back(pose.y() + current_costmap_ptr_->info.origin.position.y  );
        path_raw_[2].push_back(pose.z());
        //ROS_INFO( "HEADING:%f" , pose.z()*57.3);
    }
    double discrete_steer;
    //smooth
    double tracking_angle_1;
    double tracking_angle_2;
    path_raw[0].clear();
    path_raw[1].clear();
    path_raw[2].clear();
    for(int i = 0; i < (path_raw_[0].size()) - 1; i += 1){
        //ROS_INFO( "HEADING:%f" , path_raw_[2][i-1]);
        //tracking_angle_3 = std::atan2(path_raw_[1][i-1] - path_raw_[1][i-2],path_raw_[0][i-1] - path_raw_[0][i-2]);
        tracking_angle_1 =Mod2Pi( std::atan2(path_raw_[1][i] - path_raw_[1][i-1],path_raw_[0][i] - path_raw_[0][i-1]));
        tracking_angle_2 =Mod2Pi( std::atan2(path_raw_[1][i+1] - path_raw_[1][i],path_raw_[0][i+1] - path_raw_[0][i]));
                path_raw[0].push_back(path_raw_[0][i]);
                path_raw[1].push_back(path_raw_[1][i]);
                path_raw[2].push_back(path_raw_[2][i]);
    if ( (std::abs(Mod2Pi(tracking_angle_2 - tracking_angle_1)) > (M_PI_2)) && path_raw[0].size() <=2 )
    {
        path_raw[0].clear();
        path_raw[1].clear();
        path_raw[2].clear();
        path_raw[0].push_back(path_raw_[0][i]);
        path_raw[1].push_back(path_raw_[1][i]);
        path_raw[2].push_back(path_raw_[2][i]);
    }

    if ( (std::abs(Mod2Pi(tracking_angle_2 - tracking_angle_1)) > (M_PI_2)) && path_raw[0].size() >2 )

    {
        ROS_INFO("SIZE_of_path_raw:%d",path_raw[0].size());

            vector<vector<double>> sp_path_(4);
            if (true)
            {
                std::vector<std::vector<double>> path_raw_4;
                std::vector<std::vector<double>> path_raw_1(3);
                path_raw_4 = findPoints(path_raw, 4.725 ,  grid);
                //ROS_INFO("SIZE_of_path_raw_1:%d",path_raw_1[0].size());
                for (const auto& p : path_raw_4) {
                    //std::cout << "(" << p[0] << ", " << p[1] << ", " << (std::isnan(p[2]) ? "NaN" : std::to_string(p[2])) << ")\n";
                    path_raw_1[0].push_back(p[0]);
                    path_raw_1[1].push_back(p[1]);

                }
            CubicSpline2D my_spline2D(path_raw_1[0],path_raw_1[1]);
            sp_path_ = my_spline2D.calc_path_with_xy_yaw_curv(0.4);
            }
            else {
                            for(int i = 0; i < int((path_raw[0].size()) ); i ++)
                            {
                                sp_path_[0].push_back(path_raw[0][i]);
                                sp_path_[1].push_back(path_raw[1][i]);
                                sp_path_[2].push_back(path_raw[2][i]);
                            }
            }




            if (std::abs(Mod2Pi(tracking_angle_1 - Mod2Pi(path_raw_[2][i]))) < (M_PI_2))
            {
                for(int i = 0; i < sp_path_[0].size(); i ++){
                  pose_stamped_1.header.frame_id = "map";
                  pose_stamped_1.pose.position.x = sp_path_[0][i];
                  pose_stamped_1.pose.position.y = sp_path_[1][i];
                  pose_stamped_1.pose.position.z = 0.5;
                  pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(sp_path_[2][i]);
                  //double discrete_steer;
                  discrete_steer = 57.3*std::atan(Mod2Pi(Mod2Pi(sp_path_[2][i+1]) - Mod2Pi(sp_path_[2][i])) *4.725 / sqrt(pow((sp_path_[1][i+1] - sp_path_[1][i]),2)+pow((sp_path_[0][i+1] - sp_path_[0][i]),2)));
                  if (i == sp_path_[0].size()-1)
                  {
                      discrete_steer = 57.3*std::atan(Mod2Pi(Mod2Pi(sp_path_[2][i]) - Mod2Pi(sp_path_[2][i-1])) *4.725 / sqrt(pow((sp_path_[1][i] - sp_path_[1][i-1]),2)+pow((sp_path_[0][i] - sp_path_[0][i-1]),2)));
                  }

                  nav_path_1.poses.emplace_back(pose_stamped_1);
                  pose_stamped_1.pose.position.z = Mod2Pi(sp_path_[2][i]);
                  grid_path_1.poses.emplace_back(pose_stamped_1);
                  grid_path_1.directions.emplace_back(0);
                  grid_path_1.phi.emplace_back(discrete_steer);
                  //ROS_INFO( "discrete_steer:0,%f,%f,%f , %f " , sp_path_[0][i] , sp_path_[1][i] , pose_stamped_1.pose.position.z*57.3, discrete_steer);
                  //g_log<< fixed << setprecision(8)<<"档位：0"<<"，转角：" << discrete_steer << "，航向:" << pose_stamped_1.pose.position.z*57.3 << "，x:" << sp_path_[0][i] << "，y:" << sp_path_[1][i] << endl;



                }
            }
            else
            {
                for(int i = 0; i < sp_path_[0].size(); i ++){
                  pose_stamped_1.header.frame_id = "map";
                  pose_stamped_1.pose.position.x = sp_path_[0][i];
                  pose_stamped_1.pose.position.y = sp_path_[1][i];
                  pose_stamped_1.pose.position.z = 0.5;
                  if(true)
                  {
                      pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(sp_path_[2][i]+M_PI);
                      //double discrete_steer;
                      discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i+1]+M_PI) - Mod2Pi(sp_path_[2][i]+M_PI)) *4.725 / sqrt(pow((sp_path_[1][i+1] - sp_path_[1][i]),2)+pow((sp_path_[0][i+1] - sp_path_[0][i]),2)));
                      if (i == sp_path_[0].size()-1)
                      {
                          discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i] + M_PI) - Mod2Pi(sp_path_[2][i-1]+ M_PI)) *4.725 / sqrt(pow((sp_path_[1][i] - sp_path_[1][i-1]),2)+pow((sp_path_[0][i] - sp_path_[0][i-1]),2)));
                      }
                      nav_path_1.poses.emplace_back(pose_stamped_1);
                      pose_stamped_1.pose.position.z = Mod2Pi(sp_path_[2][i]+M_PI);
                      grid_path_1.poses.emplace_back(pose_stamped_1);
                      grid_path_1.directions.emplace_back(1);
                      grid_path_1.phi.emplace_back(discrete_steer);
                      //ROS_INFO( "discrete_steer:1,%f,%f,%f , %f " , sp_path_[0][i] , sp_path_[1][i] , pose_stamped_1.pose.position.z*57.3, discrete_steer);
                     // g_log<< fixed << setprecision(8)<<"档位：1"<<"，转角：" << discrete_steer << "，航向:" << pose_stamped_1.pose.position.z*57.3 << "，x:" << sp_path_[0][i] << "，y:" << sp_path_[1][i] << endl;
                  }
                  else {
                      pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(sp_path_[2][i]);
                      //double discrete_steer;
                      discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i+1]) - Mod2Pi(sp_path_[2][i])) *4.725 / sqrt(pow((sp_path_[1][i+1] - sp_path_[1][i]),2)+pow((sp_path_[0][i+1] - sp_path_[0][i]),2)));
                      if (i == sp_path_[0].size()-1)
                      {
                          discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i] ) - Mod2Pi(sp_path_[2][i-1])) *4.725 / sqrt(pow((sp_path_[1][i] - sp_path_[1][i-1]),2)+pow((sp_path_[0][i] - sp_path_[0][i-1]),2)));
                      }
                      nav_path_1.poses.emplace_back(pose_stamped_1);
                      pose_stamped_1.pose.position.z = Mod2Pi(sp_path_[2][i]);
                      grid_path_1.poses.emplace_back(pose_stamped_1);
                      grid_path_1.directions.emplace_back(1);
                      grid_path_1.phi.emplace_back(discrete_steer);
                      //ROS_INFO( "discrete_steer:1,%f,%f,%f , %f " , sp_path_[0][i] , sp_path_[1][i] , pose_stamped_1.pose.position.z*57.3, discrete_steer);
                      //g_log<< fixed << setprecision(8)<<"档位：1"<<"，转角：" << discrete_steer << "，航向:" << pose_stamped_1.pose.position.z*57.3 << "，x:" << sp_path_[0][i] << "，y:" << sp_path_[1][i] << endl;
                  }

                }
            }
        path_raw[0].clear();
        path_raw[1].clear();
        path_raw[2].clear();


            path_raw[0].push_back(path_raw_[0][i]);
            path_raw[1].push_back(path_raw_[1][i]);
            path_raw[2].push_back(path_raw_[2][i]);

        }
    else if ( i == (path_raw_[0].size()) -2 &&  path_raw_[0].size() > 2  )
    {

            path_raw[0].push_back(path_raw_[0][(path_raw_[0].size()) -1]);
            path_raw[1].push_back(path_raw_[1][(path_raw_[0].size()) -1]);
            path_raw[2].push_back(path_raw_[2][(path_raw_[0].size()) -1]);
            ROS_INFO("SIZE_of_path_raw_end:%d",path_raw[0].size());
            vector<vector<double>> sp_path_(4);
            if (true)
            {
                std::vector<std::vector<double>> path_raw_4;
                std::vector<std::vector<double>> path_raw_1(3);
                path_raw_4 = findPoints(path_raw, 4.725 ,  grid);
                //ROS_INFO("SIZE_of_path_raw_1:%d",path_raw_1[0].size());
                for (const auto& p : path_raw_4) {
                    //std::cout << "(" << p[0] << ", " << p[1] << ", " << (std::isnan(p[2]) ? "NaN" : std::to_string(p[2])) << ")\n";
                    path_raw_1[0].push_back(p[0]);
                    path_raw_1[1].push_back(p[1]);

                }
            CubicSpline2D my_spline2D(path_raw_1[0],path_raw_1[1]);
            sp_path_ = my_spline2D.calc_path_with_xy_yaw_curv(0.4);
            }
            else {
                            for(int i = 0; i < int((path_raw[0].size()) ); i ++)
                            {
                                sp_path_[0].push_back(path_raw[0][i]);
                                sp_path_[1].push_back(path_raw[1][i]);
                                sp_path_[2].push_back(path_raw[2][i]);
                            }
            }


        if (std::abs(Mod2Pi(tracking_angle_2 -Mod2Pi( path_raw_[2][i]))) < (M_PI_2) )
        {

            for(int i = 0; i < sp_path_[0].size(); i ++){
              pose_stamped_1.header.frame_id = "map";
              pose_stamped_1.pose.position.x = sp_path_[0][i];
              pose_stamped_1.pose.position.y = sp_path_[1][i];
              pose_stamped_1.pose.position.z = 0.5;
              pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(sp_path_[2][i]);
              discrete_steer = 57.3*std::atan(Mod2Pi(Mod2Pi(sp_path_[2][i+1]) - Mod2Pi(sp_path_[2][i])) *4.725 / sqrt(pow((sp_path_[1][i+1] - sp_path_[1][i]),2)+pow((sp_path_[0][i+1] - sp_path_[0][i]),2)));
              if (i == sp_path_[0].size()-1)
              {
                  discrete_steer = 57.3*std::atan(Mod2Pi(Mod2Pi(sp_path_[2][i]) - Mod2Pi(sp_path_[2][i-1])) *4.725 / sqrt(pow((sp_path_[1][i] - sp_path_[1][i-1]),2)+pow((sp_path_[0][i] - sp_path_[0][i-1]),2)));
              }
              nav_path_1.poses.emplace_back(pose_stamped_1);
              pose_stamped_1.pose.position.z = Mod2Pi(sp_path_[2][i]);
              grid_path_1.poses.emplace_back(pose_stamped_1);
              grid_path_1.directions.emplace_back(0);
              grid_path_1.phi.emplace_back(discrete_steer);
              //ROS_INFO( "discrete_steer:0,%f,%f,%f , %f " , sp_path_[0][i] , sp_path_[1][i] , pose_stamped_1.pose.position.z*57.3, discrete_steer);
              //g_log<< fixed << setprecision(8)<<"档位：0"<<"，转角：" << discrete_steer << "，航向:" << pose_stamped_1.pose.position.z*57.3 << "，x:" << sp_path_[0][i] << "，y:" << sp_path_[1][i] << endl;


            }
        }
        else
        {
            for(int i = 0; i < sp_path_[0].size(); i ++){
              pose_stamped_1.header.frame_id = "map";
              pose_stamped_1.pose.position.x = sp_path_[0][i];
              pose_stamped_1.pose.position.y = sp_path_[1][i];
              pose_stamped_1.pose.position.z = 0.5;
               if(true)
               {
                   pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(sp_path_[2][i]+M_PI);
                   //double discrete_steer;
                   discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i+1]+M_PI) - Mod2Pi(sp_path_[2][i]+M_PI)) *4.725 / sqrt(pow((sp_path_[1][i+1] - sp_path_[1][i]),2)+pow((sp_path_[0][i+1] - sp_path_[0][i]),2)));
                   if (i == sp_path_[0].size()-1)
                   {
                       discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i] + M_PI) - Mod2Pi(sp_path_[2][i-1]+ M_PI)) *4.725 / sqrt(pow((sp_path_[1][i] - sp_path_[1][i-1]),2)+pow((sp_path_[0][i] - sp_path_[0][i-1]),2)));
                   }
                   nav_path_1.poses.emplace_back(pose_stamped_1);
                   pose_stamped_1.pose.position.z = Mod2Pi(sp_path_[2][i]+M_PI);
                   grid_path_1.poses.emplace_back(pose_stamped_1);
                   grid_path_1.directions.emplace_back(1);
                   grid_path_1.phi.emplace_back(discrete_steer);
                   //ROS_INFO( "discrete_steer:1,%f,%f,%f , %f " , sp_path_[0][i] , sp_path_[1][i] , pose_stamped_1.pose.position.z*57.3, discrete_steer);
                   //g_log<< fixed << setprecision(8)<<"档位：1"<<"，转角：" << discrete_steer << "，航向:" << pose_stamped_1.pose.position.z*57.3 << "，x:" << sp_path_[0][i] << "，y:" << sp_path_[1][i] << endl;
               }
               else {
                   pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(sp_path_[2][i]);
                   //double discrete_steer;
                   discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i+1]) - Mod2Pi(sp_path_[2][i])) *4.725 / sqrt(pow((sp_path_[1][i+1] - sp_path_[1][i]),2)+pow((sp_path_[0][i+1] - sp_path_[0][i]),2)));
                   if (i == sp_path_[0].size()-1)
                   {
                       discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i] ) - Mod2Pi(sp_path_[2][i-1])) *4.725 / sqrt(pow((sp_path_[1][i] - sp_path_[1][i-1]),2)+pow((sp_path_[0][i] - sp_path_[0][i-1]),2)));
                   }
                   nav_path_1.poses.emplace_back(pose_stamped_1);
                   pose_stamped_1.pose.position.z = Mod2Pi(sp_path_[2][i]);
                   grid_path_1.poses.emplace_back(pose_stamped_1);
                   grid_path_1.directions.emplace_back(1);
                   grid_path_1.phi.emplace_back(discrete_steer);
                   //ROS_INFO( "discrete_steer:1,%f,%f,%f , %f " , sp_path_[0][i] , sp_path_[1][i] , pose_stamped_1.pose.position.z*57.3, discrete_steer);
                   //g_log<< fixed << setprecision(8)<<"档位：1"<<"，转角：" << discrete_steer << "，航向:" << pose_stamped_1.pose.position.z*57.3 << "，x:" << sp_path_[0][i] << "，y:" << sp_path_[1][i] << endl;
               }




            }
        }
        path_raw[0].clear();
        path_raw[1].clear();
        path_raw[2].clear();
        break;
    }

    }

//soomthed

  nav_path_1.header.frame_id = "map";
  nav_path_1.header.stamp = timestamp_;




      double heading_angle ;
      double heading_angle_1;

   double tracking_angle;
   std::vector<int> index;
    for (int i = 0; i < (end(grid_path.poses) - begin(grid_path.poses) ); ++i)
    {
        tf::Quaternion quat;
        tf::quaternionMsgToTF(grid_path.poses[i].pose.orientation, quat );
        heading_angle =  Mod2Pi(tf::getYaw(quat));
        //ROS_INFO( "heading_angle%f", heading_angle);
        if ( i == grid_path.poses.size() - 1)
        {
            tf::quaternionMsgToTF(grid_path.poses[i-1].pose.orientation, quat );
            heading_angle =  Mod2Pi(tf::getYaw(quat));
            tf::quaternionMsgToTF(grid_path.poses[i].pose.orientation, quat );
            heading_angle_1 =  Mod2Pi(tf::getYaw(quat));
            tracking_angle = Mod2Pi(std::atan2(grid_path.poses[i].pose.position.y - grid_path.poses[i-1].pose.position.y,grid_path.poses[i].pose.position.x - grid_path.poses[i-1].pose.position.x));
        }
        else
        {
            tf::quaternionMsgToTF(grid_path.poses[i+1].pose.orientation, quat );
            heading_angle_1 =  Mod2Pi(tf::getYaw(quat));
            tracking_angle = Mod2Pi(std::atan2(grid_path.poses[i+1].pose.position.y - grid_path.poses[i].pose.position.y,grid_path.poses[i+1].pose.position.x - grid_path.poses[i].pose.position.x));
        }
 
        //  路径朝向和车身朝向的夹角来判断“前进”还是“倒退”
        int gear;
        heading_angle_1 = Mod2Pi(heading_angle_1);
        heading_angle = Mod2Pi(heading_angle);
       
            if (std::abs(Mod2Pi(tracking_angle - heading_angle)) < (M_PI_2) )
            {
        grid_path.directions.emplace_back(0);
        gear = 0;
        discrete_steer = 57.3*std::atan(Mod2Pi(heading_angle_1 - heading_angle) *4.725 / sqrt(pow((grid_path.poses[i+1].pose.position.y - grid_path.poses[i].pose.position.y),2)+pow((grid_path.poses[i+1].pose.position.x - grid_path.poses[i].pose.position.x),2)));
        if ( std::isnan(discrete_steer) )
        {
            discrete_steer = 0;
            index.emplace_back(i);
        }
        g_log<< fixed << setprecision(8)<<"档位：0"<<"，转角：" << discrete_steer << "，航向:" << heading_angle*57.3 << "，x:" << grid_path.poses[i].pose.position.x<< "，y:" << grid_path.poses[i].pose.position.y << endl;

            }
            else
            {
            grid_path.directions.emplace_back(1);
            gear = 1;
            discrete_steer = 57.3*std::atan(-Mod2Pi(heading_angle_1 - heading_angle) *4.725 / sqrt(pow((grid_path.poses[i+1].pose.position.y - grid_path.poses[i].pose.position.y),2)+pow((grid_path.poses[i+1].pose.position.x - grid_path.poses[i].pose.position.x),2)));
            if ( std::isnan(discrete_steer) )
            {
                discrete_steer = 0;
                index.emplace_back(i);

            }
            g_log<< fixed << setprecision(8)<<"档位：1"<<"，转角：" << discrete_steer << "，航向:" << heading_angle*57.3 << "，x:" << grid_path.poses[i].pose.position.x<< "，y:" << grid_path.poses[i].pose.position.y << endl;

            }
            // if (discrete_steer < -15 )
            // {
            //         discrete_steer =-15;
            // }
            //             if (discrete_steer >15 )
            // {
            //         discrete_steer =15;
            // }

        grid_path.phi.emplace_back(discrete_steer);


    }
    std::cout<<"size1: " << grid_path.poses.size() <<std::endl;
    // std::cout<<"size3: " << index.size() <<std::endl;
    // for(int i =0; i < index.size(); i++){
    //     std::cout << "index------" <<index[i]<< std::endl;

    // }
    for(int i = index.size()-1; i >= 0; i--){
        std::cout << "erase------" <<index[i]<< std::endl;
        grid_path.poses.erase(grid_path.poses.begin() + index[i]);
        grid_path.phi.erase(grid_path.phi.begin() + index[i]);
        grid_path.directions.erase(grid_path.directions.begin() + index[i]);
    }
    std::cout<<"size2: " << grid_path.poses.size() <<std::endl;

    //grid_path.phi.emplace_back(0);
    //grid_path.directions.emplace_back(2);
    g_log.close();
    nav_path.header.frame_id = "map";
    nav_path.header.stamp = timestamp_;
    path_pub_1.publish(nav_path);
    path_pub_.publish(nav_path);
    grid_path.header.frame_id = "map";
    grid_path.header.stamp = timestamp_;
    grid_path.Plan_Status = 1;
    //path_pub_.publish(nav_path);
    grid_path_1.header.frame_id = "map";
    grid_path_1.header.stamp = timestamp_;
    grid_path_1.Plan_Status = 1;
    grid_path_pub_.publish(grid_path);
    //sleep(7);
    state_plan = true;
}


void HybridAStarFlow::PublishVehiclePath(const VectorVec3d &path, double width,
                                         double length, unsigned int vehicle_interval = 5u) {
    visualization_msgs::MarkerArray vehicle_array;

    for (unsigned int i = 0; i < path.size(); i += vehicle_interval) {
        visualization_msgs::Marker vehicle;

        if (i == 0) {
            vehicle.action = 3;
        }

        vehicle.header.frame_id = "map";
        vehicle.header.stamp = ros::Time::now();
        vehicle.type = visualization_msgs::Marker::CUBE;
        vehicle.id = static_cast<int>(i / vehicle_interval);
        vehicle.scale.x = width;
        vehicle.scale.y = length;
        vehicle.scale.z = 0.01;
        vehicle.color.a = 0.1;

        vehicle.color.r = 1.0;
        vehicle.color.b = 0.0;
        vehicle.color.g = 0.0;

        vehicle.pose.position.x = path[i].x();
        vehicle.pose.position.y = path[i].y();
        vehicle.pose.position.z = 0.0;

        vehicle.pose.orientation = tf::createQuaternionMsgFromYaw(path[i].z());
        vehicle_array.markers.emplace_back(vehicle);
    }

    vehicle_path_pub_.publish(vehicle_array);
}

void HybridAStarFlow::PublishSearchedTree(const VectorVec4d &searched_tree) {
    visualization_msgs::Marker tree_list;
    tree_list.header.frame_id = "map";
    tree_list.header.stamp = ros::Time::now();
    tree_list.type = visualization_msgs::Marker::LINE_LIST;
    tree_list.action = visualization_msgs::Marker::ADD;
    tree_list.ns = "searched_tree";
    tree_list.scale.x = 0.02;

    tree_list.color.a = 1.0;
    tree_list.color.r = 0;
    tree_list.color.g = 0;
    tree_list.color.b = 0;

    tree_list.pose.orientation.w = 1.0;
    tree_list.pose.orientation.x = 0.0;
    tree_list.pose.orientation.y = 0.0;
    tree_list.pose.orientation.z = 0.0;

    geometry_msgs::Point point;
    for (const auto &i: searched_tree) {
        point.x = i.x();
        point.y = i.y();
        point.z = 0.0;
        tree_list.points.emplace_back(point);

        point.x = i.z();
        point.y = i.w();
        point.z = 0.0;
        tree_list.points.emplace_back(point);
    }

    searched_tree_pub_.publish(tree_list);
}
