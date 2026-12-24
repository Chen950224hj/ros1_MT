#include "hybrid_a_star_simple.h"
#include "timer.h"
#include "trajectory_optimizer.h"
#include "hc_reeds_shepp_state_space.hpp"

#include <algorithm>
#include <iostream>
#include <ros/ros.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

HybridAStarSimple::HybridAStarSimple(double steering_angle, int steering_angle_discrete_num, double segment_length,
                                     int segment_length_discrete_num, double wheel_base, double steering_penalty,
                                     double reversing_penalty, double steering_change_penalty, double shot_distance,
                                     int grid_size_phi)
{
    wheel_base_ = wheel_base;
    segment_length_ = segment_length;
    steering_radian_ = steering_angle * M_PI / 180.0; // angle to radian
    steering_discrete_num_ = steering_angle_discrete_num;
    steering_radian_step_size_ = steering_radian_ / steering_discrete_num_;
    move_step_size_ = segment_length / segment_length_discrete_num;
    segment_length_discrete_num_ = static_cast<int>(segment_length_discrete_num);
    steering_penalty_ = steering_penalty;
    steering_change_penalty_ = steering_change_penalty;
    reversing_penalty_ = reversing_penalty;
    shot_distance_ = shot_distance;

    // CHECK_EQ(static_cast<float>(segment_length_discrete_num_ * move_step_size_), static_cast<float>(segment_length_))
    //     << "The segment length must be divisible by the step size. segment_length: "
    //     << segment_length_ << " | step_size: " << move_step_size_;

    rs_path_ptr_ = std::make_shared<RSPath>(wheel_base_ / std::tan(steering_radian_));
    tie_breaker_ = 1.0 + 1e-3;

    STATE_GRID_SIZE_PHI_ = grid_size_phi;
    ANGULAR_RESOLUTION_ = 360.0 / STATE_GRID_SIZE_PHI_ * M_PI / 180.0;
}

HybridAStarSimple::~HybridAStarSimple()
{
    ReleaseMemory();
}

void HybridAStarSimple::Init(double x_lower, double x_upper, double y_lower, double y_upper,
                             double state_grid_resolution, double map_grid_resolution,
                             double XYbounds_offset_x, double XYbounds_offset_y)
{
    SetVehicleShape(10.65, 4.5, 3.0);
    // SetVehicleShape(9.8, 4.486, 2.795);
    map_x_lower_ = x_lower;
    map_x_upper_ = x_upper;
    map_y_lower_ = y_lower;
    map_y_upper_ = y_upper;
    STATE_GRID_RESOLUTION_ = state_grid_resolution;
    MAP_GRID_RESOLUTION_ = map_grid_resolution;

    // 设置XYbounds偏移量，用于将相对坐标系转换为大地坐标系
    XYbounds_offset_x_ = XYbounds_offset_x;
    XYbounds_offset_y_ = XYbounds_offset_y;

    STATE_GRID_SIZE_X_ = std::floor((map_x_upper_) / STATE_GRID_RESOLUTION_);
    STATE_GRID_SIZE_Y_ = std::floor((map_y_upper_) / STATE_GRID_RESOLUTION_);

    MAP_GRID_SIZE_X_ = std::floor((map_x_upper_) / MAP_GRID_RESOLUTION_);
    MAP_GRID_SIZE_Y_ = std::floor((map_y_upper_) / MAP_GRID_RESOLUTION_);
    std::cout << "MAP_GRID_SIZE_X_:" << MAP_GRID_SIZE_X_ << "MAP_GRID_SIZE_Y_:" << MAP_GRID_SIZE_Y_ << std::endl;

    if (map_data_)
    {
        delete[] map_data_;
        map_data_ = nullptr;
    }

    map_data_ = new uint64_t[MAP_GRID_SIZE_X_ * MAP_GRID_SIZE_Y_]();

    if (state_node_map_)
    {
        for (int i = 0; i < STATE_GRID_SIZE_X_; ++i)
        {

            if (state_node_map_[i] == nullptr)
                continue;

            for (int j = 0; j < STATE_GRID_SIZE_Y_; ++j)
            {
                if (state_node_map_[i][j] == nullptr)
                    continue;

                for (int k = 0; k < STATE_GRID_SIZE_PHI_; ++k)
                {
                    if (state_node_map_[i][j][k] != nullptr)
                    {
                        delete state_node_map_[i][j][k];
                        state_node_map_[i][j][k] = nullptr;
                    }
                }
                delete[] state_node_map_[i][j];
                state_node_map_[i][j] = nullptr;
            }
            delete[] state_node_map_[i];
            state_node_map_[i] = nullptr;
        }

        delete[] state_node_map_;
        state_node_map_ = nullptr;
    }

    state_node_map_ = new StateNode::Ptr **[STATE_GRID_SIZE_X_];
    // ROS_INFO("222");

    for (int i = 0; i < STATE_GRID_SIZE_X_; ++i)
    {
        state_node_map_[i] = new StateNode::Ptr *[STATE_GRID_SIZE_Y_];
        for (int j = 0; j < STATE_GRID_SIZE_Y_; ++j)
        {
            state_node_map_[i][j] = new StateNode::Ptr[STATE_GRID_SIZE_PHI_];
            for (int k = 0; k < STATE_GRID_SIZE_PHI_; ++k)
            {
                state_node_map_[i][j][k] = nullptr;
            }
        }
    }
    // ROS_INFO("111222");
}

inline bool HybridAStarSimple::LineCheck(double x0, double y0, double x1, double y1)
{
    bool steep = (std::abs(y1 - y0) > std::abs(x1 - x0));

    if (steep)
    {
        std::swap(x0, y0);
        std::swap(y1, x1);
    }

    if (x0 > x1)
    {
        std::swap(x0, x1);
        std::swap(y0, y1);
    }

    auto delta_x = x1 - x0;
    auto delta_y = std::abs(y1 - y0);
    auto delta_error = delta_y / delta_x;
    decltype(delta_x) error = 0;
    decltype(delta_x) y_step;
    auto yk = y0;

    if (y0 < y1)
    {
        y_step = 1;
    }
    else
    {
        y_step = -1;
    }

    auto N = static_cast<unsigned int>(x1 - x0);
    for (unsigned int i = 0; i < N; ++i)
    {
        if (steep)
        {
            if (HasObstacle(Vec2i(yk, x0 + i * 1.0)) || BeyondBoundary(Vec2d_Eigen(yk * MAP_GRID_RESOLUTION_,
                                                                                   (x0 + i) * MAP_GRID_RESOLUTION_)))
            {
                return false;
            }
        }
        else
        {
            if (HasObstacle(Vec2i(x0 + i * 1.0, yk)) || BeyondBoundary(Vec2d_Eigen((x0 + i) * MAP_GRID_RESOLUTION_,
                                                                                   yk * MAP_GRID_RESOLUTION_)))
            {
                return false;
            }
        }

        error += delta_error;
        if (error >= 0.5)
        {
            yk += y_step;
            error = error - 1.0;
        }
    }

    return true;
}

bool HybridAStarSimple::CheckCollision(const double &x, const double &y, const double &theta)
{
    Timer timer;
    Mat2d R;
    R << std::cos(theta), -std::sin(theta),
        std::sin(theta), std::cos(theta);

    MatXd transformed_vehicle_shape;
    transformed_vehicle_shape.resize(8, 1);
    for (unsigned int i = 0; i < 4u; ++i)
    {
        transformed_vehicle_shape.block<2, 1>(i * 2, 0) = R * vehicle_shape_.block<2, 1>(i * 2, 0) + Vec2d_Eigen(x, y);
    }

    Vec2i transformed_pt_index_0 = Coordinate2MapGridIndex(
        transformed_vehicle_shape.block<2, 1>(0, 0));
    Vec2i transformed_pt_index_1 = Coordinate2MapGridIndex(
        transformed_vehicle_shape.block<2, 1>(2, 0));

    Vec2i transformed_pt_index_2 = Coordinate2MapGridIndex(
        transformed_vehicle_shape.block<2, 1>(4, 0));

    Vec2i transformed_pt_index_3 = Coordinate2MapGridIndex(
        transformed_vehicle_shape.block<2, 1>(6, 0));

    double y1, y0, x1, x0;

    // pt1 -> pt0
    x0 = static_cast<double>(transformed_pt_index_0.x());
    y0 = static_cast<double>(transformed_pt_index_0.y());
    x1 = static_cast<double>(transformed_pt_index_1.x());
    y1 = static_cast<double>(transformed_pt_index_1.y());

    if (!LineCheck(x1, y1, x0, y0))
    {

        return false;
    }

    // pt2 -> pt1
    x0 = static_cast<double>(transformed_pt_index_1.x());
    y0 = static_cast<double>(transformed_pt_index_1.y());
    x1 = static_cast<double>(transformed_pt_index_2.x());
    y1 = static_cast<double>(transformed_pt_index_2.y());

    if (!LineCheck(x1, y1, x0, y0))
    {
        return false;
    }

    // pt3 -> pt2
    x0 = static_cast<double>(transformed_pt_index_2.x());
    y0 = static_cast<double>(transformed_pt_index_2.y());
    x1 = static_cast<double>(transformed_pt_index_3.x());
    y1 = static_cast<double>(transformed_pt_index_3.y());

    if (!LineCheck(x1, y1, x0, y0))
    {
        return false;
    }

    // pt0 -> pt3
    x0 = static_cast<double>(transformed_pt_index_0.x());
    y0 = static_cast<double>(transformed_pt_index_0.y());
    x1 = static_cast<double>(transformed_pt_index_3.x());
    y1 = static_cast<double>(transformed_pt_index_3.y());

    if (!LineCheck(x0, y0, x1, y1))
    {
        return false;
    }

    // 内部占用检查：只查 4 条边会漏掉"障碍段完全落在车框内部"的情况
    // （如边界多边形拐角伸进车底）。遍历车框包围盒内的所有地图格，
    // 格心落在车框内的格若被占用即判碰撞。格边界处的占用由上面的
    // LineCheck 边查覆盖，两者合起来对"与车框相交的所有格"是完备的。
    {
        // vehicle_shape_ 为 8×1 列向量：角点0=(0,1)行、角点1=(2,3)行、
        // 角点2=(4,5)行、角点3=(6,7)行，每点(x,y)在同一列 col=0。
        const double x_min = vehicle_shape_(0, 0); // 角点0.x = -后悬
        const double x_max = vehicle_shape_(2, 0); // 角点1.x = 前悬
        const double y_min = vehicle_shape_(7, 0); // 角点3.y = -半宽
        const double y_max = vehicle_shape_(1, 0); // 角点0.y = +半宽
        const double c = std::cos(theta);
        const double s = std::sin(theta);

        const int min_x = std::min(std::min(transformed_pt_index_0.x(), transformed_pt_index_1.x()),
                                   std::min(transformed_pt_index_2.x(), transformed_pt_index_3.x()));
        const int max_x = std::max(std::max(transformed_pt_index_0.x(), transformed_pt_index_1.x()),
                                   std::max(transformed_pt_index_2.x(), transformed_pt_index_3.x()));
        const int min_y = std::min(std::min(transformed_pt_index_0.y(), transformed_pt_index_1.y()),
                                   std::min(transformed_pt_index_2.y(), transformed_pt_index_3.y()));
        const int max_y = std::max(std::max(transformed_pt_index_0.y(), transformed_pt_index_1.y()),
                                   std::max(transformed_pt_index_2.y(), transformed_pt_index_3.y()));
        const int gx0 = std::max(min_x, 0);
        const int gx1 = std::min(max_x, MAP_GRID_SIZE_X_ - 1);
        const int gy0 = std::max(min_y, 0);
        const int gy1 = std::min(max_y, MAP_GRID_SIZE_Y_ - 1);

        for (int gx = gx0; gx <= gx1; ++gx)
        {
            for (int gy = gy0; gy <= gy1; ++gy)
            {
                // 格心世界坐标 → 车体系
                const double wx = (gx + 0.5) * MAP_GRID_RESOLUTION_ + map_x_lower_;
                const double wy = (gy + 0.5) * MAP_GRID_RESOLUTION_ + map_y_lower_;
                const double dx = wx - x;
                const double dy = wy - y;
                const double vx = dx * c + dy * s;
                const double vy = -dx * s + dy * c;
                if (vx >= x_min && vx <= x_max && vy >= y_min && vy <= y_max &&
                    HasObstacle(gx, gy))
                {
                    return false;
                }
            }
        }
    }

    check_collision_use_time += timer.End();
    num_check_collision++;

    return true;
}

bool HybridAStarSimple::CheckCollision_1(const double &x, const double &y, const double &theta)
{
    Timer timer;
    Mat2d R;
    R << std::cos(theta), -std::sin(theta),
        std::sin(theta), std::cos(theta);

    MatXd transformed_vehicle_shape;
    transformed_vehicle_shape.resize(8, 1);
    for (unsigned int i = 0; i < 4u; ++i)
    {
        transformed_vehicle_shape.block<2, 1>(i * 2, 0) = R * vehicle_shape_.block<2, 1>(i * 2, 0) + Vec2d_Eigen(x, y);
    }

    Vec2i transformed_pt_index_0 = Coordinate2MapGridIndex(
        transformed_vehicle_shape.block<2, 1>(0, 0));
    Vec2i transformed_pt_index_1 = Coordinate2MapGridIndex(
        transformed_vehicle_shape.block<2, 1>(2, 0));

    Vec2i transformed_pt_index_2 = Coordinate2MapGridIndex(
        transformed_vehicle_shape.block<2, 1>(4, 0));

    Vec2i transformed_pt_index_3 = Coordinate2MapGridIndex(
        transformed_vehicle_shape.block<2, 1>(6, 0));

    double y1, y0, x1, x0;

    // pt1 -> pt0
    x0 = static_cast<double>(transformed_pt_index_0.x());
    y0 = static_cast<double>(transformed_pt_index_0.y());
    x1 = static_cast<double>(transformed_pt_index_1.x());
    y1 = static_cast<double>(transformed_pt_index_1.y());

    if (!LineCheck(x1, y1, x0, y0))
    {
        PublishCollisionEdge(transformed_vehicle_shape.block<2, 1>(0, 0),
                             transformed_vehicle_shape.block<2, 1>(2, 0), 1);
        return false;
    }

    // pt2 -> pt1
    x0 = static_cast<double>(transformed_pt_index_1.x());
    y0 = static_cast<double>(transformed_pt_index_1.y());
    x1 = static_cast<double>(transformed_pt_index_2.x());
    y1 = static_cast<double>(transformed_pt_index_2.y());

    if (!LineCheck(x1, y1, x0, y0))
    {
        PublishCollisionEdge(transformed_vehicle_shape.block<2, 1>(2, 0),
                             transformed_vehicle_shape.block<2, 1>(4, 0), 2);
        return false;
    }

    // pt3 -> pt2
    x0 = static_cast<double>(transformed_pt_index_2.x());
    y0 = static_cast<double>(transformed_pt_index_2.y());
    x1 = static_cast<double>(transformed_pt_index_3.x());
    y1 = static_cast<double>(transformed_pt_index_3.y());

    if (!LineCheck(x1, y1, x0, y0))
    {
        PublishCollisionEdge(transformed_vehicle_shape.block<2, 1>(4, 0),
                             transformed_vehicle_shape.block<2, 1>(6, 0), 3);
        return false;
    }

    // pt0 -> pt3
    x0 = static_cast<double>(transformed_pt_index_0.x());
    y0 = static_cast<double>(transformed_pt_index_0.y());
    x1 = static_cast<double>(transformed_pt_index_3.x());
    y1 = static_cast<double>(transformed_pt_index_3.y());

    if (!LineCheck(x0, y0, x1, y1))
    {
        PublishCollisionEdge(transformed_vehicle_shape.block<2, 1>(6, 0),
                             transformed_vehicle_shape.block<2, 1>(0, 0), 4);
        return false;
    }

    check_collision_use_time += timer.End();
    num_check_collision++;

    return true;
}

void HybridAStarSimple::PublishCollisionEdge(const Vec2d_Eigen &start, const Vec2d_Eigen &end, int edge_id)
{
    static ros::NodeHandle nh;
    static ros::Publisher collision_pub = nh.advertise<visualization_msgs::MarkerArray>("/hybrid_a_star/collision_edges", 10);

    visualization_msgs::MarkerArray marker_array;
    visualization_msgs::Marker marker;

    marker.header.frame_id = "map";
    marker.header.stamp = ros::Time::now();
    marker.ns = "collision_edges";
    marker.id = edge_id;
    marker.type = visualization_msgs::Marker::LINE_LIST;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.2; // 线宽
    marker.color.r = 1.0; // 红色
    marker.color.g = 0.0;
    marker.color.b = 0.0;
    marker.color.a = 1.0;                 // 不透明度
    marker.lifetime = ros::Duration(5.0); // 5秒后消失

    // 打开日志文件
    std::string log_dir = "logs/plan/";
    std::string log_path = log_dir + "global_plan.log";
    std::fstream g_log;
    g_log.open(log_path, std::ios::out | std::ios::app);

    geometry_msgs::Point p_start, p_end;
    p_start.x = start.x() + XYbounds_offset_x_; //+ map_x_lower_ ;//
    p_start.y = start.y() + XYbounds_offset_y_; //+ map_y_lower_ ;//
    p_start.z = 0.0;
    p_end.x = end.x() + XYbounds_offset_x_; // + map_x_lower_ ;//
    p_end.y = end.y() + XYbounds_offset_y_; //+ map_y_lower_ ;//
    p_end.z = 0.0;

    marker.points.push_back(p_start);
    marker.points.push_back(p_end);

    marker_array.markers.push_back(marker);
    collision_pub.publish(marker_array);

    std::string edge_name;
    switch (edge_id)
    {
    case 1:
        edge_name = "front";
        break;
    case 2:
        edge_name = "right";
        break;
    case 3:
        edge_name = "back";
        break;
    case 4:
        edge_name = "left";
        break;
    default:
        edge_name = "unknown";
        break;
    }
    g_log << std::fixed << std::setprecision(8) << "Collision detected on:edge: " << edge_name.c_str() << " from" << start.x() << " ," << start.y() << "to" << end.x() << " ," << end.y() << std::endl;
    ROS_WARN("Collision detected on %s edge: from (%.2f, %.2f) to (%.2f, %.2f)",
             edge_name.c_str(), start.x(), start.y(), end.x(), end.y());
    g_log.close();
}

bool HybridAStarSimple::HasObstacle(const int grid_index_x, const int grid_index_y) const
{
    return (grid_index_x >= 0 && grid_index_x < MAP_GRID_SIZE_X_ && grid_index_y >= 0 && grid_index_y < MAP_GRID_SIZE_Y_ && (map_data_[grid_index_y * MAP_GRID_SIZE_X_ + grid_index_x] == 1));
}

bool HybridAStarSimple::HasObstacle(const Vec2i &grid_index) const
{
    int grid_index_x = grid_index[0];
    int grid_index_y = grid_index[1];

    return (grid_index_x >= 0 && grid_index_x < MAP_GRID_SIZE_X_ && grid_index_y >= 0 && grid_index_y < MAP_GRID_SIZE_Y_ && (map_data_[grid_index_y * MAP_GRID_SIZE_X_ + grid_index_x] == 1));
}

// void HybridAStarSimple::SetObstacle(unsigned int x, unsigned int y) {
//     if (x < 0u || x > static_cast<unsigned int>(MAP_GRID_SIZE_X_)
//         || y < 0u || y > static_cast<unsigned int>(MAP_GRID_SIZE_Y_)) {
//         //std::cout << "ggg" << x <<',' <<y <<std::endl;
//         return;
//     }
//     //std::cout << "fff" << x <<',' <<y <<std::endl;

//     map_data_[x + y * MAP_GRID_SIZE_X_] = 1;
// }

void HybridAStarSimple::SetObstacle(const double pt_x, const double pt_y)
{
    if (pt_x < map_x_lower_ || pt_x > map_x_upper_ ||
        pt_y < map_y_lower_ || pt_y > map_y_upper_)
    {
        return;
    }

    int grid_index_x = static_cast<int>((pt_x - map_x_lower_) / MAP_GRID_RESOLUTION_);
    int grid_index_y = static_cast<int>((pt_y - map_y_lower_) / MAP_GRID_RESOLUTION_);
    // std::cout << "---- " << grid_index_x << "," << grid_index_y << std::endl;
    map_data_[grid_index_x + grid_index_y * MAP_GRID_SIZE_X_] = 1;
}

void HybridAStarSimple::SetNoObstacle(const double pt_x, const double pt_y)
{
    if (pt_x < map_x_lower_ || pt_x > map_x_upper_ ||
        pt_y < map_y_lower_ || pt_y > map_y_upper_)
    {
        return;
    }

    int grid_index_x = static_cast<int>((pt_x - map_x_lower_) / MAP_GRID_RESOLUTION_);
    int grid_index_y = static_cast<int>((pt_y - map_y_lower_) / MAP_GRID_RESOLUTION_);
    // std::cout << "---no- " << grid_index_x << "," << grid_index_y << std::endl;
    map_data_[grid_index_x + grid_index_y * MAP_GRID_SIZE_X_] = 0;
}

void HybridAStarSimple::SetVehicleShape(double length, double width, double rear_axle_dist)
{
    vehicle_shape_.resize(8);
    vehicle_shape_.block<2, 1>(0, 0) = Vec2d_Eigen(-rear_axle_dist, width / 2);
    vehicle_shape_.block<2, 1>(2, 0) = Vec2d_Eigen(length - rear_axle_dist, width / 2);
    vehicle_shape_.block<2, 1>(4, 0) = Vec2d_Eigen(length - rear_axle_dist, -width / 2);
    vehicle_shape_.block<2, 1>(6, 0) = Vec2d_Eigen(-rear_axle_dist, -width / 2);

    const double step_size = move_step_size_;
    const auto N_length = static_cast<unsigned int>(length / step_size);
    const auto N_width = static_cast<unsigned int>(width / step_size);
    vehicle_shape_discrete_.resize(2, (N_length + N_width) * 2u);

    const Vec2d_Eigen edge_0_normalized = (vehicle_shape_.block<2, 1>(2, 0) - vehicle_shape_.block<2, 1>(0, 0)).normalized();
    for (unsigned int i = 0; i < N_length; ++i)
    {
        vehicle_shape_discrete_.block<2, 1>(0, i + N_length) = vehicle_shape_.block<2, 1>(4, 0) - edge_0_normalized * i * step_size;
        vehicle_shape_discrete_.block<2, 1>(0, i) = vehicle_shape_.block<2, 1>(0, 0) + edge_0_normalized * i * step_size;
    }

    const Vec2d_Eigen edge_1_normalized = (vehicle_shape_.block<2, 1>(4, 0) - vehicle_shape_.block<2, 1>(2, 0)).normalized();
    for (unsigned int i = 0; i < N_width; ++i)
    {
        vehicle_shape_discrete_.block<2, 1>(0, (2 * N_length) + i) = vehicle_shape_.block<2, 1>(2, 0) + edge_1_normalized * i * step_size;
        vehicle_shape_discrete_.block<2, 1>(0, (2 * N_length) + i + N_width) = vehicle_shape_.block<2, 1>(6, 0) - edge_1_normalized * i * step_size;
    }
}

__attribute__((unused)) Vec2d_Eigen HybridAStarSimple::CoordinateRounding(const Vec2d_Eigen &pt) const
{
    return MapGridIndex2Coordinate(Coordinate2MapGridIndex(pt));
}

Vec2d_Eigen HybridAStarSimple::MapGridIndex2Coordinate(const Vec2i &grid_index) const
{
    Vec2d_Eigen pt;
    pt.x() = ((double)grid_index[0] + 0.5) * MAP_GRID_RESOLUTION_ + map_x_lower_;
    pt.y() = ((double)grid_index[1] + 0.5) * MAP_GRID_RESOLUTION_ + map_y_lower_;

    return pt;
}

Vec3i HybridAStarSimple::State2Index(const Vec3d &state) const
{
    Vec3i index;

    index[0] = std::min(std::max(int((state[0] - map_x_lower_) / STATE_GRID_RESOLUTION_), 0), STATE_GRID_SIZE_X_ - 1);
    index[1] = std::min(std::max(int((state[1] - map_y_lower_) / STATE_GRID_RESOLUTION_), 0), STATE_GRID_SIZE_Y_ - 1);
    index[2] = std::min(std::max(int((state[2] - (-M_PI)) / ANGULAR_RESOLUTION_), 0), STATE_GRID_SIZE_PHI_ - 1);

    return index;
}

Vec2i HybridAStarSimple::Coordinate2MapGridIndex(const Vec2d_Eigen &pt) const
{
    Vec2i grid_index;

    grid_index[0] = int((pt[0] - map_x_lower_) / MAP_GRID_RESOLUTION_);
    grid_index[1] = int((pt[1] - map_y_lower_) / MAP_GRID_RESOLUTION_);
    return grid_index;
}

void HybridAStarSimple::GetNeighborNodes(const StateNode::Ptr &curr_node_ptr,
                                         std::vector<StateNode::Ptr> &neighbor_nodes)
{
    neighbor_nodes.clear();

    for (int i = -steering_discrete_num_; i <= steering_discrete_num_; ++i)
    {
        VectorVec4d intermediate_state;
        bool has_obstacle = false;

        double x = curr_node_ptr->state_.x();
        double y = curr_node_ptr->state_.y();
        double theta = curr_node_ptr->state_.z();

        double phi = i * steering_radian_step_size_;
        if (phi > 0)
        {
            phi = 1.6 * phi;
        }

        // forward
        for (int j = 1; j <= segment_length_discrete_num_; j++)
        {
            DynamicModel(move_step_size_, phi, x, y, theta);
            intermediate_state.emplace_back(Vec4d(x, y, theta, 1));

            if (!CheckCollision(x, y, theta))
            {
                has_obstacle = true;
                break;
            }
        }

        Vec3i grid_index = State2Index(intermediate_state.back().head(3));
        if (!BeyondBoundary(intermediate_state.back().head(2)) && !has_obstacle)
        {
            auto neighbor_forward_node_ptr = new StateNode(grid_index);
            neighbor_forward_node_ptr->intermediate_states_ = intermediate_state;
            neighbor_forward_node_ptr->state_ = intermediate_state.back().head(3);
            neighbor_forward_node_ptr->steering_grade_ = i;
            neighbor_forward_node_ptr->direction_ = StateNode::FORWARD;
            neighbor_nodes.push_back(neighbor_forward_node_ptr);
        }

        // backward
        if (reverse_enable_ == 0)
            continue;
        has_obstacle = false;
        intermediate_state.clear();
        x = curr_node_ptr->state_.x();
        y = curr_node_ptr->state_.y();
        theta = curr_node_ptr->state_.z();
        for (int j = 1; j <= segment_length_discrete_num_; j++)
        {
            DynamicModel(-move_step_size_, phi, x, y, theta);
            intermediate_state.emplace_back(Vec4d(x, y, theta, 0));

            if (!CheckCollision(x, y, theta))
            {
                has_obstacle = true;
                break;
            }
        }

        if (!BeyondBoundary(intermediate_state.back().head(2)) && !has_obstacle)
        {
            grid_index = State2Index(intermediate_state.back().head(3));
            auto neighbor_backward_node_ptr = new StateNode(grid_index);
            neighbor_backward_node_ptr->intermediate_states_ = intermediate_state;
            neighbor_backward_node_ptr->state_ = intermediate_state.back().head(3);
            neighbor_backward_node_ptr->steering_grade_ = i;
            neighbor_backward_node_ptr->direction_ = StateNode::BACKWARD;
            neighbor_nodes.push_back(neighbor_backward_node_ptr);
        }
    }
}

void HybridAStarSimple::DynamicModel(const double &step_size, const double &phi,
                                     double &x, double &y, double &theta) const
{
    x = x + step_size * std::cos(theta);
    y = y + step_size * std::sin(theta);
    theta = Mod2Pi(theta + step_size / wheel_base_ * std::tan(phi));
}

double HybridAStarSimple::Mod2Pi(const double &x)
{
    double v = fmod(x, 2 * M_PI);

    if (v < -M_PI)
    {
        v += 2.0 * M_PI;
    }
    else if (v > M_PI)
    {
        v -= 2.0 * M_PI;
    }

    return v;
}

bool HybridAStarSimple::BeyondBoundary(const Vec2d_Eigen &pt) const
{
    return pt.x() < map_x_lower_ || pt.x() > map_x_upper_ || pt.y() < map_y_lower_ || pt.y() > map_y_upper_;
}

double HybridAStarSimple::ComputeH(const StateNode::Ptr &current_node_ptr,
                                   const StateNode::Ptr &terminal_node_ptr)
{
    // double h;
    // // L2
    // //    h = (current_node_ptr->state_.head(2) - terminal_node_ptr->state_.head(2)).norm();

    // // L1
    // h = (current_node_ptr->state_.head(2) - terminal_node_ptr->state_.head(2)).lpNorm<1>();

    // if (h < 3.0 * shot_distance_)
    // {
    //     h = rs_path_ptr_->Distance(current_node_ptr->state_.x(), current_node_ptr->state_.y(),
    //                                current_node_ptr->state_.z(),
    //                                terminal_node_ptr->state_.x(), terminal_node_ptr->state_.y(),
    //                                terminal_node_ptr->state_.z());
    // }

    // return h;

    // 增加是否倒车标志
    double h;
    // L2
    //    h = (current_node_ptr->state_.head(2) - terminal_node_ptr->state_.head(2)).norm();

    // L1
    h = (current_node_ptr->state_.head(2) - terminal_node_ptr->state_.head(2)).lpNorm<1>();

    if (h < 3.0 * shot_distance_ && reverse_enable_)
    {
        h = rs_path_ptr_->Distance(current_node_ptr->state_.x(), current_node_ptr->state_.y(),
                                   current_node_ptr->state_.z(),
                                   terminal_node_ptr->state_.x(), terminal_node_ptr->state_.y(),
                                   terminal_node_ptr->state_.z());
    }
    else if (h < 3.0 * shot_distance_ && !reverse_enable_)
    {
        // start
        double q0[] = {current_node_ptr->state_.x(), current_node_ptr->state_.y(), current_node_ptr->state_.z()};
        // goal
        double q1[] = {terminal_node_ptr->state_.x(), terminal_node_ptr->state_.y(), terminal_node_ptr->state_.z()};
        // initialize the path
        DubinsPath::DubinsPath path;
        // calculate the path
        dubins_init(q0, q1, wheel_base_ / steering_radian_, &path);

        float length = dubins_path_length(&path);
        h = length;
    }

    return h;
}

double HybridAStarSimple::ComputeG(const StateNode::Ptr &current_node_ptr,
                                   const StateNode::Ptr &neighbor_node_ptr) const
{
    double g;
    if (neighbor_node_ptr->direction_ == StateNode::FORWARD)
    {
        if (neighbor_node_ptr->steering_grade_ != current_node_ptr->steering_grade_)
        {
            if (neighbor_node_ptr->steering_grade_ == 0)
            {
                g = segment_length_ * steering_change_penalty_;
            }
            else
            {
                g = segment_length_ * steering_change_penalty_ * steering_penalty_;
            }
        }
        else
        {
            if (neighbor_node_ptr->steering_grade_ == 0)
            {
                g = segment_length_;
            }
            else
            {
                g = segment_length_ * steering_penalty_;
            }
        }
    }
    else
    {
        if (neighbor_node_ptr->steering_grade_ != current_node_ptr->steering_grade_)
        {
            if (neighbor_node_ptr->steering_grade_ == 0)
            {
                g = segment_length_ * steering_change_penalty_ * reversing_penalty_;
            }
            else
            {
                g = segment_length_ * steering_change_penalty_ * steering_penalty_ * reversing_penalty_;
            }
        }
        else
        {
            if (neighbor_node_ptr->steering_grade_ == 0)
            {
                g = segment_length_ * reversing_penalty_;
            }
            else
            {
                g = segment_length_ * steering_penalty_ * reversing_penalty_;
            }
        }
    }

    return g;
}

bool HybridAStarSimple::Search(const Vec3d &start_state, const Vec3d &goal_state)
{
    Timer search_used_time;

    double neighbor_time = 0.0, compute_h_time = 0.0, compute_g_time = 0.0;

    const Vec3i start_grid_index = State2Index(start_state);
    const Vec3i goal_grid_index = State2Index(goal_state);

    auto goal_node_ptr = new StateNode(goal_grid_index);
    goal_node_ptr->state_ = goal_state;
    goal_node_ptr->direction_ = StateNode::NO;
    goal_node_ptr->steering_grade_ = 0;

    auto start_node_ptr = new StateNode(start_grid_index);
    start_node_ptr->state_ = start_state;
    start_node_ptr->steering_grade_ = 0;
    start_node_ptr->direction_ = StateNode::NO;
    start_node_ptr->node_status_ = StateNode::IN_OPENSET;
    start_node_ptr->intermediate_states_.emplace_back(Vec4d(start_state(0), start_state(1), start_state(2), 1));
    start_node_ptr->g_cost_ = 0.0;
    start_node_ptr->f_cost_ = ComputeH(start_node_ptr, goal_node_ptr);

    state_node_map_[start_grid_index.x()][start_grid_index.y()][start_grid_index.z()] = start_node_ptr;
    state_node_map_[goal_grid_index.x()][goal_grid_index.y()][goal_grid_index.z()] = goal_node_ptr;

    openset_.clear();
    openset_.insert(std::make_pair(0, start_node_ptr));

    std::vector<StateNode::Ptr> neighbor_nodes_ptr;
    StateNode::Ptr current_node_ptr;
    StateNode::Ptr neighbor_node_ptr;

    int count = 0;
    while (!openset_.empty())
    {
        current_node_ptr = openset_.begin()->second;
        current_node_ptr->node_status_ = StateNode::IN_CLOSESET;
        openset_.erase(openset_.begin());
        // std::cout<< current_node_ptr->steering_grade_<<std::endl;

        if ((current_node_ptr->state_.head(2) - goal_node_ptr->state_.head(2)).norm() <= shot_distance_)
        {
            double rs_length = 0.0;
            // if (AnalyticExpansions(current_node_ptr, goal_node_ptr, rs_length))
            if (AnalyticExpansions_test(current_node_ptr, goal_node_ptr, std::abs(wheel_base_ / std::tan(steering_radian_)), rs_length))
            {
                std::cout << "方法2：length: " << rs_length << std::endl;
                std::cout << "方法2：start_x: " << current_node_ptr->state_.x() << "y: " << current_node_ptr->state_.y() << std::endl;
                std::cout << "方法2：goal_x: " << goal_node_ptr->state_.x() << "y: " << goal_node_ptr->state_.y() << std::endl;

                // std::cout<<"方法1：length: " << rs_length << std::endl;
                // std::cout<<"方法1：start_x: " << current_node_ptr->state_.x() << "y: " << current_node_ptr->state_.y() << std::endl;
                // std::cout<<"方法1：goal_x: " << goal_node_ptr->state_.x() << "y: " << goal_node_ptr->state_.y() << std::endl;

                terminal_node_ptr_ = goal_node_ptr;

                StateNode::Ptr grid_node_ptr = terminal_node_ptr_->parent_node_;
                while (grid_node_ptr != nullptr)
                {
                    grid_node_ptr = grid_node_ptr->parent_node_;
                    path_length_ = path_length_ + segment_length_;
                }
                path_length_ = path_length_ - segment_length_ + rs_length;

                std::cout << "ComputeH use time(ms): " << compute_h_time << std::endl;
                std::cout << "check collision use time(ms): " << check_collision_use_time << std::endl;
                std::cout << "GetNeighborNodes use time(ms): " << neighbor_time << std::endl;
                std::cout << "average time of check collision(ms): "
                          << check_collision_use_time / num_check_collision
                          << std::endl;
                std::cout << "Time in Hybrid A star is: " << search_used_time.End() << "path length: "
                          << path_length_ << std::endl;
                // ROS_INFO("\033[1;32m --> Time in Hybrid A star is %f ms, path length: %f  \033[0m\n",
                //          search_used_time.End(), path_length_);

                check_collision_use_time = 0.0;
                num_check_collision = 0.0;
                return true;
            }
        }

        Timer timer_get_neighbor;
        GetNeighborNodes(current_node_ptr, neighbor_nodes_ptr);
        neighbor_time = neighbor_time + timer_get_neighbor.End();

        for (unsigned int i = 0; i < neighbor_nodes_ptr.size(); ++i)
        {
            neighbor_node_ptr = neighbor_nodes_ptr[i];
            //           std::cout<< neighbor_node_ptr->direction_<<std::endl;
            Timer timer_compute_g;
            const double neighbor_edge_cost = ComputeG(current_node_ptr, neighbor_node_ptr);
            compute_g_time = compute_g_time + timer_get_neighbor.End();

            Timer timer_compute_h;
            const double current_h = ComputeH(current_node_ptr, goal_node_ptr) * tie_breaker_;
            compute_h_time = compute_h_time + timer_compute_h.End();

            const Vec3i &index = neighbor_node_ptr->grid_index_;
            if (state_node_map_[index.x()][index.y()][index.z()] == nullptr)
            {
                neighbor_node_ptr->g_cost_ = current_node_ptr->g_cost_ + neighbor_edge_cost;
                neighbor_node_ptr->parent_node_ = current_node_ptr;
                neighbor_node_ptr->node_status_ = StateNode::IN_OPENSET;
                neighbor_node_ptr->f_cost_ = neighbor_node_ptr->g_cost_ + current_h;
                openset_.insert(std::make_pair(neighbor_node_ptr->f_cost_, neighbor_node_ptr));
                state_node_map_[index.x()][index.y()][index.z()] = neighbor_node_ptr;
                continue;
            }
            else if (state_node_map_[index.x()][index.y()][index.z()]->node_status_ == StateNode::IN_OPENSET)
            {
                double g_cost_temp = current_node_ptr->g_cost_ + neighbor_edge_cost;

                if (state_node_map_[index.x()][index.y()][index.z()]->g_cost_ > g_cost_temp)
                {
                    neighbor_node_ptr->g_cost_ = g_cost_temp;
                    neighbor_node_ptr->f_cost_ = g_cost_temp + current_h;
                    neighbor_node_ptr->parent_node_ = current_node_ptr;
                    neighbor_node_ptr->node_status_ = StateNode::IN_OPENSET;

                    /// TODO: This will cause a memory leak
                    // delete state_node_map_[index.x()][index.y()][index.z()];
                    state_node_map_[index.x()][index.y()][index.z()] = neighbor_node_ptr;
                }
                else
                {
                    delete neighbor_node_ptr;
                }
                continue;
            }
            else if (state_node_map_[index.x()][index.y()][index.z()]->node_status_ == StateNode::IN_CLOSESET)
            {
                delete neighbor_node_ptr;
                continue;
            }
        }

        count++;

        if (count > 3000)
        {
            std::cout << "Exceeded the number of iterations, the search failed" << std::endl;
            // ROS_WARN("Exceeded the number of iterations, the search failed");
            return false;
        }
    }

    return false;
}

VectorVec4d HybridAStarSimple::GetSearchedTree()
{
    VectorVec4d tree;
    Vec4d point_pair;

    visited_node_number_ = 0;
    for (int i = 0; i < STATE_GRID_SIZE_X_; ++i)
    {
        for (int j = 0; j < STATE_GRID_SIZE_Y_; ++j)
        {
            for (int k = 0; k < STATE_GRID_SIZE_PHI_; ++k)
            {
                if (state_node_map_[i][j][k] == nullptr || state_node_map_[i][j][k]->parent_node_ == nullptr)
                {
                    continue;
                }

                const unsigned int number_states = state_node_map_[i][j][k]->intermediate_states_.size() - 1;
                for (unsigned int l = 0; l < number_states; ++l)
                {
                    point_pair.head(2) = state_node_map_[i][j][k]->intermediate_states_[l].head(2);
                    point_pair.tail(2) = state_node_map_[i][j][k]->intermediate_states_[l + 1].head(2);

                    tree.emplace_back(point_pair);
                }

                point_pair.head(2) = state_node_map_[i][j][k]->intermediate_states_[0].head(2);
                point_pair.tail(2) = state_node_map_[i][j][k]->parent_node_->state_.head(2);
                tree.emplace_back(point_pair);
                visited_node_number_++;
            }
        }
    }

    return tree;
}

void HybridAStarSimple::ReleaseMemory()
{
    if (map_data_ != nullptr)
    {
        delete[] map_data_;
        map_data_ = nullptr;
    }
    std::cout << "map_data_.size:" << map_data_ << std::endl;
    if (state_node_map_)
    {
        for (int i = 0; i < STATE_GRID_SIZE_X_; ++i)
        {
            if (state_node_map_[i] == nullptr)
                continue;

            for (int j = 0; j < STATE_GRID_SIZE_Y_; ++j)
            {
                if (state_node_map_[i][j] == nullptr)
                    continue;

                for (int k = 0; k < STATE_GRID_SIZE_PHI_; ++k)
                {
                    if (state_node_map_[i][j][k] != nullptr)
                    {
                        delete state_node_map_[i][j][k];
                        state_node_map_[i][j][k] = nullptr;
                    }
                }

                delete[] state_node_map_[i][j];
                state_node_map_[i][j] = nullptr;
            }

            delete[] state_node_map_[i];
            state_node_map_[i] = nullptr;
        }

        delete[] state_node_map_;
        state_node_map_ = nullptr;
    }

    terminal_node_ptr_ = nullptr;
}

__attribute__((unused)) double HybridAStarSimple::GetPathLength() const
{
    return path_length_;
}

const double WHEELBASE = 5.575;                    // 轴距 (m)
const double MAX_LEFT_TURN = 33.0 * M_PI / 180.0;  // 左转 35 度
const double MAX_RIGHT_TURN = 20.0 * M_PI / 180.0; // 右转 22 度

// 将角度限制在[-π, π]范围内
double normalizeAngle(double angle)
{
    while (angle > M_PI)
        angle -= 2.0 * M_PI;
    while (angle < -M_PI)
        angle += 2.0 * M_PI;
    return angle;
}
// 判断路径是否有效
bool HybridAStarSimple::isPathValid()
{
    // std::cout<< "转角异常：重规划"<<std::endl;
    auto path = GetPath();

    for (size_t i = 0; i < path.size() - 1; ++i)
    {
        // 当前点和下一个点的坐标
        double x_current = path[i](0);   // 使用 (0) 访问 x
        double y_current = path[i](1);   // 使用 (1) 访问 y
        double yaw_current = path[i](2); // 使用 (2) 访问 yaw

        double x_next = path[i + 1](0);   // 使用 (0) 访问 x
        double y_next = path[i + 1](1);   // 使用 (1) 访问 y
        double yaw_next = path[i + 1](2); // 使用 (2) 访问 yaw

        // 计算相邻两点之间的距离
        double dx = x_next - x_current;
        double dy = y_next - y_current;
        double distance = sqrt(dx * dx + dy * dy);

        // 计算航向角差
        double heading_angle_difference = normalizeAngle(yaw_next - yaw_current);

        // 计算离散转向角
        double discrete_steer = std::atan2(WHEELBASE * heading_angle_difference, distance);

        // 检查是否超过转向限制
        if (discrete_steer < -MAX_RIGHT_TURN || discrete_steer > MAX_LEFT_TURN)
        {
            std::cout << "转角数据超限异常" << 57.3 * discrete_steer << std::endl;
            return false; // 超过转向限制
        }
    }

    return true; // 所有转向均在限制以内
}

VectorVec4d HybridAStarSimple::GetPath() const
{
    VectorVec4d path;
    std::vector<int> v;
    std::vector<StateNode::Ptr> temp_nodes;

    StateNode::Ptr state_grid_node_ptr = terminal_node_ptr_;
    while (state_grid_node_ptr != nullptr)
    {
        temp_nodes.emplace_back(state_grid_node_ptr);
        // std::cout << "derection(du): " << state_grid_node_ptr->steering_grade_ << std::endl;

        state_grid_node_ptr = state_grid_node_ptr->parent_node_;
    }

    std::reverse(temp_nodes.begin(), temp_nodes.end());
    for (const auto &node : temp_nodes)
    {
        path.insert(path.end(), node->intermediate_states_.begin(),
                    node->intermediate_states_.end());
        // std::cout << "derection(du): " << node->steering_grade_ << std::endl;

        //         v.insert(path.end(), node->steering_grade_.begin(),
        // node->steering_grade_.end());
    }

    return path;

    // std::reverse(temp_nodes_1.begin(), temp_nodes_1.end());
    // for (const auto &node: temp_nodes_1) {
    //     //path.insert(path.end(), node->intermediate_states_.begin(),
    //                 //node->intermediate_states_.end());
    // }

    return path;
}

void HybridAStarSimple::Reset()
{
    if (state_node_map_)
    {
        for (int i = 0; i < STATE_GRID_SIZE_X_; ++i)
        {
            if (state_node_map_[i] == nullptr)
                continue;

            for (int j = 0; j < STATE_GRID_SIZE_Y_; ++j)
            {
                if (state_node_map_[i][j] == nullptr)
                    continue;

                for (int k = 0; k < STATE_GRID_SIZE_PHI_; ++k)
                {
                    if (state_node_map_[i][j][k] != nullptr)
                    {
                        delete state_node_map_[i][j][k];
                        state_node_map_[i][j][k] = nullptr;
                    }
                }
            }
        }
    }

    path_length_ = 0.0;
    terminal_node_ptr_ = nullptr;
}

bool HybridAStarSimple::AnalyticExpansions(const StateNode::Ptr &current_node_ptr,
                                           const StateNode::Ptr &goal_node_ptr, double &length)
{
    VectorVec4d rs_path_poses = rs_path_ptr_->GetRSPath(current_node_ptr->state_,
                                                        goal_node_ptr->state_,
                                                        move_step_size_, length);

    for (const auto &pose : rs_path_poses)
        if (BeyondBoundary(pose.head(2)) || !CheckCollision(pose.x(), pose.y(), pose.z()))
        {
            return false;
        };

    goal_node_ptr->intermediate_states_ = rs_path_poses;
    goal_node_ptr->parent_node_ = current_node_ptr;

    auto begin = goal_node_ptr->intermediate_states_.begin();
    goal_node_ptr->intermediate_states_.erase(begin);

    return true;
}

bool HybridAStarSimple::AnalyticExpansions_test(const StateNode::Ptr &current_node_ptr,
                                                const StateNode::Ptr &goal_node_ptr, const double radius, double &length)
{
    VectorVec4d shot_path_poses;
    if (reverse_enable_)
    {
        steering::HC_Reeds_Shepp_State_Space state_space_rs(1.0 / radius, 0.025, move_step_size_);
        double x0 = current_node_ptr->state_.x();
        double y0 = current_node_ptr->state_.y();
        double theta0 = current_node_ptr->state_.z();
        double x1 = goal_node_ptr->state_.x();
        double y1 = goal_node_ptr->state_.y();
        double theta1 = goal_node_ptr->state_.z();
        zoomlion_planning::State start(x0, y0, theta0, 0, 0);
        zoomlion_planning::State goal(x1, y1, theta1, 0, 0);
        auto path = state_space_rs.get_path(start, goal, length);
        for (const auto pose : path)
        {
            double d = 1;
            if (pose.d == 1)
                d = 1;
            if (pose.d == -1)
                d = 0;
            Vec4d pose_tmp(pose.x, pose.y, pose.theta, d);
            shot_path_poses.emplace_back(pose_tmp);
        }
    }
    else
    {
        double q0[] = {current_node_ptr->state_.x(), current_node_ptr->state_.y(), current_node_ptr->state_.z()};
        double q1[] = {goal_node_ptr->state_.x(), goal_node_ptr->state_.y(), goal_node_ptr->state_.z()};
        // initialize the path
        DubinsPath::DubinsPath path;
        // calculate the path
        dubins_init(q0, q1, wheel_base_ / steering_radian_, &path);
        float length = dubins_path_length(&path);
        float x = 0.f;
        while (x < length)
        {
            double q[3];
            dubins_path_sample(&path, x, q);
            shot_path_poses.push_back(Vec4d(q[0], q[1], q[2], 1));
            x += move_step_size_;
        }
    }

    for (const auto &pose : shot_path_poses)
        if (BeyondBoundary(pose.head(2)) || !CheckCollision(pose.x(), pose.y(), pose.z()))
        {
            return false;
        };

    goal_node_ptr->intermediate_states_ = shot_path_poses;
    goal_node_ptr->parent_node_ = current_node_ptr;

    auto begin = goal_node_ptr->intermediate_states_.begin();
    goal_node_ptr->intermediate_states_.erase(begin);

    return true;
}

// bool HybridAStarSimple::AnalyticExpansions_test(const StateNode::Ptr &current_node_ptr,
//                                                 const StateNode::Ptr &goal_node_ptr, const double radius, double &length)
// {

//     steering::HC_Reeds_Shepp_State_Space state_space_rs(1.0 / radius, 0.025, move_step_size_);
//     double x0 = current_node_ptr->state_.x();
//     double y0 = current_node_ptr->state_.y();
//     double theta0 = current_node_ptr->state_.z();
//     double x1 = goal_node_ptr->state_.x();
//     double y1 = goal_node_ptr->state_.y();
//     double theta1 = goal_node_ptr->state_.z();
//     zoomlion_planning::State start(x0, y0, theta0, 0, 0);
//     zoomlion_planning::State goal(x1, y1, theta1, 0, 0);
//     auto path = state_space_rs.get_path(start, goal, length);
//     // std::cout << "move_step_size_: " << move_step_size_ << std::endl;
//     // std::cout << "radius: " << radius << std::endl;

//     VectorVec3d rs_path_poses;
//     for (const auto pose : path)
//     {
//         Vec3d pose_tmp(pose.x, pose.y, pose.theta);
//         if (BeyondBoundary(pose_tmp.head(2)) || !CheckCollision(pose_tmp.x(), pose_tmp.y(), pose_tmp.z()))
//         {
//             return false;
//         };
//         // std::cout<<"--x--: " << pose.x << "--y--: " << pose.y << "--thata--" << pose.theta << "--kappa--" << pose.kappa << std::endl;
//         rs_path_poses.emplace_back(pose_tmp);
//     }

//     for (const auto pose : path)
//     {
//         std::cout << "--x--: " << pose.x << "--y--: " << pose.y << "--thata--" << pose.theta << "--kappa--" << pose.kappa << std::endl;
//     }

//     goal_node_ptr->intermediate_states_ = rs_path_poses;
//     goal_node_ptr->parent_node_ = current_node_ptr;

//     auto begin = goal_node_ptr->intermediate_states_.begin();
//     goal_node_ptr->intermediate_states_.erase(begin);

//     return true;
// }
