#include "hybrid_a_star_planner.h"
#include <algorithm>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <cmath>
#include <deque>
#include "Obstacle/obs_math.h"
#include "smooth.h"
#include "dynamicvoronoi.h"
#include "smoother.h"

double calculateDistance(double x1, double y1, double x2, double y2)
{
    return std::sqrt(std::pow(x2 - x1, 2) + std::pow(y2 - y1, 2)); // 欧几里得距离
}

double Mod2Pi(const double &x)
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
HybridAStarPlanner::HybridAStarPlanner(const double steering_angle,
                                       const int steering_angle_discrete_num,
                                       const double segment_length,
                                       const int segment_length_discrete_num,
                                       const double wheel_base,
                                       const double steering_penalty,
                                       const double reversing_penalty,
                                       const double steering_change_penalty,
                                       const double shot_distance)
{

    steering_angle_ = steering_angle;
    steering_angle_discrete_num_ = steering_angle_discrete_num;
    segment_length_ = segment_length;
    segment_length_discrete_num_ = segment_length_discrete_num;
    wheel_base_ = wheel_base;
    steering_penalty_ = steering_penalty;
    reversing_penalty_ = reversing_penalty;
    steering_change_penalty_ = steering_change_penalty;
    shot_distance_ = shot_distance;
    kinodynamic_astar_searcher_ptr_ = std::make_shared<HybridAStarSimple>(
        steering_angle, steering_angle_discrete_num, segment_length, segment_length_discrete_num, wheel_base,
        steering_penalty, reversing_penalty, steering_change_penalty, shot_distance);
    vehicle_length_ = Config_.FLAGS_vehicle_length;
    vehicle_width_ = Config_.FLAGS_vehicle_width;
    rear_to_back_ = Config_.back_edge_to_center;
    rear_to_front_ = Config_.front_edge_to_center;
}

int HybridAStarPlanner::plan(int type,
                             const std::vector<double> &XYbounds,
                             const common::VehiclePose start_pose,
                             const common::VehiclePose end_pose,
                             const std::vector<std::vector<Vec2d>> &obstacles_vertices_vec,
                             VectorVec4d &path,
                             bool allow_wall_overhang)
{
    path.clear();
    if (XYbounds.size() != 4)
    {
        return 1;
    }
    ros::NodeHandle n;
    ros::Publisher path_pub_;
    ros::Publisher obstacles_pub_;
    path_pub_ = n.advertise<nav_msgs::Path>("/xsj/planning/hybridastar/op_traj", 10);
    obstacles_pub_ = n.advertise<visualization_msgs::MarkerArray>("/xsj/planning/hybridastar/obstacles", 10);

    std::vector<LineSegment2d> parking_outline_linesegments;
    double end_theta = Mod2Pi(end_pose.heading * M_PI / 180);
    double start_theta = Mod2Pi(start_pose.heading * M_PI / 180);

    // 平滑对象创建
    auto voronoiPtr = std::make_unique<DVORONOI::DynamicVoronoi>();
    SMOOTHER::Smoother smoother; // 路径平滑实体

    // 打开日志文件
    std::string log_dir = "logs/plan/";
    std::string log_path = log_dir + "global_plan.log";
    std::fstream g_log;
    g_log.open(log_path, std::ios::out | std::ios::app);
    // PPose parking_ppose(end_pose.position_x, end_pose.position_y, end_theta);
    PPose parking_ppose = Math::GeometricMethod::calCenterPoint(end_pose.position_x, end_pose.position_y,
                                                                end_theta, vehicle_length_, rear_to_back_);
    std::cout << "parking_ppose: " << parking_ppose.x << " " << parking_ppose.y << " " << parking_ppose.heading << "\n";
    std::cout << "type: " << type << "\n";
    std::vector<std::vector<LineSegment2d>> obstacles_linesegments_vec;
    if (true)
    {
        std::cout << "vehicle_length: " << vehicle_length_ << " vehicle_width: " << vehicle_width_ << "\n";
        std::vector<Vec2d> ego_parking_outline = Math::GeometricMethod::calVehicleBox(vehicle_length_ + 1.2, vehicle_width_ + 1.2, parking_ppose);
        // std::vector<Vec2d> ego_parking_outline = Math::GeometricMethod::calVehicleBox(parking_ppose,rear_to_back_ + rear_to_back_/vehicle_length_,rear_to_front_ +  rear_to_front_/vehicle_length_, vehicle_width_ +1);
        std::cout << "ego_parking_outline[0]: " << ego_parking_outline[0].x() << " " << ego_parking_outline[0].y() << "\n";
        std::cout << "ego_parking_outline[1]: " << ego_parking_outline[1].x() << " " << ego_parking_outline[1].y() << "\n";
        std::cout << "ego_parking_outline[2]: " << ego_parking_outline[2].x() << " " << ego_parking_outline[2].y() << "\n";
        std::cout << "ego_parking_outline[3]: " << ego_parking_outline[3].x() << " " << ego_parking_outline[3].y() << "\n";
        // LineSegment2d line_segment_L = LineSegment2d(ego_parking_outline[3], ego_parking_outline[0]);//左2]);//左
        // LineSegment2d line_segment_B = LineSegment2d(ego_parking_outline[0], ego_parking_outline[1]);//后
        // LineSegment2d line_segment_R = LineSegment2d(ego_parking_outline[1], ego_parking_outline[2]);//右
        LineSegment2d line_segment_L = LineSegment2d(ego_parking_outline[1], ego_parking_outline[2]); // 左2]);//左
        LineSegment2d line_segment_B = LineSegment2d(ego_parking_outline[2], ego_parking_outline[3]); // 后
        LineSegment2d line_segment_R = LineSegment2d(ego_parking_outline[3], ego_parking_outline[0]); // 右
        if (type == 1)
        {
            // parking_outline_linesegments.emplace_back(line_segment_L);
            // parking_outline_linesegments.emplace_back(line_segment_B);
            // parking_outline_linesegments.emplace_back(line_segment_R);
            // obstacles_linesegments_vec.emplace_back(parking_outline_linesegments);

//             PPose parking_out_ppose = Math::GeometricMethod::calCenterPoint(start_pose.position_x, start_pose.position_y,
//                 start_theta, vehicle_length_, rear_to_back_);
// std::vector<Vec2d> parking_out_outline = Math::GeometricMethod::calVehicleBox(vehicle_length_ + 2.0, vehicle_width_ + 2.0, parking_out_ppose);
// LineSegment2d line_B = LineSegment2d(parking_out_outline[2], parking_out_outline[3]); // 后
// parking_outline_linesegments.emplace_back(line_B);
// obstacles_linesegments_vec.emplace_back(parking_outline_linesegments);

        }
        else
        {
            // PPose parking_out_ppose = Math::GeometricMethod::calCenterPoint(start_pose.position_x, start_pose.position_y,
            //                                                                 start_theta, vehicle_length_, rear_to_back_);
            // std::vector<Vec2d> parking_out_outline = Math::GeometricMethod::calVehicleBox(vehicle_length_ + 2.0, vehicle_width_ + 2.0, parking_out_ppose);
            // LineSegment2d line_B = LineSegment2d(parking_out_outline[2], parking_out_outline[3]); // 后
            // parking_outline_linesegments.emplace_back(line_B);
            // obstacles_linesegments_vec.emplace_back(parking_outline_linesegments);
            // parking_outline_linesegments.emplace_back(line_segment_L);
            //  parking_outline_linesegments.emplace_back(line_segment_B);
            // parking_outline_linesegments.emplace_back(line_segment_R);
            //             obstacles_linesegments_vec.emplace_back(parking_outline_linesegments);
        }
    }
    std::cout << "parking_outline_linesegments: " << parking_outline_linesegments.size() << "\n";

    //    obstacles_linesegments_vec.clear();
    //    obstacles_linesegments_vec.emplace_back(parking_outline_linesegments);
    std::cout << "obstacles_linesegments_vec_1: " << obstacles_linesegments_vec.size() << "\n";
    // 构造障碍物轮廓线段容器
    // std::cout << "len: " << obstacles_vertices_vec.size() << "\n";
    for (const auto &obstacle_vertices : obstacles_vertices_vec)
    {
        size_t vertices_num = obstacle_vertices.size(); // 拿到每个障碍物的边
        std::cout << "num: " << obstacle_vertices.size() << "\n";

        std::vector<LineSegment2d> obstacle_linesegments;
        // 我认为这里有错，少构造了一条线段
        for (size_t i = 0; i < vertices_num - 1; ++i) // 依次对该障碍物的每个边读取
        {
            // std::cout << "x:" << obstacle_vertices[i].x() << "\n";
            // std::cout << "y:" << obstacle_vertices[i].y() << "\n";
            LineSegment2d line_segment = LineSegment2d(obstacle_vertices[i], obstacle_vertices[i + 1]); // 遍历各个顶点得到边，这里应该少了end至start的情况
            obstacle_linesegments.emplace_back(line_segment);
        }
        // 因为我觉得有问题，所以本来补充了一条线段
        // LineSegment2d line_segment = LineSegment2d(obstacle_vertices[0], obstacle_vertices[vertices_num - 1]);
        // obstacle_linesegments.emplace_back(line_segment);
        // std::cout << "----------------------"
        //           << "\n";

        obstacles_linesegments_vec.emplace_back(obstacle_linesegments); // 该障碍物的所有边得到
    }
    // obstacles_linesegments_vec_ = std::move(obstacles_linesegments_vec);
    std::cout << "obstacles_linesegments_vec_2: " << obstacles_linesegments_vec.size() << "\n";
    g_log << "最终边界数目：" << obstacles_linesegments_vec.size() << std::endl;

    // 障碍可视化延后到开口裁剪之后发布（见 SetObstacle 循环后），保证显示与搜索用图一致

    // 初始化init
    const double map_resolution = 0.2;
    double origin_min_x = XYbounds[0];
    double origin_min_y = XYbounds[2];
    double origin_max_x = XYbounds[1];
    double origin_max_y = XYbounds[3];
    double width = XYbounds[1] - XYbounds[0];
    double height = XYbounds[3] - XYbounds[2];
    std::cout << "origin_min_x:" << origin_min_x << "origin_min_y:" << origin_min_y << std::endl;
    // auto kinodynamic_astar_searcher_ptr_ = std::make_shared<HybridAStarSimple>(
    //     steering_angle_, steering_angle_discrete_num_, segment_length_, segment_length_discrete_num_, wheel_base_,
    //     steering_penalty_, reversing_penalty_, steering_change_penalty_, shot_distance_);

    // HybridAStarSimple kinodynamic_astar_searcher_ptr_1(
    //     steering_angle_, steering_angle_discrete_num_, segment_length_, segment_length_discrete_num_, wheel_base_,
    //     steering_penalty_, reversing_penalty_, steering_change_penalty_, shot_distance_);

    kinodynamic_astar_searcher_ptr_->Reset();
    kinodynamic_astar_searcher_ptr_->Init(0.0, width, 0.0, height, 0.2, map_resolution, origin_min_x, origin_min_y);
    // 用config中的实际车辆尺寸覆盖Init里写死的小车尺寸(1.15, 0.8, 0.575)
    kinodynamic_astar_searcher_ptr_->SetVehicleShape(vehicle_length_, vehicle_width_, rear_to_back_);
    // kinodynamic_astar_searcher_ptr_1.Init(0.0, width, 0.0, height, 1.0, map_resolution);

    // 平滑维诺图创建：
    int width_int = static_cast<int>(width / 1);
    int height_int = static_cast<int>(height / 1);

    // 分配 binMap[x][y]：x ∈ [0, width), y ∈ [0, height)
    bool **binMap = new bool *[width_int]; // x 方向
    // std::cout << "binMap = " << binMap << std::endl;
    for (int x = 0; x < width_int; ++x)
    {
        binMap[x] = new bool[height_int]; // y 方向
                                          // std::cout << "binMap[" << x << "] = " << binMap[x] << std::endl;
    }

    // 填充数据：遍历所有 x, y
    for (int x = 0; x < width_int; ++x)
    {
        for (int y = 0; y < height_int; ++y)
        {
            // ROS costmap data 是 row-major: index = y * width + x
            binMap[x][y] = 0; // 或根据你的障碍物阈值判断
        }
    }

    // 障碍物添加
    // 注意：步长必须 ≤ 网格分辨率(0.2m)，否则墙线在 0.2m 网格上是间隔的虚线点，
    // LineCheck 逐格查边会从点间空隙穿过，碰撞检测大量漏检。1.0m 步长曾导致
    // 目标压墙仍搜索成功。若嫌点数多，至少也要把相邻采样点之间光栅化连标。
    auto all_points = DiscretizeLineSegments(obstacles_linesegments_vec, 0.2);
    std::cout << "all_points_size" << all_points.size() << std::endl;

    // 装卸区越墙开口：车实际装卸时轮廓要越过挡墙线，而地图更新只输挡墙线。
    // 维护方式：本次搜索的局部地图上，把"目标/起点车轮廓外扩盒"内的挡墙点跳过
    // （不设障碍），等效于原始边界在该车位处拼接了一块凸出去的新边界；
    // 外扩量：车尾+0.3m、车头+0.3m、左右各+1.0m，不沿航向额外延长。
    // 不修改原始边界文件，每周期随最新挡墙线重建。
    // 触发条件：外扩盒边与挡墙线段真实相交才开口——轮廓不碰墙就完全不动地图。
    // 开关 allow_wall_overhang 由调用侧按 region_id(装卸区)控制。
    struct OverhangBox
    {
        double cx, cy, heading;                  // 外扩盒中心与航向(rad)
        double half_front, half_rear, half_wid;  // 前后半长(含边距)、半宽
    };
    std::vector<OverhangBox> overhang_boxes;
    if (allow_wall_overhang)
    {
        // 边距：车尾 +0.3m、车头 +0.3m、左右各 +1.0m，构成凸出边界盒，不沿航向延长。
        // 锚点：pose 为几何中心（后轴中心 + (L/2 - rear_to_back_) 沿航向），车尾边在
        // 几何中心后方 L/2 处，故 half_rear = L/2 + 0.3 等价于「车尾边 + 0.3m」，
        // 边距锚定在车身边缘，不是后轴中心（后轴中心在车尾边前方 rear_to_back_=2.143m）。
        const double kOverhangRearMargin = 0.3;
        const double kOverhangFrontMargin = 0.3;
        const double kOverhangSideMargin = 1.0;
        const double half_wid = vehicle_width_ / 2.0 + kOverhangSideMargin;
        const double half_front = vehicle_length_ / 2.0 + kOverhangFrontMargin;
        const double half_rear = vehicle_length_ / 2.0 + kOverhangRearMargin;

        // 带边距轮廓的 4 条边
        auto outline_edges = [&](const PPose &pose)
        {
            const double c = std::cos(pose.heading);
            const double s = std::sin(pose.heading);
            const double front = vehicle_length_ / 2.0 + kOverhangFrontMargin;
            const double rear = vehicle_length_ / 2.0 + kOverhangRearMargin;
            Vec2d rear_c(pose.x - rear * c, pose.y - rear * s);
            Vec2d front_c(pose.x + front * c, pose.y + front * s);
            Vec2d left(-s * half_wid, c * half_wid);
            Vec2d right(s * half_wid, -c * half_wid);
            std::vector<LineSegment2d> edges;
            edges.emplace_back(LineSegment2d(rear_c + left, front_c + left));
            edges.emplace_back(LineSegment2d(front_c + right, rear_c + right));
            edges.emplace_back(LineSegment2d(rear_c + left, rear_c + right));
            edges.emplace_back(LineSegment2d(front_c + right, front_c + left));
            return edges;
        };
        // 轮廓边与任一段挡墙线相交 → 该位姿需要开口
        auto outline_touches_wall = [&](const std::vector<LineSegment2d> &edges)
        {
            for (const auto &group : obstacles_linesegments_vec)
            {
                for (const auto &wall_seg : group)
                {
                    for (const auto &edge : edges)
                    {
                        if (edge.HasIntersect(wall_seg))
                        {
                            return true;
                        }
                    }
                }
            }
            return false;
        };
        auto try_add_tunnel = [&](const PPose &pose, const char *who)
        {
            const auto edges = outline_edges(pose);
            if (!outline_touches_wall(edges))
            {
                std::cout << "[wall_overhang] " << who
                          << " outline does not touch wall, no carve" << std::endl;
                return;
            }
            overhang_boxes.push_back({pose.x, pose.y, pose.heading,
                                        half_front, half_rear, half_wid});
            std::cout << "[wall_overhang] " << who
                      << " box added half_front=" << half_front
                      << " half_rear=" << half_rear
                      << " half_wid=" << half_wid << std::endl;
        };
        // 决策语义：parking_info.type==1 泊入(车尾越墙→目标位姿开口)，
        // type==2 泊出(起点越墙→起点开口)。type==3(掉头)不开孔。
        if (type == 1) // 泊入：目标位姿开口
        {
            try_add_tunnel(parking_ppose, "goal");
        }
        if (type == 2) // 泊出：起点可能越墙，在起点开口
        {
            PPose start_out_ppose = Math::GeometricMethod::calCenterPoint(
                start_pose.position_x, start_pose.position_y, start_theta,
                vehicle_length_, rear_to_back_);
            try_add_tunnel(start_out_ppose, "start");
        }
    }
    auto in_overhang_box = [&](const Vec2d &pt)
    {
        for (const auto &box : overhang_boxes)
        {
            const double dx = pt.x() - box.cx;
            const double dy = pt.y() - box.cy;
            const double c = std::cos(box.heading);
            const double s = std::sin(box.heading);
            const double lx = dx * c + dy * s;   // 沿航向(车头为正)
            const double ly = -dx * s + dy * c;  // 横向
            if (lx >= -box.half_rear && lx <= box.half_front &&
                std::abs(ly) <= box.half_wid)
            {
                return true;
            }
        }
        return false;
    };

    std::vector<Vec2d> effective_wall_points; // 搜索实际标入地图的障碍点（供可视化）
    for (const auto point : all_points)
    {
        if (in_overhang_box(point))
        {
            continue; // 外扩盒内的挡墙点不设障碍（map_data 与 binMap 保持一致的开口）
        }
        effective_wall_points.emplace_back(point);
        kinodynamic_astar_searcher_ptr_->SetObstacle(point.x() - origin_min_x, point.y() - origin_min_y);
        //         kinodynamic_astar_searcher_ptr_1.SetObstacle(point.x() - origin_min_x, point.y() - origin_min_y);
        // geometry_msgs::Point p_start;
        // p_start.x = point.x();
        // p_start.y = point.y();
        // marker.points.push_back(p_start);

        // 平滑维诺图的障碍物设置
        double map_x = point.x() - origin_min_x;
        double map_y = point.y() - origin_min_y;
        int map_x_int = map_x / 1;
        int map_y_int = map_y / 1;
        if (map_x_int >= 0 && map_x_int < width_int && map_y_int >= 0 && map_y_int < height_int)
        {
            binMap[map_x_int][map_y_int] = 1;
        }
    }

    // 凸出边界闭合：把外扩盒在挡墙外侧（可行驶区多边形之外）的轮廓段标为障碍，
    // 使搜索边界 = 原始挡墙 + 拼接的凸出轮廓，开口由盒外侧轮廓闭合，
    // 防止路径从开口穿出后绕到凸出区之外。盒内侧（可行驶区内）不标，车辆从内侧驶入。
    auto point_in_any_polygon = [&](const Vec2d &pt)
    {
        for (const auto &poly : obstacles_vertices_vec)
        {
            if (poly.size() < 3)
            {
                continue;
            }
            bool inside = false;
            for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++)
            {
                const double xi = poly[i].x(), yi = poly[i].y();
                const double xj = poly[j].x(), yj = poly[j].y();
                if (((yi > pt.y()) != (yj > pt.y())) &&
                    (pt.x() < (xj - xi) * (pt.y() - yi) / (yj - yi) + xi))
                {
                    inside = !inside;
                }
            }
            if (inside)
            {
                return true;
            }
        }
        return false;
    };
    if (!effective_wall_points.empty())
    {
        effective_wall_points.emplace_back(Vec2d(1e9, 1e9)); // 可视化分组哨兵
    }
    for (const auto &box : overhang_boxes)
    {
        const double c = std::cos(box.heading);
        const double s = std::sin(box.heading);
        Vec2d f(box.cx + box.half_front * c, box.cy + box.half_front * s);
        Vec2d r(box.cx - box.half_rear * c, box.cy - box.half_rear * s);
        Vec2d lat(-s * box.half_wid, c * box.half_wid);
        const Vec2d corners[4] = {r - lat, f - lat, f + lat, r + lat};
        for (int k = 0; k < 4; ++k)
        {
            const Vec2d &a = corners[k];
            const Vec2d &b = corners[(k + 1) % 4];
            const double len = std::hypot(b.x() - a.x(), b.y() - a.y());
            const int n = std::max(2, static_cast<int>(len / 0.2) + 1);
            for (int i = 0; i <= n; ++i)
            {
                const Vec2d p = a + (b - a) * (static_cast<double>(i) / n);
                if (point_in_any_polygon(p))
                {
                    continue; // 盒内侧：不标障碍，供车辆驶入
                }
                const double px = p.x() - origin_min_x;
                const double py = p.y() - origin_min_y;
                if (px < 0.0 || px > width || py < 0.0 || py > height)
                {
                    continue; // 超出本次规划边界
                }
                kinodynamic_astar_searcher_ptr_->SetObstacle(px, py);
                const int map_x_int = static_cast<int>(px / 1);
                const int map_y_int = static_cast<int>(py / 1);
                if (map_x_int >= 0 && map_x_int < width_int &&
                    map_y_int >= 0 && map_y_int < height_int)
                {
                    binMap[map_x_int][map_y_int] = 1;
                }
                effective_wall_points.emplace_back(p);
            }
        }
    }

    // 障碍可视化（与搜索/碰撞检测用图完全一致）：
    // 1) 加粗红线 = 算法实际使用的有效边界（含凸出闭合段，开口由盒外侧轮廓闭合）；
    // 2) 橙色虚线 = 被开口掉的原始边界段（沿原始墙线走向画虚线，标出凸出口子）；
    // 3) 黄色虚线框 = 目标车位（真实车轮廓）。
    visualization_msgs::MarkerArray marker_array;

    auto add_dashed_line = [](visualization_msgs::Marker &m, const Vec2d &a, const Vec2d &b)
    {
        const double dx = b.x() - a.x();
        const double dy = b.y() - a.y();
        const double total = std::hypot(dx, dy);
        if (total < 1e-9)
        {
            return;
        }
        constexpr double kDash = 0.6; // 实线段长
        constexpr double kGap = 0.4;  // 间隙
        double t = 0.0;
        while (t < total)
        {
            const double t1 = std::min(t + kDash, total);
            geometry_msgs::Point p1, p2;
            p1.x = a.x() + dx * (t / total);
            p1.y = a.y() + dy * (t / total);
            p2.x = a.x() + dx * (t1 / total);
            p2.y = a.y() + dy * (t1 / total);
            m.points.push_back(p1);
            m.points.push_back(p2);
            t = t1 + kGap;
        }
    };

    {
        visualization_msgs::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = ros::Time::now();
        marker.ns = "hybrid_a_star_obstacles";
        marker.type = visualization_msgs::Marker::LINE_LIST;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.5; // 加粗：算法搜索实际使用的边界
        marker.color.r = 1.0; // 红色
        marker.color.a = 1.0; // 不透明度
        marker.id = 0;
        marker.lifetime = ros::Duration(); // 永久显示

        auto add_line = [&marker](const Vec2d &a, const Vec2d &b)
        {
            geometry_msgs::Point p1, p2;
            p1.x = a.x();
            p1.y = a.y();
            p2.x = b.x();
            p2.y = b.y();
            marker.points.push_back(p1);
            marker.points.push_back(p2);
        };
        // effective_wall_points 与 SetObstacle 是同一份数据；相邻点间距 >1.5m 视为
        // 开口断开或分组边界，不连线，开口处自然出现缺口。
        for (size_t i = 1; i < effective_wall_points.size(); ++i)
        {
            const double d = std::hypot(
                effective_wall_points[i].x() - effective_wall_points[i - 1].x(),
                effective_wall_points[i].y() - effective_wall_points[i - 1].y());
            if (d <= 1.5)
            {
                add_line(effective_wall_points[i - 1], effective_wall_points[i]);
            }
        }
        marker_array.markers.push_back(marker);
    }

    // 被开口的原始边界段：橙色虚线（只画外扩盒覆盖到的原始墙线段）
    {
        visualization_msgs::Marker carved_marker;
        carved_marker.header.frame_id = "map";
        carved_marker.header.stamp = ros::Time::now();
        carved_marker.ns = "hybrid_a_star_carved_wall";
        carved_marker.type = visualization_msgs::Marker::LINE_LIST;
        carved_marker.action = visualization_msgs::Marker::ADD;
        carved_marker.pose.orientation.w = 1.0;
        carved_marker.scale.x = 0.3;
        carved_marker.color.r = 1.0;
        carved_marker.color.g = 0.5; // 橙色
        carved_marker.color.a = 1.0;
        carved_marker.id = 0;
        carved_marker.lifetime = ros::Duration();
        for (const auto &obstacle_segments : obstacles_linesegments_vec)
        {
            for (const auto &segment : obstacle_segments)
            {
                const double len = segment.length();
                const int n = std::max(2, static_cast<int>(len / 0.25) + 1);
                bool in_carve = false;
                Vec2d run_start;
                for (int i = 0; i <= n; ++i)
                {
                    const Vec2d p = segment.start() +
                                    (segment.end() - segment.start()) *
                                        (static_cast<double>(i) / n);
                    const bool carved = in_overhang_box(p);
                    if (carved && !in_carve)
                    {
                        in_carve = true;
                        run_start = p;
                    }
                    else if (!carved && in_carve)
                    {
                        add_dashed_line(carved_marker, run_start, p);
                        in_carve = false;
                    }
                }
                if (in_carve)
                {
                    add_dashed_line(carved_marker, run_start, segment.end());
                }
            }
        }
        if (!carved_marker.points.empty())
        {
            marker_array.markers.push_back(carved_marker);
        }
    }

    // 目标位姿车轮廓（虚线框）：显示"车未来停在这里"，用于排查上层下发车位
    // 是否越过边界（虚线框与红色墙线相交即越界）。所有泊车搜索统一在
    // obstacles_pub_ 中发布，不增加新话题。按真实车长宽画（不含开口边距）。
    {
        visualization_msgs::Marker goal_box_marker;
        goal_box_marker.header.frame_id = "map";
        goal_box_marker.header.stamp = ros::Time::now();
        goal_box_marker.ns = "hybrid_a_star_goal_box";
        goal_box_marker.type = visualization_msgs::Marker::LINE_LIST;
        goal_box_marker.action = visualization_msgs::Marker::ADD;
        goal_box_marker.pose.orientation.w = 1.0;
        goal_box_marker.scale.x = 0.25; // 线宽（黄色目标车位虚线框）
        goal_box_marker.color.r = 1.0;
        goal_box_marker.color.g = 1.0; // 黄色
        goal_box_marker.color.a = 1.0;
        goal_box_marker.id = 0;
        goal_box_marker.lifetime = ros::Duration();

        const double c = std::cos(parking_ppose.heading);
        const double s = std::sin(parking_ppose.heading);
        const double half_l = vehicle_length_ / 2.0;
        const double half_w = vehicle_width_ / 2.0;
        Vec2d f(parking_ppose.x + half_l * c, parking_ppose.y + half_l * s);
        Vec2d r(parking_ppose.x - half_l * c, parking_ppose.y - half_l * s);
        Vec2d lat(-s * half_w, c * half_w);
        const Vec2d rl = r - lat, fl = f - lat, fr = f + lat, rr = r + lat;
        add_dashed_line(goal_box_marker, rl, fl);
        add_dashed_line(goal_box_marker, fl, fr);
        add_dashed_line(goal_box_marker, fr, rr);
        add_dashed_line(goal_box_marker, rr, rl);
        marker_array.markers.push_back(goal_box_marker);
    }

    obstacles_pub_.publish(marker_array);

    // 初始化维诺图
    voronoiPtr->initializeMap(width_int, height_int, 1,
                              binMap); // 注意这里传入到DynamicVoronoi里并进行保存，所以没有delete
    voronoiPtr->update();
    /// maximum possible curvature of the non-holonomic vehicle
    float kappaMax = 1.f / (wheel_base_ * 57.3 / steering_angle_ * 1.1);
    /// maximum distance to obstacles that is penalized
    float obsDMax = 0 * 0.5 + 0.5; // = Constants::minRoadWidth;
    /// maximum distance for obstacles to influence the voronoi field
    float vorObsDMax = 0 * 0.5 + 0.5; // = Constants::minRoadWidth;
    smoother.setVoronoi(std::move(voronoiPtr));
    smoother.init(kappaMax, obsDMax, vorObsDMax);
    // marker_array.markers.push_back(marker);
    // obstacles_pub_.publish(marker_array);

    Vec3d start_state = Vec3d(start_pose.position_x - origin_min_x,
                              start_pose.position_y - origin_min_y, start_theta);
    Vec3d goal_state = Vec3d(end_pose.position_x - origin_min_x,
                             end_pose.position_y - origin_min_y, end_theta);
    std::cout << "start_x: " << start_state.x() << ", y: " << start_state.y() << ", theta: "
              << start_theta << std::endl;
    std::cout << "end_x: " << goal_state.x() << ", y: " << goal_state.y() << ", theta: "
              << end_theta << std::endl;
    // 起点/终点检测
    if (!kinodynamic_astar_searcher_ptr_->CheckCollision(goal_state.x(), goal_state.y(), end_theta))
    // if (!kinodynamic_astar_searcher_ptr_1.CheckCollision(goal_state.x(), goal_state.y(), end_theta))
    {
        std::cout << "goal_out" << std::endl;
        g_log << "goal_out" << std::endl;
        sleep(2);
        // g_log << std::fixed << std::setprecision(8) << "Collision detected on:edge: " << edge_name.c_str() << " from" << start.x() << " ," << start.y() << "to" << end.x() << " ," << end.y() << std::endl;
        for (const auto point : all_points)
        {
            kinodynamic_astar_searcher_ptr_->SetNoObstacle(point.x() - origin_min_x, point.y() - origin_min_y);
        }
        return 3;
    }

    if (!kinodynamic_astar_searcher_ptr_->CheckCollision(start_state.x(), start_state.y(), start_theta))
    // if (!kinodynamic_astar_searcher_ptr_1.CheckCollision(start_state.x(), start_state.y(), start_theta))
    {
        std::cout << "init_out" << std::endl;
        g_log << "init_out" << std::endl;
        sleep(2);

        // g_log << std::fixed << std::setprecision(8) << "Collision detected on:edge: " << kinodynamic_astar_searcher_ptr_.c_str() << " from" << start.x() << " ," << start.y() << "to" << end.x() << " ," << end.y() << std::endl;
        for (const auto point : all_points)
        {
            kinodynamic_astar_searcher_ptr_->SetNoObstacle(point.x() - origin_min_x, point.y() - origin_min_y);
        }
        return 2;
    }

    // 调用A*搜索路径
    bool search_flag = false;
    // type = 3;
    if (type == 1 || type == 3)
    {
        std::cout << "-----------------------------------RS" << std::endl;
        kinodynamic_astar_searcher_ptr_->set_reverse_enable(true);
        if (
            kinodynamic_astar_searcher_ptr_->Search(start_state, goal_state))
        {
            search_flag = true;
        }
    }
    else
    {
        kinodynamic_astar_searcher_ptr_->set_reverse_enable(false);
        std::cout << "----------------------------------------dubins" << std::endl;
        if (kinodynamic_astar_searcher_ptr_->Search(start_state, goal_state))
        {
            search_flag = true;
        }
        else
        {
            kinodynamic_astar_searcher_ptr_->set_reverse_enable(true);
            search_flag = kinodynamic_astar_searcher_ptr_->Search(start_state, goal_state);
            std::cout << "---------------------------------------RS" << std::endl;
        }
    }
    // if (kinodynamic_astar_searcher_ptr_->Search(start_state, goal_state))
    if (search_flag)
    {
        path = kinodynamic_astar_searcher_ptr_->GetPath();
        // path = kinodynamic_astar_searcher_ptr_1.GetPath();

        // // 平滑
        SmoothMethod::Smoother path_smoother;
        VectorVec4d path_seg;
        VectorVec4d smoother_path;
        double cur_d = path.front().w();
        bool is_forward = true;
        for (auto pose : path)
        {
            if (cur_d != pose.w())
            {
                if (cur_d == 0)
                {
                    is_forward = false;
                }
                else
                {
                    is_forward = true;
                }
                auto smoother_tmp = path_smoother.smoothPath(path_seg, is_forward);
                // 维诺图平滑
                // smoother.tracePath(path_seg);
                // smoother.smoothPath(is_forward);
                // auto smoother_tmp = smoother.getPath();
                // std::cout << "==========smooth path size: " << smoother_tmp.size() << std::endl;

                smoother_path.insert(smoother_path.end(), smoother_tmp.begin(), smoother_tmp.end());
                path_seg.clear();
                cur_d = pose.w();
            }
            path_seg.emplace_back(pose);
        }
        // 添加最后一段
        if (cur_d == 0)
        {
            is_forward = false;
        }
        else
        {
            is_forward = true;
        }
        auto smoother_tmp = path_smoother.smoothPath(path_seg, is_forward);

        // 维诺图平滑
        // smoother.tracePath(path_seg);
        // smoother.smoothPath(is_forward);
        // auto smoother_tmp = smoother.getPath();
        // std::cout << "==========smooth path size: " << smoother_tmp.size() << std::endl;

        smoother_path.insert(smoother_path.end(), smoother_tmp.begin(), smoother_tmp.end());
        path_seg.clear();
        // path = smoother_path;

        kinodynamic_astar_searcher_ptr_->Reset();

        nav_msgs::Path nav_path;
        geometry_msgs::PoseStamped pose_stamped;
        for (const auto &pose : path)
        {
            pose_stamped.header.frame_id = "map";
            pose_stamped.pose.position.x = pose.x() + origin_min_x;
            pose_stamped.pose.position.y = pose.y() + origin_min_y;
            // cout<< pose_stamped.pose.position.x << "," <<  pose_stamped.pose.position.y << endl;
            pose_stamped.pose.position.z = 0.5;
            pose_stamped.pose.orientation = tf::createQuaternionMsgFromYaw(pose.z());
            nav_path.poses.emplace_back(pose_stamped);
            // --- 世界坐标系 ---
            // common_pt.x.emplace_back(pose_stamped.pose.position.x);
            // common_pt.y.emplace_back(pose_stamped.pose.position.y);
            // common_pt.z.emplace_back(pose_stamped.pose.position.z);

            // common_pt.yaw.emplace_back(common_pt.yaw);
        }
        nav_path.header.frame_id = "map";
        // nav_path.header.stamp = ros::time::now();
        path_pub_.publish(nav_path);
        for (const auto point : all_points)
        {
            kinodynamic_astar_searcher_ptr_->SetNoObstacle(point.x() - origin_min_x, point.y() - origin_min_y);
        }
        return 0;
    }
    for (const auto point : all_points)
    {
        kinodynamic_astar_searcher_ptr_->SetNoObstacle(point.x() - origin_min_x, point.y() - origin_min_y);
    }
    return 1;
    g_log.close();
}

std::vector<Vec2d> HybridAStarPlanner::DiscretizeLineSegments(
    const std::vector<std::vector<LineSegment2d>> &obstacles_linesegments_vec,
    double step_distance)
{
    std::vector<Vec2d> all_discrete_points;

    // 遍历每一组线段
    for (const auto &line_segment_group : obstacles_linesegments_vec)
    {
        for (const LineSegment2d &segment : line_segment_group)
        {
            Vec2d start = segment.start();
            Vec2d end = segment.end();
            double length = segment.length();

            // 如果线段太短，直接添加起点即可
            if (length < 1e-6)
            {
                all_discrete_points.emplace_back(start);
                continue;
            }

            // 单位方向向量
            Vec2d dir = (end - start);
            dir.Normalize();
            Vec2d direction(dir.x(), dir.y());

            // 计算需要插入多少个点（包括起点，不包括终点）
            int num_steps = static_cast<int>(std::floor(length / step_distance));
            // std::cout << "num_steps:" << num_steps << std::endl;
            // 添加起点
            all_discrete_points.emplace_back(start);

            // 添加中间等距点
            for (int i = 1; i <= num_steps; ++i)
            {
                double t = i * step_distance;
                Vec2d point = start + direction * t;
                all_discrete_points.emplace_back(point);
            }

            // 可选：如果最后一个点离终点还有一定距离，则补上终点
            double last_t = num_steps * step_distance;
            if (length - last_t > 1e-6)
            { // 防止重复添加
                all_discrete_points.emplace_back(end);
            }
        }
    }

    return all_discrete_points;
}

double NormalizeAngle(const double angle)
{
    double a = std::fmod(angle + M_PI, 2.0 * M_PI);
    if (a < 0.0)
    {
        a += (2.0 * M_PI);
    }
    return a - M_PI;
}
