
#pragma once

#include <ros/ros.h>
#include "hybrid_a_star_simple.h"
#include "common/VehiclePose.h"
#include "common/TrajectoryPoint.h"
#include "vec2d.h"
#include "line_segment2d.h"
#include "Configs.h"
#include <nav_msgs/Path.h>
#include "tf/transform_datatypes.h"
#include <visualization_msgs/MarkerArray.h>
class HybridAStarPlanner
{
public:
    explicit HybridAStarPlanner(const double steering_angle,
                                const int steering_angle_discrete_num,
                                const double segment_length,
                                const int segment_length_discrete_num,
                                const double wheel_base,
                                const double steering_penalty,
                                const double reversing_penalty,
                                const double steering_change_penalty,
                                const double shot_distance);
    ~HybridAStarPlanner() = default;
    int plan(int type,
             const std::vector<double> &XYbounds,
             const common::VehiclePose start_pose,
             const common::VehiclePose end_pose,
             const std::vector<std::vector<Vec2d>> &obstacles_vertices_vec,
             VectorVec4d &path,
             bool allow_wall_overhang = false); // 装卸区允许车轮廓越过挡墙线（只在本次搜索地图上开口）

    std::vector<Vec2d> DiscretizeLineSegments(
        const std::vector<std::vector<LineSegment2d>> &obstacles_linesegments_vec,
        double step_distance);

    std::vector<common::TrajectoryPoint> get_path() const
    {
        return path_;
    }

public:
    std::shared_ptr<HybridAStarSimple> kinodynamic_astar_searcher_ptr_;

private:
    double vehicle_length_;
    double vehicle_width_;
    double rear_to_back_;
    double rear_to_front_;
    std::vector<common::TrajectoryPoint> path_;
    double steering_angle_, steering_angle_discrete_num_, segment_length_, segment_length_discrete_num_, wheel_base_, steering_penalty_, reversing_penalty_, steering_change_penalty_, shot_distance_;
};
extern Param_Configs Config_;
