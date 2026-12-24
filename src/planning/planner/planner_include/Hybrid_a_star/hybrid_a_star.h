/******************************************************************************
 * Copyright 2019 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

/**
 * @file
 * Modified function input and used only some functions
 **/
#pragma once

#include <algorithm>
#include <memory>
#include <queue>
#include <string>
#include <fstream>
#include <iostream>
#include <sys/stat.h>  
#include <iomanip>  
#include <unordered_map>
#include <utility>
#include <vector>
#include "speed_data.h"
#include "Obstacle.h"
#include "obs_math.h"
#include "grid_search.h"
#include "node3d.h"
#include "reeds_shepp_path.h"
#include <visualization_msgs/MarkerArray.h>


struct HybridAStartResult
{
    std::vector<double> x;
    std::vector<double> y;
    std::vector<double> phi;
    std::vector<double> v;
    std::vector<double> a;
    std::vector<double> steer;
    std::vector<double> accumulated_s;
    bool operator==(const HybridAStartResult &other) const
    {
        return (compareVectors(x, other.x) &&
                compareVectors(y, other.y) &&
                compareVectors(phi, other.phi) &&
                compareVectors(v, other.v) &&
                compareVectors(a, other.a) &&
                compareVectors(steer, other.steer));
    }

private:
    // 辅助函数：比较两个 std::vector<double> 是否相等，允许一定的误差范围
    static bool compareVectors(const std::vector<double> &vec1, const std::vector<double> &vec2)
    {
        if (vec1.size() != vec2.size())
        {
            return false; // 如果大小不一致，则直接返回 false
        }
        for (size_t i = 0; i < vec1.size(); ++i)
        {
            if (std::fabs(vec1[i] - vec2[i]) > 1e-6)
            { // 允许误差范围为 1e-6
                return false;
            }
        }
        return true;
    }
};

class HybridAStar
{
public:
    explicit HybridAStar();
    virtual ~HybridAStar() = default;

    int Plan(int type, double sx, double sy, double sphi, double ex, double ey,
              double ephi, const std::vector<double> &XYbounds,
              const std::vector<std::vector<Vec2d>> &obstacles_vertices_vec, HybridAStartResult *result,
              DiscretizedTrajectory *discretized_trajectory);
    bool TrajectoryPartition(const HybridAStartResult &result,
                             std::vector<HybridAStartResult> *partitioned_result);
    DiscretizedTrajectory HybridAStartResult_to_TrajectoryPoint(HybridAStartResult *best_path, DiscretizedTrajectory *discretized_trajectory, bool mode);

private:
    bool AnalyticExpansion(std::shared_ptr<Node3d> current_node);
    // check collision and validity
    bool ValidityCheck(std::shared_ptr<Node3d> node);
    // check Reeds Shepp path collision and validity
    bool RSPCheck(const std::shared_ptr<ReedSheppPath> reeds_shepp_to_end);
    // load the whole RSP as nodes and add to the close set
    std::shared_ptr<Node3d> LoadRSPinCS(
        const std::shared_ptr<ReedSheppPath> reeds_shepp_to_end,
        std::shared_ptr<Node3d> current_node);
    std::shared_ptr<Node3d> Next_node_generator(
        std::shared_ptr<Node3d> current_node, size_t next_node_index);
    void CalculateNodeCost(std::shared_ptr<Node3d> current_node,
                           std::shared_ptr<Node3d> next_node);
    double TrajCost(std::shared_ptr<Node3d> current_node,
                    std::shared_ptr<Node3d> next_node);
    double HoloObstacleHeuristic(std::shared_ptr<Node3d> next_node);
    bool GetResult(HybridAStartResult *result, DiscretizedTrajectory *discretized_trajectory);
    bool GetTemporalProfile(HybridAStartResult *result, DiscretizedTrajectory *discretized_trajectory);
    bool GenerateSpeedAcceleration(HybridAStartResult *result);
    bool GenerateSCurveSpeedAcceleration(HybridAStartResult *result);
    void PublishObstacles();

private:
    size_t next_node_num_ = 0;
    double max_steer_angle_ = 0.0;
    double step_size_ = 0.0;
    double xy_grid_resolution_ = 0.0;
    double delta_t_ = 0.0;
    double traj_forward_penalty_ = 0.0;
    double traj_back_penalty_ = 0.0;
    double traj_gear_switch_penalty_ = 0.0;
    double traj_steer_penalty_ = 0.0;
    double traj_steer_change_penalty_ = 0.0;
    double heu_rs_forward_penalty_ = 0.0;
    double heu_rs_back_penalty_ = 0.0;
    double heu_rs_gear_switch_penalty_ = 0.0;
    double heu_rs_steer_penalty_ = 0.0;
    double heu_rs_steer_change_penalty_ = 0.0;
    
    double vehicle_length_ = 0.0;
    double  vehicle_width_ = 0.0;
    double rear_to_back_ = 0.0; 
    double rear_to_front_ = 0.0;
    std::vector<double> XYbounds_;
    std::shared_ptr<Node3d> start_node_;
    std::shared_ptr<Node3d> end_node_;
    std::shared_ptr<Node3d> final_node_;
    std::vector<std::vector<LineSegment2d>> obstacles_linesegments_vec_;
    ros::Publisher hybridastarpub;
    ros::Publisher obstacles_pub_;
    nav_msgs::Path traj;
    struct cmp
    {
        bool operator()(const std::pair<std::string, double> &left,
                        const std::pair<std::string, double> &right) const
        {
            return left.second >= right.second;
        }
    };
    std::priority_queue<std::pair<std::string, double>,
                        std::vector<std::pair<std::string, double>>, cmp>
        open_pq_;
    std::unordered_map<std::string, std::shared_ptr<Node3d>> open_set_;
    std::unordered_map<std::string, std::shared_ptr<Node3d>> close_set_;
    std::unique_ptr<ReedShepp> reed_shepp_generator_;
    std::unique_ptr<GridSearch> grid_a_star_heuristic_generator_;
};