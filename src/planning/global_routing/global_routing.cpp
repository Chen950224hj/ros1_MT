/*!
 * @file global_routing.cpp
 * @brief 全局路由路径生成接口
 * @author HuPeiLin
 * @date 2025-07-30
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */
#include <algorithm>

#include "global_routing.h"
#include "obs_math.h"
#include "../planner/planner_include/common/Configs.h"

// 泊车速度配置 Config_.parking_*_kmh 在本文件里被同步为「任务/轨迹文件第一段的限速」，
// 使 reference_line_provider（参考线速度剖面）与 lane_follow_planner（泊车轨迹速度剖面）
// 自动继承该限速。单位与 traj_info 一致，均为 km/h。
extern Param_Configs Config_;

namespace zpollo
{
    namespace planning
    {

        std::vector<RoutingInfo> GlobalRouting::GenerateRoutingInfo(
            const common::TriggerDes2PlanTask &current_task,
            const gpscom::Gpscom &gps)
        {
            std::vector<RoutingInfo> routing_infos;
            RoutingInfo current_routing;
            // 泊车速度继承：取第一段轨迹文件的限速（km/h），并以参数表配置为上限
            // （只降不升，防止任务里带了超限速度直接覆盖参数表上限）。
            //   - Config_.parking_forward/reverse_road_speed_limit_kmh 同时被
            //     reference_line_provider.cpp（参考线每点速度）与
            //     lane_follow_planner.cpp（泊车轨迹速度剖面）读取，赋值一次两条速度链都会跟着走；
            //   - traj_info 的限速本身就是 km/h，不做单位换算；
            //   - 只在数值有效（>0）时覆盖，避免缺省 0 把速度剖面清零导致车辆不动；
            //   - 多段任务先简单取「第一段」，后续如需要逐段/逐点限速再扩展。
            auto inherit_parking_speed = [](const std::vector<common::TrajInfo> &trajs,
                                            const char *who) {
                if (trajs.empty())
                {
                    return;
                }
                const auto &first_traj = trajs.front();
                if (first_traj.limit_vel > 0.0)
                {
                    Config_.parking_forward_road_speed_limit_kmh =
                        std::min(Config_.parking_forward_road_speed_limit_kmh,
                                 first_traj.limit_vel);
                    Config_.parking_reverse_road_speed_limit_kmh =
                        std::min(Config_.parking_reverse_road_speed_limit_kmh,
                                 first_traj.limit_vel);
                }
                std::cout << "[parking_speed] inherit first traj(" << (who ? who : "")
                          << ") forward_kmh=" << Config_.parking_forward_road_speed_limit_kmh
                          << " reverse_kmh=" << Config_.parking_reverse_road_speed_limit_kmh
                          << std::endl;
            };
            int current_direction = 0; // 方向初始化为空
            routing_fault_ = RoutingFault::NORMAL;
            has_stiched_point_ = false;
            stiched_point_ = PathPoint();
            gps_ = gps;
            region_ids_.clear();

            const std::string load_filename = "traj_files/loadArea.txt";
            const std::string unload_filename = "traj_files/unloadArea.txt";
            const std::string parking_filename = "traj_files/parkingArea.txt";
            boundarys_loader_.LoadBoundaryFile(load_filename);
            std::vector<std::vector<Vec2d>> load_areas = boundarys_loader_.GetBoundaries();
            boundarys_loader_.LoadBoundaryFile(unload_filename);
            std::vector<std::vector<Vec2d>> unload_areas = boundarys_loader_.GetBoundaries();
            boundarys_loader_.LoadBoundaryFile(parking_filename);
            std::vector<std::vector<Vec2d>> parking_areas = boundarys_loader_.GetBoundaries();
            std::cout << "load_areas.size(): " << load_areas.size() << std::endl;
            driving_to_parking_ = false;
            bool parking_to_driving_ = false;
            is_load_ = false;
            is_park_ = 100;
            is_erase_roads_ = false;
            bool is_turn_ = false;
            bool is_area_roal_area_ = false;
            gpscom::Gpscom driving_stop_pose;
            // ReferenceLineProvider refrence_temp;
            // ReferenceLine  reference_lines_temp;
            VehiclePose parking_goal;
            VehiclePose adjust_parking_goal;
            if (current_task.sub_task.size() == 2)
            {
                if (current_task.sub_task[0].type == 1 && current_task.sub_task[1].type == 2 )
                {
                    driving_to_parking_ = true;
                    parking_goal = current_task.sub_task[1].parking_info.target_pose;
                     if (current_task.sub_task[1].parking_info.region_id == 3)
                        {
                        parking_goal.position_x = gps.e;
                        parking_goal.position_y = gps.n;
                        parking_goal.heading = gps.Heading;
                        is_park_ = 1;
                        }
                    
                    //   if (current_task.sub_task[1].parking_info.region_id == 2)
                    //     {
                    //     parking_goal.position_x = gps.e;
                    //     parking_goal.position_y = gps.n;
                    //     parking_goal.heading = gps.Heading;
                    //     is_park_ = 3;
                    //     }
                }
                if (current_task.sub_task[0].type == 2 && current_task.sub_task[1].type == 1)
                {
                    if (current_task.sub_task[0].parking_info.region_id == 1 || current_task.sub_task[0].parking_info.region_id == 2 || current_task.sub_task[0].parking_info.region_id == 3)
                    {
                        parking_to_driving_ = true;
                        parking_goal.position_x = gps.e;
                        parking_goal.position_y = gps.n;
                        parking_goal.heading = gps.Heading;
                        if (current_task.sub_task[0].parking_info.region_id == 1)
                        {
                            is_load_ = true;
                            parking_to_driving_ = true;
                            parking_goal = current_task.sub_task[0].parking_info.target_pose;
                        }
                    if (current_task.sub_task[0].parking_info.region_id == 3)
                        {
                            is_park_ = 2;
                        }
                    }
                }
            }
            if (current_task.sub_task.size() == 3 && current_task.sub_task[0].type == 1 && current_task.sub_task[1].type == 2 && current_task.sub_task[2].type == 1)
            {
                is_turn_ = true;
            }
            // if (current_task.sub_task.size() == 3 && current_task.sub_task[0].type == 2 && current_task.sub_task[1].type == 1 && current_task.sub_task[2].type == 2)
            // {
            //     is_area_roal_area_ = true;
            // }

            if (parking_to_driving_ || driving_to_parking_)
            {
                std::vector<RoutingInfo> routing_infos_tmp;
                RoutingInfo current_routing_tmp;
                std::vector<common::TrajInfo> roads;
                if (parking_to_driving_)
                {
                    roads = current_task.sub_task[1].driving_info.traj_info;
                }
                else if (driving_to_parking_)
                {
                    roads = current_task.sub_task[0].driving_info.traj_info;
                }
                // 泊车速度继承：取第一段轨迹文件的限速
                // inherit_parking_speed(roads, "shuttle");

                // driving_to_parking_ = true;
                if (roads.size() <= 1)
                {
                    parking_to_driving_ = false;
                }
                for (const auto &road_info : roads)
                {
                    RoutingSegment new_segment;
                    // 加载原始路径
                    new_segment = path_loader_.LoadPath(road_info);

                    // 检查加载路径故障
                    routing_fault_ = path_loader_.get_error_type();
                    if (routing_fault_ == RoutingFault::ADJACENT_SEGMENT_TOO_FAR)
                    {
                        routing_fault_ = RoutingFault::NORMAL;
                    }
                    if (routing_fault_ != RoutingFault::NORMAL)
                    {
                        return routing_infos_tmp;
                    }

                    // 添加新路由
                    current_routing_tmp.segments.emplace_back(std::move(new_segment));
                }

                int best_segment = -1;
                int best_idx = -1;
                if (parking_to_driving_)
                {

                    adjust_parking_goal = CalParkGoal(current_routing_tmp, parking_goal, false, best_segment, best_idx);
                }
                if (driving_to_parking_)
                {
                    auto result = CalParkGoal(current_routing_tmp, parking_goal, true, best_segment, best_idx);
                }
                // adjust_parking_goal.position_x = result.e;
                // adjust_parking_goal.position_y = result.n;
                // adjust_parking_goal.heading = result.Heading;
            }
            auto task_tmp = current_task;
            if (is_erase_roads_)
            {
                task_tmp.sub_task.erase(task_tmp.sub_task.begin(), task_tmp.sub_task.begin() + 1);
            }

            // // 用数组下标 + 容量检查，而不是链式 front()
            // common::TriggerDes2PlanTask task_tmp;
            // task_tmp.task_id = "temp";
            // if (task_tmp.sub_task.empty()) task_tmp.sub_task.emplace_back();
            // auto &sub = task_tmp.sub_task.front();
            // sub.type = 1;
            // if (sub.driving_info.traj_info.empty()) sub.driving_info.traj_info.emplace_back();
            // if (sub.driving_info.traj_info.size() < 2) sub.driving_info.traj_info.emplace_back();
            // auto &traj1 = sub.driving_info.traj_info[0];
            // traj1.traj_name = "traj_files/1_-1.txt";
            // traj1.limit_vel = 4;
            // traj1.backward_limit_vel = 4;

            // auto &traj2 = sub.driving_info.traj_info[1];
            // traj2.traj_name = "traj_files/12_-1.txt";
            // traj2.limit_vel = 4;
            // traj2.backward_limit_vel = 4;

            // if (sub.mixing_info.traj_info.empty()) sub.mixing_info.traj_info.emplace_back();
            // auto &traj2 = sub.mixing_info.traj_info.front();
            // traj2.traj_name = "traj_files/12_-1.txt";
            // traj2.limit_vel = 4;
            // traj2.backward_limit_vel = 4;

            // 处理每个子任务
            int index = 0;
            for (const auto &task : task_tmp.sub_task)
            {
                std::cout << "task.type: " << task.type << std::endl;
                index++;
                // 子任务下标(0基): 用于把"当前在跑哪个子任务"一路带到参考线,
                // 最终由规划侧反馈给决策。task_tmp 与 current_task 下标一致
                // (is_erase_roads_ 在本函数入口被清零, 若后续启用该分支需在此补偏移)。
                const int sub_task_index = index - 1;
                if ( (index == 3) && current_task.sub_task.size() == 3 && current_task.sub_task[0].type == 2 && current_task.sub_task[1].type == 1 && current_task.sub_task[2].type == 2)
                {
                    is_area_roal_area_ = true;
                }
                // 行车任务
                if (task.type == 1) // "DRIVING"
                {
                    auto roads = task.driving_info.traj_info;

                    // 泊车速度继承：取第一段轨迹文件的限速（DRIVING 任务内部按 PARKING 处理）
                    // inherit_parking_speed(roads, "driving");
                    // driving_to_parking_ = true;
                    for (const auto &road_info : roads)
                    {
                        RoutingSegment new_segment;

                        if (has_stiched_point_)
                        {
                            // 加载当前路段路径进行匹配
                            auto temp_segment = path_loader_.LoadPath(road_info);
                            auto nearest = path_loader_.FindNearestPoint(temp_segment.path, stiched_point_);
                            if (nearest.first != -1 && std::sqrt(nearest.second) < 2)
                            {
                                // 创建匹配后的新路段
                                new_segment.path.assign(
                                    temp_segment.path.begin() + nearest.first,
                                    temp_segment.path.end());

                                new_segment.type = temp_segment.type;
                                new_segment.direction = temp_segment.direction;
                                new_segment.road_speed_limit = temp_segment.road_speed_limit;
                                new_segment.start_point = new_segment.path.front();
                                new_segment.end_point = new_segment.path.back();

                                // 重置拼接点状态
                                has_stiched_point_ = false;
                                stiched_point_ = PathPoint();
                            }
                            else
                            {
                                // 加载原始路径
                                new_segment = std::move(temp_segment);
                            }
                        }
                        else
                        {
                            // 加载原始路径
                            new_segment = path_loader_.LoadPath(road_info);
                        }

                        // 标记该路段所属子任务(上面的分支可能整体覆盖 new_segment, 所以在这里统一补)
                        new_segment.sub_task_index = sub_task_index;

                        // 检查加载路径故障
                        routing_fault_ = path_loader_.get_error_type();
                        if (routing_fault_ != RoutingFault::NORMAL)
                        {
                            return routing_infos;
                        }

                        // 初始方向设置
                        if (current_direction == 0)
                        { // 第一个路段
                            current_direction = new_segment.direction;
                            current_routing.segments.emplace_back(std::move(new_segment));
                            continue;
                        }

                        // 检测方向变化
                        if (new_segment.direction != current_direction && !current_routing.segments.empty())
                        {
                            routing_infos.push_back(std::move(current_routing));
                            current_routing = RoutingInfo();
                            current_direction = new_segment.direction;
                        }

                        // 添加新路由
                        current_routing.segments.emplace_back(std::move(new_segment));
                    }
                    // reference_lines_temp = refrence_temp.GetReferenceLineInfo(frame->routing_infos);
                    if (driving_to_parking_)
                    {
                        int best_segment = -1;
                        int best_idx = -1;
                        auto result = CalParkGoal(current_routing, parking_goal, true, best_segment, best_idx);
                        driving_stop_pose.e = result.position_x;
                        driving_stop_pose.n = result.position_y;
                        driving_stop_pose.Heading = result.heading;
                        if (best_segment != -1 && best_idx != -1)
                        {

                            EraseRouting(best_segment, best_idx, true, current_routing);
                        }
                        // ReferenceLineProvider park_ref_used;
                        // std::vector<ReferencePoint> reference_points;
                        // std::vector<double> accumulated_s_nums;
                        // auto tmp_routing = current_routing;
                        // tmp_routing.segments.clear();
                        // tmp_routing.segments.emplace_back(current_routing.segments.back());
                        // if(park_ref_used.GenerateReferenceLine(tmp_routing,reference_points,accumulated_s_nums)){
                        //     auto start = PathMatcher::GetPathFrenetCoordinate(reference_points,
                        //         parking_goal.position_x, parking_goal.position_y);
                        //     ReferenceLine ref_line(reference_points, accumulated_s_nums);
                        //     double add_s = start.first + 13;
                        //     size_t parking_goal_idx = ref_line.GetNearestReferenceIndex(add_s);
                        //     double driving_end_x = reference_points[parking_goal_idx].get_x();
                        //     double driving_end_y = reference_points[parking_goal_idx].get_y();
                        //     driving_stop_pose.n = driving_end_y;
                        //     driving_stop_pose.e = driving_end_x;
                        //     PPose stop_pose{driving_end_x,driving_end_y,0};
                        //     driving_stop_pose.Heading = reference_points[parking_goal_idx].heading() * 57.3;
                        //     int best_segment, best_idx;
                        //     double min_distance  = std::numeric_limits<double>::max();
                        //     for(int i = 0; i < current_routing.segments.size();i++){
                        //         for(int j = 0; j < current_routing.segments[i].path.size(); j++){
                        //             PPose tmp_pose{current_routing.segments[i].path[j].get_x(),current_routing.segments[i].path[j].get_y(),0};
                        //             double dis = Math::GeometricMethod::distanceBetweenPoints(stop_pose,tmp_pose);
                        //             if(dis < min_distance){
                        //                 best_segment = i;
                        //                 best_idx = j;
                        //                 min_distance = dis;
                        //             }

                        //         }
                        //     }
                        //     if(best_segment < current_routing.segments.size() - 1){
                        //         current_routing.segments.erase(current_routing.segments.begin()+best_segment, current_routing.segments.end());
                        //     }
                        //     // std::cout<<"size1------: " << current_routing.segments.back().path.size()<<std::endl;
                        //     // std::cout<<"best_idx------: " << best_idx<<std::endl;

                        //     if(best_idx < current_routing.segments.back().path.size() - 1 ){
                        //         current_routing.segments.back().path.erase(current_routing.segments.back().path.begin()+best_idx, current_routing.segments.back().path.end());
                        //     }
                        //     // std::cout<<"size12222-----: " << current_routing.segments.back().path.size()<<std::endl;

                        // }
                    }
                    // if (is_erase_roads_)
                    // {
                    //     current_routing = RoutingInfo();
                    //     routing_infos.clear();
                    //     is_erase_roads_ = false;
                    // }
                }

                // 泊车任务
                if (task.type == 2)
                {
                    // 生成泊车路径段（返回多个方向变化的段）
                    // 根据不同区域任务id加载不同区域地图
                    std::vector<std::vector<Vec2d>> area;
                    area.clear();
                    region_ids_.push_back(task.parking_info.region_id);
                    switch (task.parking_info.region_id)
                    {
                    case 1: // 装载区
                        area = load_areas;
                        break;
                    case 2: // 卸载区
                        area = unload_areas;
                        break;
                    case 3: // 卸载区
                        area = parking_areas;
                        break;
                    default: // 未知区域
                        ROS_ERROR("未知区域ID: %d", task.parking_info.region_id);
                        return {}; // 返回空路径
                    }
                    // area = load_areas;
                    std::cout << "area.size(): " << area.size() << std::endl;
                    gpscom::Gpscom park_cur_gps;
                    if (driving_to_parking_)
                    {
                        park_cur_gps = driving_stop_pose;
                    }
                    else
                    {
                        park_cur_gps = gps;
                    }
                    auto park_out_info = task.parking_info;
                    if (parking_to_driving_)
                    {
                        park_out_info.target_pose = adjust_parking_goal;
                    }

                    if (is_turn_ || is_area_roal_area_)
                    {
                        park_cur_gps.e = task.parking_info.start_pose.position_x;
                        park_cur_gps.n = task.parking_info.start_pose.position_y;
                        park_cur_gps.Heading = task.parking_info.start_pose.heading;
                    }

                    // 执行泊车规划
                    parking_generator_.set_is_turn(is_turn_);
                    auto parking_segments = parking_generator_.GenerateParkingSegments(
                        park_out_info, area, park_cur_gps);

                    // 检查泊车路径是否有效
                    if (!parking_segments.empty())
                    {
                        for (const auto &seg : parking_segments)
                        {
                            if (!checkSegmentPath(seg))
                            {
                                std::cout << "[GlobalRouting] Invalid parking segment path." << std::endl;
                                routing_fault_ = RoutingFault::VALET_PATH_INVALID;
                            }
                        }
                    }
                    else
                    {
                        std::cout << "[GlobalRouting] Empty parking segment path." << std::endl;
                        routing_fault_ = parking_generator_.get_op_planning_status_();
                    }

                    if (routing_fault_ != RoutingFault::NORMAL)
                    {
                        return routing_infos;
                    }

                    // 记录泊车路径的最后一个点
                    if (!parking_segments.empty())
                    {
                        has_stiched_point_ = true;
                        if (!parking_segments.back().path.empty())
                        {
                            stiched_point_ = parking_segments.back().path.back();
                        }
                        else
                        {
                            // 泊车路径为空
                            has_stiched_point_ = false;
                            stiched_point_ = PathPoint();
                            std::cout << "泊车路径为空!!!!!!!!!!" << std::endl;
                        }
                    }
                    for (auto &seg : parking_segments)
                    {
                        seg.sub_task_index = sub_task_index;
                        // 初始方向设置
                        if (current_direction == 0)
                        { // 第一个路段
                            current_direction = seg.direction;
                            current_routing.segments.emplace_back(std::move(seg));
                            continue;
                        }

                        // 检测方向变化
                        if (seg.direction != current_direction)
                        {
                            routing_infos.push_back(std::move(current_routing));
                            current_routing = RoutingInfo();
                            current_direction = seg.direction;
                        }

                        // 添加新路由
                        current_routing.segments.emplace_back(std::move(seg));
                    }
                }

                // 混合任务   "PARKING"
                if (task.type == 3)
                {
                    // 生成混合路径段（返回多个方向变化的段）
                    auto trajs = task.mixing_info.traj_info;
                    auto mixed_segments = path_loader_.LoadMutiPath(trajs);
                    // 泊车速度继承：取第一段轨迹文件的限速
                    // inherit_parking_speed(trajs, "mixing");

                    // 检查加载路径故障
                    routing_fault_ = path_loader_.get_error_type();
                    if (routing_fault_ != RoutingFault::NORMAL)
                    {
                        return routing_infos;
                    }

                    if (has_stiched_point_)
                    {
                        RoutingSegment new_segment;
                        std::vector<RoutingSegment> new_segments;
                        bool segment_found = false;
                        for (int i = 0; i < mixed_segments.size(); i++)
                        {
                            auto &seg = mixed_segments[i];

                            if (segment_found)
                            {
                                // 直接加入后续所有非空segment
                                if (!seg.path.empty())
                                {
                                    new_segments.push_back(seg);
                                }
                                continue;
                            }

                            if (seg.path.empty())
                                continue;

                            auto nearest = path_loader_.FindNearestPoint(seg.path, stiched_point_);

                            if (nearest.first != -1 && std::sqrt(nearest.second) < 2)
                            {
                                // 创建截断后的新segment
                                new_segment.path.assign(seg.path.begin() + nearest.first, seg.path.end());
                                new_segment.type = seg.type;
                                new_segment.direction = seg.direction;
                                new_segment.road_speed_limit = seg.road_speed_limit;
                                new_segment.start_point = new_segment.path.front();
                                new_segment.end_point = new_segment.path.back();

                                new_segments.push_back(std::move(new_segment));

                                // 标记已找到首个匹配segment
                                segment_found = true;

                                // 重置拼接点状态
                                has_stiched_point_ = false;
                                stiched_point_ = PathPoint();
                            }
                        }
                        mixed_segments = std::move(new_segments);
                    }

                    for (auto &seg : mixed_segments)
                    {
                        seg.sub_task_index = sub_task_index;
                        // 初始方向设置
                        if (current_direction == 0)
                        { // 第一个路段
                            current_direction = seg.direction;
                            current_routing.segments.emplace_back(std::move(seg));
                            continue;
                        }

                        // 检测方向变化
                        if (seg.direction != current_direction)
                        {
                            routing_infos.push_back(std::move(current_routing));
                            current_routing = RoutingInfo();
                            current_direction = seg.direction;
                        }

                        // 添加新路由
                        current_routing.segments.emplace_back(std::move(seg));
                    }
                }
            }

            // 添加最后一个路由信息
            if (!current_routing.segments.empty())
            {
                routing_infos.push_back(std::move(current_routing));
            }
            // std::cout<<"--------------    routing_infos_size(): "<<routing_infos.size()<<std::endl;

            return routing_infos;
        }

        VehiclePose GlobalRouting::CalParkGoal(RoutingInfo &routing_info, const VehiclePose &init_goal, const bool is_park_in, int &best_segment, int &best_idx)
        {
            VehiclePose result;
            ReferenceLineProvider park_ref_used;
            std::vector<ReferencePoint> reference_points;
            std::vector<double> accumulated_s_nums;
            std::vector<double> kappas;
            std::vector<double> dkappas;

            auto tmp_routing = routing_info;
            tmp_routing.segments.clear();
            if (is_park_in)
            {
                tmp_routing.segments.emplace_back(routing_info.segments.back());
            }
            else
            {
                tmp_routing.segments.emplace_back(routing_info.segments.front());
            }
            if (park_ref_used.GenerateReferenceLine(tmp_routing, reference_points, accumulated_s_nums, kappas, dkappas))
            {
                auto start = PathMatcher::GetPathFrenetCoordinate(reference_points,
                                                                  init_goal.position_x, init_goal.position_y);

                ReferenceLine ref_line(reference_points, accumulated_s_nums);
                double add_s;
                if (is_park_in)
                {
                    add_s = start.first + 12;
                }
                else
                {
                    add_s = start.first + 20.0;
                }
                if (is_load_)
                {
                    add_s = start.first + 2.0;
                }
                if (is_park_ == 1)
                {
                    add_s = start.first + 2.0;
                }else if (is_park_ == 2)
                {
                    add_s = start.first + 45.0;
                }else if(is_park_ == 3){
                     add_s = start.first + 1.5;
                }
                size_t parking_goal_idx = ref_line.GetNearestReferenceIndex(add_s);
                double driving_end_x = reference_points[parking_goal_idx].get_x();
                double driving_end_y = reference_points[parking_goal_idx].get_y();
                result.position_y = driving_end_y;
                result.position_x = driving_end_x;
                PPose stop_pose{driving_end_x, driving_end_y, 0};
                result.heading = reference_points[parking_goal_idx].heading() * 57.3;

                if (is_park_in)
                {
                    auto cur_pose = PathMatcher::GetPathFrenetCoordinate(reference_points,
                                                                         gps_.e, gps_.n);
                    double cur_theta = std::fmod(gps_.Heading, 360.0);
                    cur_theta = cur_theta < 0 ? cur_theta + 360 : cur_theta;
                    double goal_theta = std::fmod(result.heading, 360.0);
                    goal_theta = goal_theta < 0 ? goal_theta + 360 : goal_theta;
                    cur_theta = Math::GeometricMethod::normalizeYawToRadian(cur_theta);
                    goal_theta = Math::GeometricMethod::normalizeYawToRadian(goal_theta);
                    double delta_theta = std::abs(goal_theta - cur_theta);
                    goal_theta = Math::GeometricMethod::normalizeYawToRadian(delta_theta);
                    if (cur_pose.first > add_s || std::abs(cur_pose.second) > 2.0 || (goal_theta * 57.3 > 20.0) || (add_s - cur_pose.first < 2.0 && std::abs(cur_pose.second) > 1.0))
                    {
                        is_erase_roads_ = true;
                        driving_to_parking_ = false;
                    }
                }

                // int best_segment, best_idx;
                double min_distance = std::numeric_limits<double>::max();
                for (int i = 0; i < routing_info.segments.size(); i++)
                {
                    for (int j = 0; j < routing_info.segments[i].path.size(); j++)
                    {
                        PPose tmp_pose{routing_info.segments[i].path[j].get_x(), routing_info.segments[i].path[j].get_y(), 0};
                        double dis = Math::GeometricMethod::distanceBetweenPoints(stop_pose, tmp_pose);
                        if (dis < min_distance)
                        {
                            best_segment = i;
                            best_idx = j;
                            min_distance = dis;
                        }
                    }
                }
            }
            return result;
        }

        void GlobalRouting::EraseRouting(const int best_segment, const int best_idx, const bool is_park_in, RoutingInfo &routing_info)
        {
            if (is_park_in)
            {
                if (best_segment < routing_info.segments.size() - 1)
                {
                    routing_info.segments.erase(routing_info.segments.begin() + best_segment, routing_info.segments.end());
                }
                // std::cout<<"size1------: " << routing_info.segments.back().path.size()<<std::endl;
                // std::cout<<"best_idx------: " << best_idx<<std::endl;
                if (best_idx < routing_info.segments.back().path.size() - 1)
                {
                    routing_info.segments.back().path.erase(routing_info.segments.back().path.begin() + best_idx, routing_info.segments.back().path.end());
                }
            }
            else
            {
            }
        }

        bool GlobalRouting::checkSegmentPath(const RoutingSegment &segment)
        {
            // 检查路径是否足够长，至少包含4个点, 保证平滑成功
            if (segment.path.size() < 4)
            {
                return false;
            }
            return true;
        }

    } // namespace planning
} // namespace zpollo