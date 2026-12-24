/*!
 * @file path_loader.cpp
 * @brief 本地路径文件加载器
 * @author HuPeiLin
 * @date 2025-07-30
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

 #include "path_loader.h"

 namespace zpollo {
 namespace planning {
 using common::TrajInfo;
 
 RoutingSegment PathLoader::LoadPath(const TrajInfo& road_info)
 {
     error_type_ = RoutingFault::NORMAL;
     path_points_.clear();
     routing_segment_ = RoutingSegment();
     LoadRoadFile(road_info.traj_name);
 
     if (!path_points_.empty())
     {
 
        routing_segment_.type = "DRIVING";
    //  routing_segment_.direction = 1;    // 固定前向
        routing_segment_.direction = (road_info.road_type == 1) ? 2 : 1;
        routing_segment_.road_speed_limit = road_info.limit_vel / 3.6;
        routing_segment_.path = path_points_;
        routing_segment_.start_point = path_points_.front();
        routing_segment_.end_point = path_points_.back();
     }
 
     return routing_segment_;
 }
 
 std::vector<RoutingSegment> PathLoader::LoadMutiPath(const std::vector<TrajInfo>& traj_infos)
 {
     error_type_ = RoutingFault::NORMAL;
     cur_v_direction_ = 0;
     pre_v_direction_ = 0;
    forward_speed_limit_ = 0.0;
    backward_speed_limit_ = 0.0;
     is_change_direction_ = false;
     std::vector<RoutingSegment> routing_segments;
     routing_segment_ = RoutingSegment();
     sub_path_points_.clear();
     // 参考线生成要求同向轨迹点 > 3 才有效，用于过滤速度噪声造成的孤立点段
     constexpr std::size_t kMinSameDirectionPoints = 3;
 
     auto append_segment = [&](std::vector<PathPoint>& points, int v_direction) {
         if (points.size() <= kMinSameDirectionPoints)
         {
             return false;
         }
         routing_segment_.type = "DRIVING";
         routing_segment_.direction = v_direction > 0 ? 1 : 2;
         if (routing_segment_.direction == 1)
         {
             routing_segment_.road_speed_limit = forward_speed_limit_;
         }
         else if (routing_segment_.direction == 2)
         {
            //  routing_segment_.road_speed_limit = 5.0 / 3.6;
            routing_segment_.road_speed_limit = backward_speed_limit_;
         }
         routing_segment_.path = points;
         routing_segment_.start_point = points.front();
         routing_segment_.end_point = points.back();
         routing_segments.push_back(routing_segment_);
         routing_segment_ = RoutingSegment();
         return true;
     };
 
     for (const auto& traj_info : traj_infos)
     {
         path_points_.clear();
         LoadRoadFile(traj_info.traj_name);
        forward_speed_limit_ = traj_info.limit_vel / 3.6;
        // 118ev临时版本，后退限速取前进限速
        backward_speed_limit_ = traj_info.limit_vel / 3.6;
        // backward_speed_limit_ = traj_info.backward_limit_vel / 3.6;
         if (!path_points_.empty())
         {
             for (const auto& point : path_points_)
             {
                 double cur_v = point.v;
                 // 记录当前点的速度方向
                 if (cur_v > 1e-6)
                 {
                     cur_v_direction_ = 1;
                 }
                 else if (cur_v < -1e-6)
                 {
                     cur_v_direction_ = -1;
                 }
                 else
                 {
                     cur_v_direction_ = 0;
                 }
                 
                 // 判断当前点的速度方向是否与上一个点的速度方向不同
                 is_change_direction_ = cur_v_direction_ * pre_v_direction_ < 0;
                 
                 // 速度方向发生了改变，将当前segment加入到segments列表中
                 if (is_change_direction_)
                 {
                     // 孤立点保护：同向点数不足时直接舍弃
                     if (!append_segment(sub_path_points_, pre_v_direction_))
                     {
                         std::cerr << "孤立点保护: 同向点数=" << sub_path_points_.size()
                                   << " <= " << kMinSameDirectionPoints
                                   << "，已舍弃" << std::endl;
                     }
                     sub_path_points_.clear();
                     is_change_direction_ = false;
                 }
 
                 // 记录上一个点的速度方向
                 if (cur_v_direction_ != 0)
                 {
                     pre_v_direction_ = cur_v_direction_;
                 }
 
                 // 加入当前点到子路径中
                 sub_path_points_.push_back(point);
             }
         }
         
         // 加入最后一个segment
         if (!sub_path_points_.empty())
         {
             if (!append_segment(sub_path_points_, pre_v_direction_))
             {
                 std::cerr << "孤立点保护: 尾段同向点数=" << sub_path_points_.size()
                           << " <= " << kMinSameDirectionPoints
                           << "，已舍弃" << std::endl;
             }
             sub_path_points_.clear();
             is_change_direction_ = false;
         }
     }
 
     return routing_segments;
 }
 
 std::pair<int, double> PathLoader::FindNearestPoint(
     const std::vector<PathPoint>& path_points, 
     const PathPoint& query_point)
 {
     double min_distance = std::numeric_limits<double>::max();
     int nearest_point_index = -1;
     if (path_points.empty())
     {
         return std::make_pair(nearest_point_index, min_distance);
     }
     // 找到最近的点
     for (int i = 0; i < path_points.size(); i++)
     {
         double distance = (path_points[i].x - query_point.x) * (path_points[i].x - query_point.x) +
                           (path_points[i].y - query_point.y) * (path_points[i].y - query_point.y);
         if (distance < min_distance)
         {
             min_distance = distance;
             nearest_point_index = i;
         }
     }
     std::cout << "-----------FindNearestPoint----------:" << path_points[nearest_point_index].x << "," << path_points[nearest_point_index].y << ",min_distance:" << min_distance << std::endl;
 
     return std::make_pair(nearest_point_index, min_distance);
 }
 
 void PathLoader::LoadRoadFile(const std::string &path)
 {
     // std::cout << "读取路网轨迹文件-----------------------"<< std::endl;
      // 文件名获取
     std::filesystem::path path_(path);
     // 去后缀
     std::string filename = path_.stem().string();
 
     std::ifstream infile(path);
     if (!infile) {
         std::cerr << "File not exists!" << std::endl;
         error_type_ = RoutingFault::FILE_NOT_EXIST;
         return;
     }
 
     // 检查文件内容是否为空
     infile.seekg(0, std::ios::end);
     if (infile.tellg() == 0)
     {
         error_type_ = RoutingFault::FILE_PATH_TOO_SHORT;
         std::cerr << "File is empty!" << std::endl;
         return;
     }
     infile.seekg(0, std::ios::beg); // 将文件指针移回文件开头
 
     std::string line;
     PathPoint previous_end_point; // 上一个文件的终点
     bool has_previous_end_point = false; // 标记是否有上一个文件的终点
     PathPoint current_start_point; // 当前文件的起点
     bool is_first_point = true; // 标记是否是当前文件的第一个点
     std::string previous_filename; // 上一个文件的文件名
     if (!path_points_.empty())
     {
         // 保存当前文件的终点
         previous_end_point = path_points_.back();
         has_previous_end_point = true;
         previous_filename = last_filename_;
     }
     // 保存当前文件的文件名
     last_filename_ = filename;
     while (std::getline(infile, line)) {
         try {
             std::vector<std::string> fields;
             std::string field;
             std::istringstream iss(line);
 
             // 使用逗号分隔符分割每行
             while (std::getline(iss, field, ',')) {
                 fields.push_back(field);
             }
 
             // 检查字段数量是否为5
             if (fields.size() != 5) {
                 throw std::runtime_error("Invalid number of fields in line: " + line);
             }
 
             double x = std::stod(fields[0]);
             double y = std::stod(fields[1]);
             double v = std::stod(fields[2]);
             // double yaw = std::stod(fields[3]);
             // double angle = std::stod(fields[4]);
             // double distance = std::stod(fields[5]);
 
             PathPoint point;
             point.x = x;
             point.y = y;
             point.v = v;
             // point.speed = cruising_speed;
             // point.yaw = yaw;
             // point.angle = angle;
             // point.type = 0;
             path_points_.push_back(point);
             // 保存当前文件的第一个点作为起点
             if (is_first_point) {
                 current_start_point = point;
                 is_first_point = false;
             }
         } catch (const std::exception &e) {
             std::cerr << e.what() << std::endl;
             // valid = false;
             error_type_ = RoutingFault::FILE_FORMAT_ERROR;
             return;
         }
     }
 
     // 检查目标点数量
     if (path_points_.size() < 3) {
         error_type_ = RoutingFault::FILE_PATH_TOO_SHORT;
         std::cerr << "Not Enough Point!" << std::endl;
         return;
     }
 
     // 检查与上一个文件的终点的距离
     if (has_previous_end_point) {
         double distance = CalculateDistance(previous_end_point, current_start_point);
         if (distance > settings_.road_tansition_distance) {
             std::cerr << "相邻路段衔接距离过大，上一路段: " << previous_filename 
                       << " 当前路段: " << filename 
                       << " 相差: " << distance << "米，超过阈值:" << settings_.road_tansition_distance
                       <<"米，请确认路段文件是否合理" << std::endl;
 
             error_type_ = RoutingFault::ADJACENT_SEGMENT_TOO_FAR;
             return;
         }
     }
 }
 
 std::vector<std::vector<Vec2d>> PathLoader::LoadNarrowRoad()
 {
     std::string filename = "traj_files/narrow.txt";
     std::ifstream file(filename);
     std::vector<std::vector<Vec2d>> narrow_roads;
 
     if (!file.is_open())
     {
         std::cerr << "Failed to open narrow.txt: " << filename << std::endl;
         // return false;
     }
     std::string line;
     while (getline(file, line))
     { 
         // 包含最窄处的信息接口----------------------
         std::stringstream ss(line);
         double x1, y1, x2, y2, x3, y3, x4, y4, x5, y5, x6, y6;
         char comma; // 用于读取逗号
         ss >> x1 >> comma >> y1 >> comma >> x2 >> comma >> y2 >> comma >> x3 >> comma >> y3 >>
             comma >> x4 >> comma >> y4 >> comma >> x5 >> comma >> y5 >> comma >> x6 >> comma >> y6;
         if (ss.fail())
         {
         std::cerr << "Failed to parse line: " << line << std::endl;
         break; // 退出并返回 false
         }
         std::vector<Vec2d> points;
         points.emplace_back(Vec2d(x1, y1));
         points.emplace_back(Vec2d(x2, y2));
         points.emplace_back(Vec2d(x3, y3));
         points.emplace_back(Vec2d(x4, y4));
         points.emplace_back(Vec2d(x5, y5));
         points.emplace_back(Vec2d(x6, y6));
         narrow_roads.emplace_back(points);
         //-------------------------------------------------------
     }
     file.close();
 
     return narrow_roads;
 }
 
 // 计算两点之间的距离
 double PathLoader::CalculateDistance(const PathPoint &a, const PathPoint &b)
 {
     return std::sqrt(std::pow(a.x - b.x, 2) + std::pow(a.y - b.y, 2));
 }
 
 // =============== 边界地图实现 ===============
/*void BoundariesLoader::LoadBoundaryFile(const std::string& file_path) {
    std::ifstream file(file_path);
    if (!file.is_open()) {
      //  throw std::runtime_error("无法打开边界文件: " + file_path);
        std::cout << "无法打开边界文件: " << file_path << std::endl;
    }

    boundaries_.clear();
    std::vector<Vec2d> current_polygon;
    
    std::string line;
    while (std::getline(file, line)) {
        // 跳过空行和注释
        if (line.empty() || line[0] == '#') continue;
        
        // 检查多边形结束标记
        if (line == "END") {
            if (!current_polygon.empty()) {
                // 确保多边形闭合
                if (current_polygon.front().x() != current_polygon.back().x() ||
                    current_polygon.front().y() != current_polygon.back().y()) {
                    current_polygon.push_back(current_polygon.front());
                }
                boundaries_.push_back(current_polygon);
                current_polygon.clear();
            }
            continue;
        }
        
        // 解析坐标点
        std::istringstream iss(line);
        double x, y;
        char comma;
        iss >> x >> comma >> y;
        if (!iss.fail()) {
            current_polygon.emplace_back(Vec2d(x, y));
            //  std::cout << "x: " << x << " y: " << y << std::endl;
        }
       std::cout << "current_polygon.size(): " << current_polygon.size() << std::endl;
    }
//boundaries_.push_back(current_polygon);
   // 处理最后一个多边形
    if (!current_polygon.empty()) {
        if (current_polygon.front().x() != current_polygon.back().x() ||
            current_polygon.front().y() != current_polygon.back().y()) {
            current_polygon.push_back(current_polygon.front());
        }
        boundaries_.push_back(current_polygon);
        std::cout << "boundaries_.size(): " << boundaries_.size() << std::endl;
    }
    
    if (boundaries_.empty()) {
     //   throw std::runtime_error("边界文件中未找到有效的多边形");
        std::cout << "边界文件中未找到有效的多边形" << std::endl;
    }
}*/

void BoundariesLoader::LoadBoundaryFile(const std::string& file_path) {
    std::ifstream file(file_path);
    if (!file.is_open()) {
        std::cout << "无法打开边界文件: " << file_path << std::endl;
        return;
    }

    boundaries_.clear();
    std::vector<Vec2d> current_polygon;
    
    std::string line;
    int polygon_count = 0;

    // Trim helper
    auto trim = [](std::string s) {
        if (s.empty()) return s;
        size_t start = s.find_first_not_of(" \t\r\n");
        size_t end = s.find_last_not_of(" \t\r\n");
        return (start == std::string::npos) ? "" : s.substr(start, end - start + 1);
    };

    while (std::getline(file, line)) {
        line = trim(line);

        if (line.empty() || line[0] == '#') continue;

        if (line == "END") {
            if (!current_polygon.empty()) {
                // 闭合多边形
                if (current_polygon.size() >= 3 &&
                    (current_polygon.front().x() != current_polygon.back().x() ||
                     current_polygon.front().y() != current_polygon.back().y())) {
                    current_polygon.push_back(current_polygon.front());
                }
                boundaries_.push_back(current_polygon);
                polygon_count++;
                // std::cout << "多边形 " << polygon_count << " 包含 " << current_polygon.size() << " 个点" << std::endl;
                current_polygon.clear();
            }
            continue;
        }

        // 解析 x,y
        std::istringstream iss(line);
        double x, y;
        char comma;
        if ((iss >> x >> comma >> y) && comma == ',' && !iss.fail()) {
            current_polygon.emplace_back(Vec2d(x, y));
        } else {
            // 尝试无逗号解析
            std::istringstream iss2(line);
            if (iss2 >> x >> y) {
                current_polygon.emplace_back(Vec2d(x, y));
            } else {
                std::cerr << "警告：无法解析坐标: " << line << std::endl;
            }
        }
    }

    // 处理末尾未闭合的多边形
    if (!current_polygon.empty()) {
        if (current_polygon.size() >= 3 &&
            (current_polygon.front().x() != current_polygon.back().x() ||
             current_polygon.front().y() != current_polygon.back().y())) {
            current_polygon.push_back(current_polygon.front());
        }
        boundaries_.push_back(current_polygon);
        polygon_count++;
        // std::cout << "多边形 " << polygon_count << " 包含 " << current_polygon.size() << " 个点" << std::endl;
    }

    // std::cout << "总共加载了 " << boundaries_.size() << " 个多边形" << std::endl;

    if (boundaries_.empty()) {
        std::cout << "边界文件中未找到有效的多边形" << std::endl;
    }
}
/*
void BoundaryMap::LoadBoundaryFile(const std::string& file_path) {
    std::ifstream file(file_path);
    if (!file.is_open()) {
        throw std::runtime_error("无法打开边界文件: " + file_path);
    }

    boundaries_.clear();
    obstacles_.clear();
    std::vector<Vec2d> current_polygon;
    bool is_obstacle = false; // 标记当前多边形是否为障碍物
    
    std::string line;
    while (std::getline(file, line)) {
        // 跳过空行和注释
        if (line.empty() || line[0] == '#') continue;
        
        // 检查多边形类型标记
        if (line == "BOUNDARY") {
            // 开始新的边界
            if (!current_polygon.empty()) {
                closePolygon(current_polygon);
                boundaries_.push_back(current_polygon);
                current_polygon.clear();
            }
            is_obstacle = false;
            continue;
        }
        else if (line == "OBSTACLE") {
            // 开始新的障碍物
            if (!current_polygon.empty()) {
                // 障碍物不需要自动闭合
                obstacles_.push_back(current_polygon);
                current_polygon.clear();
            }
            is_obstacle = true;
            continue;
        }
        else if (line == "END") {
            // 结束当前多边形
            if (!current_polygon.empty()) {
                if (is_obstacle) {
                    // 障碍物保持原样（可能非闭合）
                    obstacles_.push_back(current_polygon);
                } else {
                    // 边界多边形必须闭合
                    closePolygon(current_polygon);
                    boundaries_.push_back(current_polygon);
                }
                current_polygon.clear();
            }
            continue;
        }
        
        // 解析坐标点
        std::istringstream iss(line);
        double x, y;
        if (iss >> x >> y) {
            current_polygon.emplace_back(x, y);
        }
    }
    
    // 处理最后一个多边形
    if (!current_polygon.empty()) {
        if (is_obstacle) {
            obstacles_.push_back(current_polygon);
        } else {
            closePolygon(current_polygon);
            boundaries_.push_back(current_polygon);
        }
    }
    
    if (boundaries_.empty()) {
        throw std::runtime_error("边界文件中未找到有效的边界多边形");
    }
}
*/
 
 } // namespace planning
 } // namespace zpollo
