/**
 * @file map_updater.cpp
 * @brief traj 目录自动扫描、衔接分组与 MarkerArray 发布实现。
 *
 * traj 文件格式（只用前两列 x,y）：
 *   1) 逗号分隔：x, y, [其它列...]     （车道 traj_files/*.txt）
 *   2) 空格分隔：x y                   （装卸区 loadArea/unloadArea 等）
 * 坐标系：与现场 GPS 投影一致，frame_id 固定为 "map"。
 */

#include "map_updater.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <dirent.h>
#include <fstream>
#include <set>
#include <sstream>
#include <sys/stat.h>

namespace map_pkg {
namespace {

const char* const kMarkerTopic = "/paths_markers";

// 路线颜色 RGB(170,219,30)
const float kRouteR = 170.0f / 255.0f;
const float kRouteG = 219.0f / 255.0f;
const float kRouteB = 30.0f / 255.0f;

// 左右边界颜色 RGB(182,173,165)
const float kEdgeR = 182.0f / 255.0f;
const float kEdgeG = 173.0f / 255.0f;
const float kEdgeB = 165.0f / 255.0f;

// 区域（Area/区域）颜色：红色
const float kAreaR = 1.0f;
const float kAreaG = 0.0f;
const float kAreaB = 0.0f;

// 可视化抬升高度，与原 Path 发布保持一致，避免与地面贴合
const double kTrajZ = 2.0;

char toLowerChar(char c)
{
    if (c >= 'A' && c <= 'Z') {
        return static_cast<char>(c - 'A' + 'a');
    }
    return c;
}

std::string toLowerString(const std::string& str)
{
    std::string lower = str;
    std::transform(lower.begin(), lower.end(), lower.begin(), toLowerChar);
    return lower;
}

bool equalsNoCase(const std::string& a, const std::string& b)
{
    if (a.size() != b.size()) {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i) {
        if (toLowerChar(a[i]) != toLowerChar(b[i])) {
            return false;
        }
    }
    return true;
}

bool endsWithNoCase(const std::string& str, const std::string& suffix)
{
    if (str.size() < suffix.size()) {
        return false;
    }
    const size_t offset = str.size() - suffix.size();
    for (size_t i = 0; i < suffix.size(); ++i) {
        if (toLowerChar(str[offset + i]) != toLowerChar(suffix[i])) {
            return false;
        }
    }
    return true;
}

bool containsNoCase(const std::string& str, const std::string& needle)
{
    if (needle.empty()) {
        return false;
    }
    std::string lower_str = str;
    std::string lower_needle = needle;
    std::transform(lower_str.begin(), lower_str.end(), lower_str.begin(), toLowerChar);
    std::transform(lower_needle.begin(), lower_needle.end(), lower_needle.begin(), toLowerChar);
    return lower_str.find(lower_needle) != std::string::npos;
}

double normalizeAngle(double angle)
{
    while (angle > M_PI) {
        angle -= 2.0 * M_PI;
    }
    while (angle < -M_PI) {
        angle += 2.0 * M_PI;
    }
    return angle;
}

}  // namespace

MapUpdater::MapUpdater(ros::NodeHandle& nh)
    : nh_(nh),
      traj_dir_("traj_files"),
      chain_distance_(1.0),
      chain_angle_deg_(10.0),
      route_line_width_(0.3),
      boundary_line_width_(0.3),
      show_file_labels_(true),
      label_text_height_(3.0),
      show_boundary_markers_(true),
      show_boundary_labels_(false),
      generate_missing_boundary_(true),
      planning_ini_("src/planning/config/planning.ini"),
      planning_config_dir_("src/planning/planner/config"),
      default_lane_width_(3.5),
      lane_width_(3.5)
{
    ros::NodeHandle private_nh("~");
    private_nh.param<std::string>("traj_dir", traj_dir_, traj_dir_);
    private_nh.param<double>("chain_distance", chain_distance_, chain_distance_);
    private_nh.param<double>("chain_angle_deg", chain_angle_deg_, chain_angle_deg_);
    private_nh.param<double>("route_line_width", route_line_width_, route_line_width_);
    private_nh.param<double>("boundary_line_width", boundary_line_width_, boundary_line_width_);
    private_nh.param<bool>("show_file_labels", show_file_labels_, show_file_labels_);
    private_nh.param<double>("label_text_height", label_text_height_, label_text_height_);
    private_nh.param<bool>("show_boundary_markers",
                           show_boundary_markers_, show_boundary_markers_);
    private_nh.param<bool>("show_boundary_labels",
                           show_boundary_labels_, show_boundary_labels_);
    private_nh.param<bool>("generate_missing_boundary",
                           generate_missing_boundary_, generate_missing_boundary_);
    private_nh.param<std::string>("planning_ini", planning_ini_, planning_ini_);
    private_nh.param<std::string>("planning_config_dir",
                                  planning_config_dir_, planning_config_dir_);
    private_nh.param<double>("default_lane_width", default_lane_width_, default_lane_width_);

    ROS_INFO("left/right boundary markers: %s, boundary labels: %s",
             show_boundary_markers_ ? "on" : "off",
             show_boundary_labels_ ? "on" : "off");

    // 只读取规划配置，获取生成边界用的车道宽度（不修改任何配置文件）
    double configured_width = 0.0;
    std::string width_source;
    if (readConfiguredLaneWidth(configured_width, width_source)) {
        lane_width_ = configured_width;
        ROS_INFO("lane width for generated boundary: %.3f m (%s)",
                 lane_width_, width_source.c_str());
    } else {
        lane_width_ = default_lane_width_;
        ROS_WARN("cannot read FLAGS_default_reference_line_width, using default %.3f m",
                 lane_width_);
    }
    // 记录规划配置签名，运行中修改 planning.ini / configs_*.yaml 会自动重新读取
    config_signature_ = planningConfigSignature();

    // latched：GUI 后启动也能收到最后一次 MarkerArray
    marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>(kMarkerTopic, 1, true);

    std::vector<DirEntry> entries;
    if (!listTxtFiles(traj_dir_, entries)) {
        ROS_ERROR("traj dir not found: %s", traj_dir_.c_str());
        return;
    }

    last_signature_ = signatureOf(entries);
    reload(entries);
}

bool MapUpdater::listTxtFiles(const std::string& dir, std::vector<DirEntry>& entries)
{
    entries.clear();

    DIR* dir_handle = opendir(dir.c_str());
    if (dir_handle == NULL) {
        return false;
    }

    const bool need_slash = !dir.empty() && dir[dir.size() - 1] != '/';
    struct dirent* ent = NULL;
    while ((ent = readdir(dir_handle)) != NULL) {
        const std::string name(ent->d_name);
        if (name == "." || name == "..") {
            continue;
        }
        if (!endsWithNoCase(name, ".txt")) {
            continue;
        }

        const std::string path = dir + (need_slash ? "/" : "") + name;
        struct stat st;
        if (stat(path.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) {
            continue;
        }

        DirEntry entry;
        entry.name = name;
        entry.path = path;
        entry.mtime_ns = static_cast<long long>(st.st_mtim.tv_sec) * 1000000000LL +
                         static_cast<long long>(st.st_mtim.tv_nsec);
        entry.size = static_cast<long long>(st.st_size);
        entries.push_back(entry);
    }
    closedir(dir_handle);

    std::sort(entries.begin(), entries.end(),
              [](const DirEntry& a, const DirEntry& b) { return a.name < b.name; });
    return true;
}

std::string MapUpdater::signatureOf(const std::vector<DirEntry>& entries)
{
    std::ostringstream oss;
    for (const DirEntry& entry : entries) {
        oss << entry.name << '|' << entry.mtime_ns << '|' << entry.size << '\n';
    }
    return oss.str();
}

bool MapUpdater::parseFile(const std::string& path, std::vector<Point>& points)
{
    points.clear();

    std::ifstream file(path.c_str());
    if (!file.is_open()) {
        ROS_WARN("Unable to open traj file: %s", path.c_str());
        return false;
    }

    std::string line;
    while (std::getline(file, line)) {
        // 兼容逗号分隔与空格 / 制表符分隔
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream iss(line);
        Point point;
        if (!(iss >> point.x >> point.y)) {
            continue;
        }
        points.push_back(point);
    }
    file.close();

    // 至少两个有效点才能计算航向、画线
    return points.size() >= 2;
}

bool MapUpdater::computeHeadings(const std::vector<Point>& points,
                                 double& start_heading, double& end_heading)
{
    if (points.size() < 2) {
        return false;
    }

    // 首段航向：从首点出发，找第一个不重合的点
    bool found_start = false;
    const Point& first = points.front();
    for (size_t i = 1; i < points.size(); ++i) {
        const double dx = points[i].x - first.x;
        const double dy = points[i].y - first.y;
        if (std::hypot(dx, dy) > 1e-6) {
            start_heading = std::atan2(dy, dx);
            found_start = true;
            break;
        }
    }
    if (!found_start) {
        return false;
    }

    // 末段航向：指向末点，找最后一个不重合的点
    bool found_end = false;
    const Point& last = points.back();
    for (size_t i = points.size() - 1; i > 0; --i) {
        const double dx = last.x - points[i - 1].x;
        const double dy = last.y - points[i - 1].y;
        if (std::hypot(dx, dy) > 1e-6) {
            end_heading = std::atan2(dy, dx);
            found_end = true;
            break;
        }
    }
    return found_end;
}

MapUpdater::FileClass MapUpdater::classify(const std::string& filename)
{
    std::string stem = filename;
    if (endsWithNoCase(stem, ".txt")) {
        stem.erase(stem.size() - 4);
    }

    // 路线对应的左右边界：文件名以 Left / Right 结尾。
    // Left 与 Right 分开成类，衔接待只会在同侧之间发生，避免跨车道折线。
    if (endsWithNoCase(stem, "left")) {
        return BOUNDARY_LEFT;
    }
    if (endsWithNoCase(stem, "right")) {
        return BOUNDARY_RIGHT;
    }
    // 区域文件（loadArea / unloadArea / sandArea / parkingArea / 区域...）也按边界显示
    if (containsNoCase(stem, "area") || stem.find("区域") != std::string::npos) {
        return BOUNDARY_AREA;
    }
    return ROUTE;
}

std::string MapUpdater::trim(const std::string& str)
{
    size_t begin = 0;
    size_t end = str.size();
    while (begin < end && std::isspace(static_cast<unsigned char>(str[begin]))) {
        ++begin;
    }
    while (end > begin && std::isspace(static_cast<unsigned char>(str[end - 1]))) {
        --end;
    }
    return str.substr(begin, end - begin);
}

std::string MapUpdater::readIniValue(const std::string& path,
                                     const std::string& section,
                                     const std::string& key)
{
    std::ifstream file(path.c_str());
    if (!file.is_open()) {
        return "";
    }

    std::string line;
    std::string current_section;
    while (std::getline(file, line)) {
        const size_t comment_pos = line.find_first_of("#;");
        if (comment_pos != std::string::npos) {
            line.erase(comment_pos);
        }
        line = trim(line);
        if (line.empty()) {
            continue;
        }
        if (line[0] == '[') {
            const size_t close_pos = line.find(']');
            if (close_pos != std::string::npos) {
                current_section = trim(line.substr(1, close_pos - 1));
            }
            continue;
        }
        if (!equalsNoCase(current_section, section)) {
            continue;
        }
        const size_t equal_pos = line.find('=');
        if (equal_pos == std::string::npos) {
            continue;
        }
        if (!equalsNoCase(trim(line.substr(0, equal_pos)), key)) {
            continue;
        }
        return trim(line.substr(equal_pos + 1));
    }
    return "";
}

bool MapUpdater::readYamlDouble(const std::string& path,
                                const std::string& key,
                                double& value)
{
    std::ifstream file(path.c_str());
    if (!file.is_open()) {
        return false;
    }

    std::string line;
    while (std::getline(file, line)) {
        const size_t comment_pos = line.find('#');
        if (comment_pos != std::string::npos) {
            line.erase(comment_pos);
        }
        const size_t colon_pos = line.find(':');
        if (colon_pos == std::string::npos) {
            continue;
        }
        if (trim(line.substr(0, colon_pos)) != key) {
            continue;
        }

        const std::string value_str = trim(line.substr(colon_pos + 1));
        char* end = NULL;
        const double parsed = std::strtod(value_str.c_str(), &end);
        if (end == value_str.c_str()) {
            return false;
        }
        while (*end != '\0' && std::isspace(static_cast<unsigned char>(*end))) {
            ++end;
        }
        if (*end != '\0') {
            return false;
        }
        value = parsed;
        return true;
    }
    return false;
}

std::string MapUpdater::resolveVehicleType(std::string& source) const
{
    const char* env_type = std::getenv("PLANNING_VEHICLE_TYPE");
    if (env_type != NULL && env_type[0] != '\0') {
        source = "env PLANNING_VEHICLE_TYPE";
        return std::string(env_type);
    }

    const std::string vehicle_type = readIniValue(planning_ini_, "vehicle", "type");
    if (!vehicle_type.empty()) {
        source = planning_ini_ + " [vehicle] type";
        return vehicle_type;
    }

    source = "default (planning.ini not readable)";
    return "truck";
}

bool MapUpdater::readConfiguredLaneWidth(double& width, std::string& source) const
{
    const std::string key = "FLAGS_default_reference_line_width";

    std::string type_source;
    const std::string vehicle_type = resolveVehicleType(type_source);
    const std::string profile =
        planning_config_dir_ + "/configs_" + vehicle_type + ".yaml";
    if (readYamlDouble(profile, key, width)) {
        source = "type=" + vehicle_type + " (" + type_source + "), file=" + profile;
        return true;
    }

    // 与 planning 的 Config.cpp 保持一致：回退 118EV 舍弗勒配置
    const std::string fallback =
        planning_config_dir_ + "/configs_truck_118ev_schaeffler.yaml";
    if (readYamlDouble(fallback, key, width)) {
        source = "type=" + vehicle_type + " profile unreadable, fallback file=" + fallback;
        return true;
    }
    return false;
}

std::string MapUpdater::fileStatSignature(const std::string& path)
{
    struct stat st;
    if (stat(path.c_str(), &st) != 0) {
        return path + "|missing";
    }
    const long long mtime_ns =
        static_cast<long long>(st.st_mtim.tv_sec) * 1000000000LL +
        static_cast<long long>(st.st_mtim.tv_nsec);
    std::ostringstream oss;
    oss << path << '|' << mtime_ns << '|' << static_cast<long long>(st.st_size);
    return oss.str();
}

std::string MapUpdater::planningConfigSignature() const
{
    std::string type_source;
    const std::string vehicle_type = resolveVehicleType(type_source);
    std::ostringstream oss;
    oss << fileStatSignature(planning_ini_) << ';'
        << fileStatSignature(planning_config_dir_ + "/configs_" + vehicle_type + ".yaml")
        << ';'
        << fileStatSignature(planning_config_dir_ + "/configs_truck_118ev_schaeffler.yaml");
    return oss.str();
}

std::vector<MapUpdater::Point> MapUpdater::offsetPolyline(
    const std::vector<Point>& points, double offset)
{
    std::vector<Point> shifted_points;
    if (points.empty()) {
        return shifted_points;
    }
    shifted_points.reserve(points.size());

    // 左法向为 (-dy, dx)；offset > 0 向左，offset < 0 向右
    double last_normal_x = 0.0;
    double last_normal_y = 1.0;

    for (size_t i = 0; i < points.size(); ++i) {
        double dx = 0.0;
        double dy = 0.0;
        if (i == 0) {
            dx = points[1].x - points[0].x;
            dy = points[1].y - points[0].y;
        } else if (i + 1 == points.size()) {
            dx = points[i].x - points[i - 1].x;
            dy = points[i].y - points[i - 1].y;
        } else {
            // 中心差分，转折处更平滑
            dx = points[i + 1].x - points[i - 1].x;
            dy = points[i + 1].y - points[i - 1].y;
        }

        const double length = std::hypot(dx, dy);
        if (length > 1e-9) {
            last_normal_x = -dy / length;
            last_normal_y = dx / length;
        }

        Point shifted;
        shifted.x = points[i].x + offset * last_normal_x;
        shifted.y = points[i].y + offset * last_normal_y;
        shifted_points.push_back(shifted);
    }
    return shifted_points;
}

void MapUpdater::generateMissingBoundaries()
{
    // 左右边界线关闭时不生成，避免无意义的计算和日志
    if (!show_boundary_markers_ || !generate_missing_boundary_) {
        return;
    }
    if (lane_width_ <= 0.0) {
        ROS_WARN("skip generated boundaries: invalid lane width %.3f", lane_width_);
        return;
    }

    // 已有边界文件名（去扩展名、转小写），用于判断路线是否已有同名 Left/Right
    std::set<std::string> boundary_stems;
    for (const TrajFile& file : files_) {
        if (!isBoundaryClass(file.cls)) {
            continue;
        }
        std::string stem = file.name;
        if (endsWithNoCase(stem, ".txt")) {
            stem.erase(stem.size() - 4);
        }
        boundary_stems.insert(toLowerString(stem));
    }

    const double half_width = 0.5 * lane_width_;
    std::vector<TrajFile> generated_files;

    for (const TrajFile& file : files_) {
        if (file.cls != ROUTE) {
            continue;
        }

        std::string stem = file.name;
        if (endsWithNoCase(stem, ".txt")) {
            stem.erase(stem.size() - 4);
        }
        const std::string lower_stem = toLowerString(stem);

        struct SideSpec {
            const char* match_suffix;  ///< 匹配用后缀（小写）
            const char* file_suffix;   ///< 生成文件名后缀
            const char* label;         ///< 日志名称
            double offset;             ///< >0 左，<0 右
            FileClass cls;             ///< 生成边界的类别
        };
        const SideSpec sides[2] = {
            {"_left", "_Left", "left", half_width, BOUNDARY_LEFT},
            {"_right", "_Right", "right", -half_width, BOUNDARY_RIGHT},
        };

        for (const SideSpec& side : sides) {
            // 单侧补齐：只生成缺失的那一侧
            if (boundary_stems.count(lower_stem + side.match_suffix) > 0) {
                continue;
            }

            TrajFile boundary;
            boundary.name = stem + side.file_suffix + ".txt";  // 仅内存使用，不落盘
            boundary.cls = side.cls;
            boundary.synthetic = true;
            boundary.points = offsetPolyline(file.points, side.offset);
            if (boundary.points.size() < 2 ||
                !computeHeadings(boundary.points,
                                 boundary.start_heading, boundary.end_heading)) {
                ROS_WARN("failed to generate %s boundary for %s",
                         side.label, file.name.c_str());
                continue;
            }

            generated_files.push_back(boundary);
            boundary_stems.insert(lower_stem + side.match_suffix);
            ROS_INFO("generated %s boundary for %s: lane_width=%.2f m, offset=%.2f m",
                     side.label, file.name.c_str(), lane_width_, side.offset);
        }
    }

    if (generated_files.empty()) {
        return;
    }

    files_.insert(files_.end(), generated_files.begin(), generated_files.end());
    std::sort(files_.begin(), files_.end(),
              [](const TrajFile& a, const TrajFile& b) { return a.name < b.name; });
}

void MapUpdater::reload(const std::vector<DirEntry>& entries)
{
    files_.clear();
    chains_.clear();

    for (const DirEntry& entry : entries) {
        TrajFile file;
        file.name = entry.name;
        file.path = entry.path;
        file.cls = classify(entry.name);

        if (!parseFile(entry.path, file.points)) {
            ROS_WARN("Skip traj file (need >= 2 valid points): %s", entry.path.c_str());
            continue;
        }
        if (!computeHeadings(file.points, file.start_heading, file.end_heading)) {
            ROS_WARN("Skip traj file (all points are identical): %s", entry.path.c_str());
            continue;
        }
        files_.push_back(file);
    }

    // 为缺少同名 Left/Right 的路线文件生成边界；仅在内存中，不修改任何文件
    generateMissingBoundaries();

    chains_ = buildChains();

    size_t route_chains = 0;
    size_t boundary_chains = 0;
    size_t generated_files = 0;
    for (const TrajFile& file : files_) {
        if (file.synthetic) {
            ++generated_files;
        }
    }
    for (const std::vector<size_t>& chain : chains_) {
        if (chain.empty()) {
            continue;
        }
        if (isBoundaryClass(files_[chain.front()].cls)) {
            ++boundary_chains;
        } else {
            ++route_chains;
        }
    }

    ROS_INFO("traj scan: dir=%s files=%zu (generated=%zu) chains=%zu (route=%zu boundary=%zu)",
             traj_dir_.c_str(), files_.size(), generated_files, chains_.size(),
             route_chains, boundary_chains);

    for (const std::vector<size_t>& chain : chains_) {
        if (chain.empty()) {
            continue;
        }
        std::string desc;
        size_t point_count = 0;
        for (size_t index : chain) {
            if (!desc.empty()) {
                desc += " -> ";
            }
            desc += files_[index].name;
            if (files_[index].synthetic) {
                desc += "[gen]";
            }
            point_count += files_[index].points.size();
        }
        ROS_INFO("  %s chain (%zu files, %zu pts): %s",
                 isBoundaryClass(files_[chain.front()].cls) ? "boundary" : "route",
                 chain.size(), point_count, desc.c_str());
    }
}

std::vector<std::vector<size_t>> MapUpdater::buildChains() const
{
    const size_t file_count = files_.size();
    std::vector<int> successor(file_count, -1);

    const double max_distance = chain_distance_;
    const double max_angle = chain_angle_deg_ * M_PI / 180.0;

    // 为每个文件选择最合适的后继：末点->首点距离最近、且航向差最小
    for (size_t i = 0; i < file_count; ++i) {
        int best = -1;
        double best_distance = 0.0;
        double best_angle = 0.0;

        for (size_t j = 0; j < file_count; ++j) {
            if (i == j) {
                continue;
            }
            // 路线只与路线衔接，边界只与边界衔接
            if (files_[i].cls != files_[j].cls) {
                continue;
            }

            const Point& end = files_[i].points.back();
            const Point& start = files_[j].points.front();
            const double distance = std::hypot(end.x - start.x, end.y - start.y);
            if (distance >= max_distance) {
                continue;
            }

            const double angle = std::fabs(
                normalizeAngle(files_[i].end_heading - files_[j].start_heading));
            if (angle >= max_angle) {
                continue;
            }

            if (best < 0 || distance < best_distance - 1e-9 ||
                (std::fabs(distance - best_distance) <= 1e-9 && angle < best_angle)) {
                best = static_cast<int>(j);
                best_distance = distance;
                best_angle = angle;
            }
        }
        successor[i] = best;
    }

    std::vector<bool> has_predecessor(file_count, false);
    for (size_t i = 0; i < file_count; ++i) {
        if (successor[i] >= 0) {
            has_predecessor[static_cast<size_t>(successor[i])] = true;
        }
    }

    std::vector<std::vector<size_t>> chains;
    std::vector<bool> used(file_count, false);

    // 从没有前驱的文件开始走链；循环 / 分叉剩下的文件再各自起链
    auto walk_chain = [&](size_t start) {
        std::vector<size_t> chain;
        size_t current = start;
        while (!used[current]) {
            used[current] = true;
            chain.push_back(current);
            const int next = successor[current];
            if (next < 0) {
                break;
            }
            current = static_cast<size_t>(next);
        }
        chains.push_back(chain);
    };

    for (size_t i = 0; i < file_count; ++i) {
        if (!has_predecessor[i]) {
            walk_chain(i);
        }
    }
    for (size_t i = 0; i < file_count; ++i) {
        if (!used[i]) {
            walk_chain(i);
        }
    }

    return chains;
}

void MapUpdater::publishMarkers() const
{
    visualization_msgs::MarkerArray markers;
    const ros::Time stamp = ros::Time::now();

    // 先发 DELETEALL：去掉上一次 / 上一次运行残留的 Marker
    visualization_msgs::Marker clear_marker;
    clear_marker.header.frame_id = "map";
    clear_marker.header.stamp = stamp;
    clear_marker.ns = "traj";
    clear_marker.id = 0;
    clear_marker.action = visualization_msgs::Marker::DELETEALL;
    markers.markers.push_back(clear_marker);

    // 先画边界，再画路线，路线显示在边界上层
    for (int pass = 0; pass < 2; ++pass) {
        const bool boundary_pass = (pass == 0);
        int marker_id = 0;

        for (const std::vector<size_t>& chain : chains_) {
            if (chain.empty()) {
                continue;
            }
            const bool is_boundary = isBoundaryClass(files_[chain.front()].cls);
            if (is_boundary != boundary_pass) {
                continue;
            }
            // 可选关闭左右边界线（默认开启）；区域（Area）始终显示
            if (!show_boundary_markers_ &&
                isLeftRightBoundary(files_[chain.front()].cls)) {
                continue;
            }

            visualization_msgs::Marker marker;
            marker.header.frame_id = "map";
            marker.header.stamp = stamp;
            marker.ns = is_boundary ? "traj_boundary" : "traj_route";
            marker.id = marker_id++;
            marker.type = visualization_msgs::Marker::LINE_STRIP;
            marker.action = visualization_msgs::Marker::ADD;
            marker.pose.orientation.w = 1.0;
            marker.scale.x = is_boundary ? boundary_line_width_ : route_line_width_;
            marker.color.a = 1.0f;
            if (files_[chain.front()].cls == BOUNDARY_AREA) {
                // 区域文件保持红色
                marker.color.r = kAreaR;
                marker.color.g = kAreaG;
                marker.color.b = kAreaB;
            } else if (is_boundary) {
                // 左右边界 RGB(182,173,165)
                marker.color.r = kEdgeR;
                marker.color.g = kEdgeG;
                marker.color.b = kEdgeB;
            } else {
                marker.color.r = kRouteR;
                marker.color.g = kRouteG;
                marker.color.b = kRouteB;
            }

            size_t total_points = 0;
            for (size_t index : chain) {
                total_points += files_[index].points.size();
            }
            marker.points.reserve(total_points);

            for (size_t index : chain) {
                for (const Point& point : files_[index].points) {
                    geometry_msgs::Point marker_point;
                    marker_point.x = point.x;
                    marker_point.y = point.y;
                    marker_point.z = kTrajZ;
                    marker.points.push_back(marker_point);
                }
            }

            if (marker.points.size() >= 2) {
                markers.markers.push_back(marker);
            }
        }
    }

    // 每个 txt 文件一个文件名标号（含自动生成的边界），颜色与路线一致。
    // 路线标在 1/2 处，左右边界分别标在 1/3、2/3 处，减少相互遮挡。
    if (show_file_labels_) {
        int label_id = 0;
        for (const TrajFile& file : files_) {
            if (file.points.empty()) {
                continue;
            }
            // 默认隐藏左右边界的文件名标号，边界线本身仍正常显示
            if (!show_boundary_labels_ && isLeftRightBoundary(file.cls)) {
                continue;
            }

            size_t anchor_index = file.points.size() / 2;
            if (file.cls == BOUNDARY_LEFT) {
                anchor_index = file.points.size() / 3;
            } else if (file.cls == BOUNDARY_RIGHT) {
                anchor_index = file.points.size() * 2 / 3;
            }
            if (anchor_index >= file.points.size()) {
                anchor_index = file.points.size() - 1;
            }
            const Point& anchor = file.points[anchor_index];

            // 标签不再压在路线中心：按锚点处切向求法向，横向偏移到车道边外侧。
            // 路线标签统一偏右；左右边界标签分别向各自外侧偏，避免挡住路线。
            const size_t prev_index =
                (anchor_index > 0) ? (anchor_index - 1) : anchor_index;
            const size_t next_index =
                (anchor_index + 1 < file.points.size()) ? (anchor_index + 1)
                                                        : anchor_index;
            double tangent_x =
                file.points[next_index].x - file.points[prev_index].x;
            double tangent_y =
                file.points[next_index].y - file.points[prev_index].y;
            const double tangent_len = std::hypot(tangent_x, tangent_y);
            if (tangent_len > 1e-6) {
                tangent_x /= tangent_len;
                tangent_y /= tangent_len;
            } else {
                tangent_x = 1.0;
                tangent_y = 0.0;
            }

            double normal_x = tangent_y;   // 路线右侧法向
            double normal_y = -tangent_x;
            if (file.cls == BOUNDARY_LEFT) {
                // 左边界标签继续向左偏（外侧）
                normal_x = -tangent_y;
                normal_y = tangent_x;
            }
            const double lane_edge_offset =
                0.5 * std::max(lane_width_, 1.0) + 1.0;

            visualization_msgs::Marker label;
            label.header.frame_id = "map";
            label.header.stamp = stamp;
            label.ns = "traj_label";
            label.id = label_id++;
            label.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
            label.action = visualization_msgs::Marker::ADD;
            label.pose.position.x = anchor.x + normal_x * lane_edge_offset;
            label.pose.position.y = anchor.y + normal_y * lane_edge_offset;
            label.pose.position.z = kTrajZ + 2.0;
            label.pose.orientation.w = 1.0;
            label.scale.x = label_text_height_;
            label.scale.y = label_text_height_;
            label.scale.z = label_text_height_;
            label.color.r = kRouteR;
            label.color.g = kRouteG;
            label.color.b = kRouteB;
            label.color.a = 1.0f;

            std::string label_text = file.name;
            if (endsWithNoCase(label_text, ".txt")) {
                label_text.erase(label_text.size() - 4);
            }
            if (file.synthetic) {
                label_text += "[gen]";
            }
            label.text = label_text;
            markers.markers.push_back(label);
        }
    }

    marker_pub_.publish(markers);
}

void MapUpdater::publishTrajectories()
{
    publishMarkers();
}

void MapUpdater::run()
{
    ros::Rate rate(1.0);
    ROS_INFO("MapUpdater watch loop started (1 Hz): %s", traj_dir_.c_str());

    while (ros::ok()) {
        // 1) 规划配置（planning.ini / configs_*.yaml）变化：重新读取车道宽度并重建边界
        const std::string config_signature = planningConfigSignature();
        if (config_signature != config_signature_) {
            config_signature_ = config_signature;

            double new_width = 0.0;
            std::string width_source;
            if (readConfiguredLaneWidth(new_width, width_source)) {
                if (std::fabs(new_width - lane_width_) > 1e-9) {
                    ROS_INFO("planning config changed: lane width %.3f -> %.3f m (%s)",
                             lane_width_, new_width, width_source.c_str());
                    lane_width_ = new_width;

                    std::vector<DirEntry> entries;
                    if (listTxtFiles(traj_dir_, entries)) {
                        last_signature_ = signatureOf(entries);
                        reload(entries);
                        publishMarkers();
                    }
                } else {
                    ROS_INFO("planning config changed, lane width unchanged (%.3f m)",
                             lane_width_);
                }
            } else {
                ROS_WARN("planning config changed but lane width unreadable, keep %.3f m",
                         lane_width_);
            }
        }

        // 2) traj 目录变化（新增/删除/修改）：重新扫描并刷新显示
        std::vector<DirEntry> entries;
        if (!listTxtFiles(traj_dir_, entries)) {
            ROS_WARN_THROTTLE(10.0, "traj dir not found: %s", traj_dir_.c_str());
        } else {
            const std::string signature = signatureOf(entries);
            if (signature != last_signature_) {
                last_signature_ = signature;
                ROS_INFO("traj dir changed, reloading: %s", traj_dir_.c_str());
                reload(entries);
                publishMarkers();
            }
        }
        rate.sleep();
    }
}

}  // namespace map_pkg
