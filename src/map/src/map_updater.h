#ifndef MAP_MAP_UPDATER_H
#define MAP_MAP_UPDATER_H

/**
 * @file map_updater.h
 * @brief 自动扫描 traj 目录、按衔接关系分组，并以 MarkerArray 发布轨迹。
 *
 * 不再依赖 path_config.txt。启动时扫描 traj_dir（默认 traj_files）一级目录
 * 下的全部 *.txt，按以下规则自动分组并显示：
 *
 *   1. 分类：
 *        - 文件名（去掉 .txt）以 Left / Right 结尾 -> 左右边界，
 *          RGB(182,173,165) 显示；含 Area / 区域 -> 区域边界，红色显示。
 *          Left / Right / Area 各自独立成类，互不衔接，避免跨车道折线
 *        - 其余 -> 路线，RGB(170,219,30) 显示
 *   2. 衔接：文件 A 的末点与文件 B 的首点距离 < chain_distance（默认 1 m），
 *      且 A 末段航向与 B 首段航向夹角 < chain_angle_deg（默认 10 deg），
 *      则 A 衔接到 B。航向由文件自身最后两点 / 前两点计算。
 *      只有同类别文件（路线↔路线、边界↔边界）才会衔接。
 *   3. 所有衔接在一起的文件组成一条线路；没有衔接关系的文件各自独立成线，
 *      不会把不相关的文件硬连成一条线（避免折线）。
 *   4. 路线文件 X.txt 若缺少同名的 X_Left.txt / X_Right.txt，则按路线点的
 *      切向航向向左右法向各偏移半个车道宽度，自动生成对应边界（仅内存）。
 *      车道宽度读取规划配置：planning.ini 的 [vehicle] type ->
 *      configs_<type>.yaml 的 FLAGS_default_reference_line_width（左右各半宽）。
 *   5. 发布：每条线路一个 visualization_msgs::Marker(LINE_STRIP)，
 *      发布到 /paths_markers（GUI 已有的 MarkerArray 显示项），latched。
 *   6. run() 每秒检查目录 / 文件变化（新增、删除、修改）；同时监控
 *      planning.ini 与 configs_*.yaml 的修改时间，配置变更后重新读取车道
 *      宽度并重建自动边界。全部自动生效，无需重启节点。
 *   7. 路线和区域文件在折线上方显示文件名标号（TEXT_VIEW_FACING），颜色
 *      RGB(170,219,30)，高度由 label_text_height 控制；Left/Right 标号
 *      由 show_boundary_labels 单独控制，默认关闭。
 *
 * 参数（节点私有命名空间 ~）：
 *   traj_dir                 轨迹目录（相对 cwd），默认 "traj_files"
 *   chain_distance           衔接距离阈值，单位 m，默认 1.0
 *   chain_angle_deg          衔接航向阈值，单位 deg，默认 10.0
 *   route_line_width         路线线宽，单位 m，默认 0.3
 *   boundary_line_width      边界线宽，单位 m，默认 0.3
 *   show_file_labels         是否显示每个 txt 的文件名标号，默认 true
 *   label_text_height        标号文字高度，单位 m，默认 3.0
 *   show_boundary_markers    是否显示 Left/Right 左右边界线，默认 true
 *   show_boundary_labels     是否显示 Left/Right 边界的文件名标号，默认 false
 *   generate_missing_boundary 是否自动生成缺失的左右边界，默认 true
 *   planning_ini             规划车型配置，默认 "src/planning/config/planning.ini"
 *   planning_config_dir      规划车型配置目录，默认 "src/planning/planner/config"
 *   default_lane_width       读不到规划配置时的车道宽度，单位 m，默认 3.5
 */

#include <string>
#include <vector>

#include <ros/ros.h>
#include <visualization_msgs/MarkerArray.h>

namespace map_pkg {

class MapUpdater {
public:
    /**
     * @param nh ROS 句柄；参数从节点私有命名空间 ~ 读取
     */
    explicit MapUpdater(ros::NodeHandle& nh);

    /** 发布当前已加载的轨迹（latched）；没有文件时只发 DELETEALL 清空显示 */
    void publishTrajectories();

    /**
     * 周期检查 traj_dir 变化，有变化时重新扫描并发布。
     * 阻塞直到 ros::ok() 为 false。
     */
    void run();

private:
    struct Point {
        double x;
        double y;
    };

    enum FileClass {
        ROUTE = 0,           ///< 路线，RGB(170,219,30)
        BOUNDARY_LEFT = 1,   ///< 路线左侧边界，红色
        BOUNDARY_RIGHT = 2,  ///< 路线右侧边界，红色
        BOUNDARY_AREA = 3    ///< 区域/其他边界，红色
    };

    /** 是否为边界类（Left / Right / Area） */
    static bool isBoundaryClass(FileClass cls) { return cls != ROUTE; }

    /** 是否为左右边界类（Left / Right） */
    static bool isLeftRightBoundary(FileClass cls) {
        return cls == BOUNDARY_LEFT || cls == BOUNDARY_RIGHT;
    }

    struct TrajFile {
        std::string name;            ///< 文件名（不含目录）
        std::string path;            ///< 完整路径
        FileClass cls = ROUTE;       ///< 分类
        std::vector<Point> points;   ///< 路点（前两列）
        double start_heading = 0.0;  ///< 首段航向，单位 rad
        double end_heading = 0.0;    ///< 末段航向，单位 rad
        bool synthetic = false;      ///< true=由路线自动扩展生成的边界（不落盘）
    };

    struct DirEntry {
        std::string name;
        std::string path;
        long long mtime_ns = 0;  ///< 修改时间（纳秒）
        long long size = 0;      ///< 文件大小
    };

    /** 列出一级目录下全部 *.txt（按文件名排序） */
    static bool listTxtFiles(const std::string& dir, std::vector<DirEntry>& entries);

    /** 目录签名：文件名 + 修改时间 + 大小，用于检测目录变化 */
    static std::string signatureOf(const std::vector<DirEntry>& entries);

    /** 解析一个 traj 文件的前两列坐标（逗号或空格分隔） */
    static bool parseFile(const std::string& path, std::vector<Point>& points);

    /** 计算首段 / 末段航向；点不足或点重合时返回 false */
    static bool computeHeadings(const std::vector<Point>& points,
                                double& start_heading, double& end_heading);

    /**
     * 文件分类：
     *   Left 结尾 -> BOUNDARY_LEFT；Right 结尾 -> BOUNDARY_RIGHT；
     *   含 Area/区域 -> BOUNDARY_AREA；其余 -> ROUTE。
     * 衔接时只有完全相同的分类才会相连，避免 Left/Right 跨车道连线。
     */
    static FileClass classify(const std::string& filename);

    /**
     * 为缺少同名 Left/Right 边界的路线文件生成边界点（仅在内存中，不写文件）。
     * 偏移方向为路线点切向的左右法向，距离为 lane_width_ / 2。
     */
    void generateMissingBoundaries();

    /** 按切向法向偏移折线：offset > 0 为左侧，offset < 0 为右侧 */
    static std::vector<Point> offsetPolyline(const std::vector<Point>& points, double offset);

    /**
     * 解析车型：环境变量 PLANNING_VEHICLE_TYPE 优先，其次 planning_ini 的
     * [vehicle] type；source 返回实际来源描述。
     */
    std::string resolveVehicleType(std::string& source) const;

    /**
     * 读取规划配置中的 FLAGS_default_reference_line_width。
     * 先读 planning_config_dir/configs_<type>.yaml，失败回退
     * configs_truck_118ev_schaeffler.yaml；都读不到返回 false。
     */
    bool readConfiguredLaneWidth(double& width, std::string& source) const;

    /** planning.ini + 当前车型 yaml + 回退 yaml 的文件签名，用于检测配置修改 */
    std::string planningConfigSignature() const;

    /** 单文件签名：路径 + 修改时间 + 大小；文件不存在时返回 "missing" */
    static std::string fileStatSignature(const std::string& path);

    /** 读取 INI 文件中 [section] 下 key 的值（只读） */
    static std::string readIniValue(const std::string& path,
                                    const std::string& section,
                                    const std::string& key);

    /** 读取 YAML 文件中某个键的 double 值（简单行解析，只读） */
    static bool readYamlDouble(const std::string& path,
                               const std::string& key,
                               double& value);

    /** 去掉首尾空白 */
    static std::string trim(const std::string& str);

    /** 扫描并解析目录，建立衔接链 */
    void reload(const std::vector<DirEntry>& entries);

    /** 按衔接关系生成链；返回每条链内的文件下标 */
    std::vector<std::vector<size_t>> buildChains() const;

    /** 发布 MarkerArray 到 /paths_markers */
    void publishMarkers() const;

    ros::NodeHandle& nh_;
    ros::Publisher marker_pub_;

    std::string traj_dir_;
    double chain_distance_;
    double chain_angle_deg_;
    double route_line_width_;
    double boundary_line_width_;

    bool show_file_labels_;
    double label_text_height_;
    bool show_boundary_markers_;
    bool show_boundary_labels_;
    bool generate_missing_boundary_;
    std::string planning_ini_;
    std::string planning_config_dir_;
    double default_lane_width_;
    double lane_width_;
    std::string config_signature_;

    std::vector<TrajFile> files_;
    std::vector<std::vector<size_t>> chains_;
    std::string last_signature_;
};

}  // namespace map_pkg

#endif  // MAP_MAP_UPDATER_H
