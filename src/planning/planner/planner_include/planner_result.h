#ifndef PLANNER_RESULT_H
#define PLANNER_RESULT_H

#include "trajectoryPoint.h"                // 自定义轨迹点类型
#include <object_msgs/DynamicObjectArray.h> // ROS障碍物消息
#include <nav_msgs/Path.h>
// 规划器状态枚举（可直接用于状态机判断）
enum PlannerStatus
{
    PLANNER_CLOSED = -1,                    // 无需处理
    PLANNER_SUCCESS = 0,                    // 无需处理
    PLANNER_OBSTACLE_STOP_NEED_DETOUR = 19, // 障碍物停车，需触发绕障
    PLANNER_LATERAL_NO_SOLUTION = 15,       // 规划器横向无解（与 Planning2Decision.msg 对齐）
    PLANNER_LONGITUDINAL_NO_SOLUTION = 16,  // 规划器纵向无解
    PLANNER_START_TOO_FAR = 11,             // 起点和路段太远，排查调度下发路段任务是否有错
    PLANNER_START_YAW_TOO_FAR = 18,         // 起始航向偏差过大，排查调度下发路段任务是否有错
    ONLINE_STOP = 26,                       // 实时停止点停止，无需处理
    PLANNER_DETOUR_NOT_ENOUGH = 24,         // 绕障空间不足，需处理，人工接管
    PLANNER_OVERTAKE_NOT_ENOUGH = 27,       // 强行超车空间不足，需处理，人工接管
    EGO_TYPE_UNKNOWN = 100,                 // 下发的车辆类型未知，需排查
    LINE_SMOOTH_ERROR = 13,                 // 平滑失败，排查轨迹文件
    LINE_GENERATE_ERROR = 14,               // 平滑后生成规划器轨迹类失败，排查轨迹文件
    OBS_ERROR = 23,                         // 障碍物跳动/障碍物感知距离太近，影响路径连续性，易导致安全风险，持续一段时间后未恢复再抛出，人工接管
    DETOUR_SPEED_TOO_LARGE = 25,            // 绕障速度过快停车，报异常
    EGO_OFF_LINE = 21,                      // 车辆超过车道停车，报异常
    PLANNER_PARKING_LATERAL_ERROR = 22,     // 泊车横向误差过大
    INIT_SPEED_ERROR = 160,                 // 起始速度小于0
    // PLANNER_CLOSED = 17         //规划器需打开
    PLANNER_MQTT_OBSTACLE_STOP = 6,         // MQTT障碍物停车

};

// 车道状态描述（单位：米）
struct LaneStatus
{
    double road_width;  // 当前道路宽度
    double lane_offset; // 车辆中心线到车道线的横向偏移
};

struct multi_line
{
    nav_msgs::Path cur_line; // 当前路线
    int cur_gear;            // 当前档位
};

struct obs_sl
{
    double s;
    double l;
};

struct DateTime
{
    int year;
    int month;
    int day;
    int hour;
    int minute;
    int second;
};

struct NarrowRoad
{
    obs_sl start;
    obs_sl end;
    double min_l;
    double max_l;
    // NarrowRoad& operator=(const NarrowRoad &other) {
    //     // 检查自我赋值
    //     if (this == &other) {
    //         return *this;
    //     }
    //     // 对成员变量进行赋值
    //     this->start.s = other.start.s;
    //     this->start.l = other.start.l;
    //     this->end.s = other.end.s;
    //     this->end.l = other.end.l;
    //     this->min_l = other.min_l;
    //     this->max_l = other.max_l;

    //     // 返回当前对象的引用
    //     return *this;
    // }
};

// 规划器完整输出结果
struct PlannerResult
{
    // 核心状态标识
    DateTime currentDateTime;
    int planner_status; // 使用PlannerStatus枚举值
    LaneStatus lane_status;
    object_msgs::DynamicObjectArray obstacles; // ROS标准障碍物列表 可能要替换为障碍物sl值
    // 轨迹点序列（时间或空间维度）
    PlanningTrajectoryPoint current_point;        // 车辆当前位置
    PlanningTrajectoryPoint planning_start_point; // 本次规划起点
    PlanningTrajectoryPoint next_cycle_point;     // 下一周期
    PlanningTrajectoryPoint end_cycle_point;      // 本周期规划终点
    bool replan_required;                 // 是否从当前点预测下个周期进行重规划
    // 误差指标（单位：米）
    double longitudinal_error; // 实时路径的控制纵向误差
    double lon_speed_error;
    double lateral_mpc_error;  // 实时路径的控制横向误差
    double lateral_lane_error; // 实时路径与参考线之间的横向误差误差
    double ego_lane_error;     // 车辆与参考线间横向误差
    double stop_dis;           // 距停止点的距离（m）
    double stop_gap;           // 当前挡路障碍实际使用的安全停距 gap (m)，0=无停障
    double goal_dis;           // 距停止点的距离（m）
    double computing_time;     // 计算耗时
    double cruise_v;
    std::pair<bool, double> ego_point_boundary_min_dis; // 车辆顶点距离车道边界的最近距离
    // std::vector<obs_sl> peception_obstacles_sl;     //距离车最近障碍物的sl值（相对车）
    // std::vector<obs_sl> mqtt_obstacles_sl;   //所有障碍物sl信息
    double peception_obstacles_min_s; // 距离车最近障碍物的sl值（相对车）
    double peception_obstacles_min_l; // 所有障碍物sl信息
    double peception_obstacles_max_s; // 距离车最近障碍物的sl值（相对车）
    double peception_obstacles_max_l; // 所有障碍物sl信息
    double mqtt_obstacles_min_s;      // 距离车最近障碍物的sl值（相对车）
    double mqtt_obstacles_max_s;      // 所有障碍物sl信息
    double mqtt_obstacles_min_l;      // 所有障碍物sl信息
    double mqtt_obstacles_max_l;      // 所有障碍物sl信息
    bool finish_detour;
    bool meeting_flag;
    bool detour_flag;
    // 本周期绕障来源是否为强行超车(type=8)：绕障/超车共用底层，
    // 但故障码与横向边界需区分，故显式传递（供 QP/兜底等非 Frame 路径读取）。
    bool detour_is_overtake = false;
    bool car_following_model;
    double yaw_error;
    double plan_s;
    std::string obs_id;
    int obs_type;
    int obs_num;
    int original_obs_num;
};

#endif // PLANNER_RESULT_H
