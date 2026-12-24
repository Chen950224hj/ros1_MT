#pragma once
#include <ros/ros.h>
#include <string>
#include "yaml-cpp/yaml.h"

class Param_Configs
{
public:
  YAML::Node config;
  // ---------------- 车型（profile）开关 ----------------
  // 三个字段来自 configs_<车型>.yaml，是矿卡 / 物流小车唯一的代码级差异来源，
  // 代码本身在两个车型间完全一致（不要再为车型改 .cpp）
  std::string vehicle_type = "truck";  ///< truck=矿卡；robust=物流小车（由 planning.ini 决定）
  std::string speed_source = "gps";    ///< gps=/gps_data 的 vel(m/s)；chassis=/chassis_state 的 ActualSpeed(km/h)
  std::string fixed_scenario;          ///< 非空则 UpdateScenario 固定用该场景（物流小车 = "PARKING"）
  // cost
  double FLAGS_trajectory_time_resolution;    // Trajectory time resolution in planning
  double FLAGS_weight_target_speed;           // Weight of target speed cost
  double FLAGS_weight_dist_travelled;         // Weight of travelled distance cost
  double FLAGS_longitudinal_jerk_lower_bound; // The lower bound of longitudinal jerk.
  double FLAGS_longitudinal_jerk_upper_bound; // The upper bound of longitudinal jerk
  double FLAGS_lon_collision_cost_std;        // The standard deviation of longitudinal collision cost function
  double FLAGS_lon_collision_yield_buffer;    // Longitudinal collision buffer for yield
  double FLAGS_lon_collision_overtake_buffer; // Longitudinal collision buffer for overtake

  double FLAGS_weight_lon_objective;
  double FLAGS_weight_lon_jerk;
  double FLAGS_weight_lon_collision;
  double FLAGS_weight_centripetal_acceleration;
  double FLAGS_weight_lat_offset;
  double FLAGS_weight_lat_comfort;

  double FLAGS_speed_lon_decision_horizon;  // Longitudinal horizon for speed decision making (meter)
  double FLAGS_trajectory_space_resolution; // Trajectory space resolution in planning
  double FLAGS_lat_offset_bound;            // The bound of lateral offset
  double FLAGS_weight_opposite_side_offset; // Weight of opposite side lateral offset cost
  double FLAGS_weight_same_side_offset;     // Weight of same side lateral offset cost

  double FLAGS_speed_lower_bound;                     // The lowest speed allowed
  double FLAGS_speed_upper_bound;                     // The highest speed allowed
  double FLAGS_longitudinal_acceleration_lower_bound; // The lowest longitudinal acceleration allowed
  double FLAGS_longitudinal_acceleration_upper_bound; // The highest longitudinal acceleration allowed
  double FLAGS_comfort_acceleration_factor;           // Factor for comfort acceleration
  double FLAGS_Max_curvature;                   
  double FLAGS_kappa_bound;
  double FLAGS_dkappa_bound;
  double FLAGS_lateral_acceleration_bound;
  double FLAGS_lateral_jerk_bound;

 
  double FLAGS_trajectory_time_length;   
  double FLAGS_polynomial_minimal_param; // Minimal time parameter in polynomials
  double FLAGS_num_velocity_sample;      // The number of velocity samples in end condition sampler
  double FLAGS_min_velocity_sample_gap;  // Minimal sampling gap for velocity


  bool FLAGS_enable_osqp_debug;
  bool FLAGS_enable_detour;

  double FLAGS_weight_lateral_offset;
  double FLAGS_weight_lateral_derivative;
  double FLAGS_weight_lateral_second_order_derivative;
  double FLAGS_lateral_third_order_derivative_max;
  double FLAGS_weight_lateral_obstacle_distance;
  double FLAGS_default_delta_s_lateral_optimization;
  double FLAGS_max_s_lateral_optimization;
  double FLAGS_bound_buffer;
  double FLAGS_numerical_epsilon; 
  double FLAGS_detour_epsilon;
  double FLAGS_nudge_buffer;     
  // ---------------- 绕障 / 强行超车 分模式参数 ----------------
  // 两类场景共用同一套绕障逻辑，横向边界只差一个额外安全距离：
  //   普通绕障：障碍侧留 FLAGS_nudge_buffer（可贴近障碍物绕行）；
  //   强行超车：在此基础上再外扩 FLAGS_overtake_extra_clearance，保证不停车通过时空间足够。
  double FLAGS_overtake_extra_clearance;            // 超车在普通绕障基础上额外增加的横向安全距离(m)
  // 超车借道：只允许从左侧借用一条车道，右侧超车不借道（代码中为硬约束）。
  double FLAGS_overtake_left_borrow_width;          // 左侧超车可额外借用的车道宽度(m)，0=不借道
  double kSampleDistance;
  double FLAGS_lon_collision_buffer;
  double FLAGS_lat_collision_buffer;
  double FLAGS_lattice_stop_buffer;

  // VehicleParam
  double min_turn_radius;
  double max_acceleration;
  double min_deceleration;
  double max_deceleration;
  double preferred_max_acceleration;
  double preferred_min_deceleration;
  double wheel_rolling_radius;
  double brake_deadzone;
  double throttle_deadzone;

  double FLAGS_default_lon_buffer;              //"Default longitudinal buffer to sample path-time points."
  double FLAGS_time_min_density;                //"Minimal time density to search sample points."
  double FLAGS_num_sample_follow_per_timestamp; // "The number of sample points for each timestamp to follow"
  double FLAGS_follow_distance;                       // 无停障时回退的跟车净距离（m）；有停障时按当前分档安全停距（CurrentFollowDistance）
  double FLAGS_follow_distance_hysteresis;            // 跟车退出阈值附加回差（m）
  // 跟车/静止切换迟滞（双阈值 + 状态位）：消除前车速度在阈值附近抖动引起的
  // 剖面终点速度 0↔前车速度 横跳（启停式波动）。跟车测试时按现场调这两个值。
  double follow_switch_enter_speed_mps = 1.2;         // 静止→跟车 进入阈值 (m/s)
  double follow_switch_exit_speed_mps = 0.5;          // 跟车→静止 退出阈值 (m/s)
  double follow_window_back_dis = 1.5;                // 跟车路径窗口：从停点往回截多少米 (m)
  double follow_accel = 0.25;                         // 跟车剖面最大加速度 (m/s^2，0.1 太慢易掉队，≥0.5 易顿挫)
  double follow_min_decel = 0.35;                     // 跟车减速下限 (m/s^2，0.1 太软易骑上停点)
  double follow_stop_judge_relax_dis = 2.0;           // 跟车同步时贴停点判定放宽/轨迹越停点延伸共用距离 (m)
  double cruise_zero_stop_decel = 1.5;                // 巡航≈0 缓停剖面的固定减速度 (m/s^2)
  double FLAGS_goal_reached_threshold;               // 到达当前参考线终点判定阈值（m）
  double FLAGS_obstacle_stop_edge_dis;                 // 停点车体边缘补偿（m）
  // 障碍物速度扫掠延长：车辆类障碍沿运动方向按速度外扩 |v|*时间（越大越保守）
  double obstacle_extend_time_mqtt_sec = 6.0;          // mqtt 车辆障碍延长秒数
  double obstacle_extend_time_perception_sec = 6.0;    // 感知车辆类障碍延长秒数
  // 障碍物裁剪分辨率（m）：考虑范围内的障碍物沿最小外接矩形长边按该步长切成多块；
  // 长度 <= 该值的障碍物不切。参数表 key: obstacle_clip_length_m
  double obstacle_clip_length_m = 1.0;
  // *_dynamic_*：type∉{0,8,9} 或 id 含 "d"/"mqtt" 的启发式“可能动态”分支，非严格动态确认
  double FLAGS_driving_perception_static_stop_gap;     // 行车-感知-静态(启发式)停点 gap（m）
  double FLAGS_driving_perception_dynamic_stop_gap;    // 行车-感知-可能动态停点 gap（m）
  double FLAGS_driving_mqtt_static_stop_gap;           // 行车-MQTT-静态(启发式)停点 gap（m）
  double FLAGS_driving_mqtt_dynamic_stop_gap;          // 行车-MQTT-可能动态停点 gap（m）
  double FLAGS_parking_perception_static_stop_gap;     // 泊车-感知-静态(启发式)停点 gap（m）
  double FLAGS_parking_perception_dynamic_stop_gap;    // 泊车-感知-可能动态停点 gap（m）
  double FLAGS_parking_mqtt_static_stop_gap;           // 泊车-MQTT-静态(启发式)停点 gap（m）
  double FLAGS_parking_mqtt_dynamic_stop_gap;          // 泊车-MQTT-可能动态停点 gap（m）
  // 终点外障碍停距（start_s 越过参考线终点+车体轮廓距离）：按“可能动态/静态”分档，
  // 允许车辆贴近终点停车（如倒车排土线场景）。轮廓距离按档位取 front/back_edge_to_center。
  double FLAGS_end_outside_dynamic_stop_gap = 2.0;   // 终点外-可能动态停距 gap（m）
  double FLAGS_end_outside_static_stop_gap = 0.5;    // 终点外-静态停距 gap（m）
  // 障碍停车跳变保护（StabilizeStopS + 走廊回差 + Lattice obs_mode 迟滞）
  int FLAGS_obstacle_stop_hold_frames;                 // 丢检保持帧数
  int FLAGS_obstacle_stop_confirm_frames;              // 新障碍确认帧数
  // 19 状态锁存：首次出现 19 后，强制保持 19 + 102 的时间（秒）
  double FLAGS_obstacle_stop_19_hold_sec = 7.0;
  double FLAGS_obstacle_stop_max_release_step;         // 停点每周期最多放远（m）
  double FLAGS_obstacle_stop_jump_near_thresh;         // 异常近跳判定阈值（m）
  double FLAGS_obstacle_stop_corridor_exit_margin;     // 挡路退出走廊放宽（m）
  double FLAGS_obstacle_stop_obs_mode_enter_extra;     // Lattice 进入停车：stop_s <= s_max + extra
  double FLAGS_obstacle_stop_obs_mode_exit_extra;      // Lattice 退出停车：stop_s > s_max + extra
  // 泊车/拼接（来自 robust 分支的泊车特性）
  int FLAGS_parking_skip_stitching = 1;         // 1=泊车语义下跳过轨迹拼接（起点直接取车态）；0=旧行为
  int FLAGS_parking_use_lattice = 0;            // 1=泊车模式仍跑完整 Lattice 采样/评价（加入线等场景）；0=只算停障前置信息
  double FLAGS_stitch_max_vehicle_offset = 1.0; // 拼接起点离车超过该距离(m)就从车态重算；0=关闭
  // 停点合理性（来自 robust 分支的停障特性）
  double FLAGS_obstacle_stop_ego_lateral_margin = 0.1; // 自车横向扫掠带外扩（m）：障碍需与该带相交才判挡路
  double FLAGS_obstacle_stop_behind_tolerance = 0.05;  // 允许停点"落后"规划起点的容差（m），超过视为已通过
  int FLAGS_obstacle_stop_skip_inside_body = 1;        // 1=车体投影内目标(车下/自身反射)不算挡路；0=旧行为
  // 排土线动态过滤（倒车挡墙临时方案，倒车 + 最后一条参考线时生效）：
  // 以终点坐标和终点切向为基准的矩形框，完全落在框内的静态障碍（排土线）
  // 不参与障碍停车判定，允许矿卡轮廓倒出排土线。
  // 后续感知新增挡墙识别+挡墙高度信息后由感知方案替代；enable=false 时不启用。
  // 注意：基准轴是参考线终点切向（与档位无关的路径方向），不是车头朝向。
  bool FLAGS_dump_line_filter_enable = false;      // 排土线过滤总开关
  double FLAGS_dump_line_filter_forward_dis = 2.5;   // 沿终点切向越过终点延伸（m）；倒车时指向车尾/排土区一侧
  double FLAGS_dump_line_filter_backward_dis = 0.5;  // 沿终点切向反方向延伸（m）；倒车时指向车头/来路一侧
  double FLAGS_dump_line_filter_half_width = 10.0;    // 左右各延伸宽度（m）

  double FLAGS_vehicle_width;  
  double FLAGS_vehicle_length; 
                            
  double front_edge_to_center;
  double back_edge_to_center;
  double left_edge_to_center;
  double right_edge_to_center;

  double wheel_base;           
  double max_steer_angle;      // 8.20304748437
  double max_steer_angle_rate; // 8.55211
  double steer_ratio;          // 16
  double max_abs_speed_when_stopped;

  // -------------------------------SQP solver---------------------------//
  bool FLAGS_enable_sqp_solver;              // "True to enable SQP solver."
  double default_active_set_eps_num;         //"qpOases wrapper error control numerator"
  double default_active_set_eps_den;         //"qpOases wrapper error control denominator"
  double default_active_set_eps_iter_ref;    //"qpOases wrapper early termination tolerance for iterative refinement"// NOLINT
  double default_qp_smoothing_eps_num;       //"qpOases wrapper error control numerator"
  double default_qp_smoothing_eps_den;       //"qpOases wrapper error control denominator"
  double default_qp_smoothing_eps_iter_ref;  //"qpOases wrapper early termination tolerance for iterative refinement" // NOLINT
  bool default_enable_active_set_debug_info; //"Enable print information"
  uint32_t default_qp_iteration_num;         //"Default qp oases iteration time"
                                             // "look forward time times adc speed to calculate this distance when creating reference line from routing"
  double look_forward_time_sec;
  double PathLength;           
  double step_length_max;      // [default = 15.0];
  double step_length_min;      //[default = 8.0];
  double uturn_speed_limit;
  double default_cruise_speed;
  double default_init_speed;
  double parking_forward_road_speed_limit_kmh;
  double parking_reverse_road_speed_limit_kmh;
  double dynamic_obs_predict_time;
  double parking_speed_profile_a_max;    // 泊车速度剖面最大加速度 (m/s^2)
  double parking_speed_profile_decel_floor; // 泊车速度剖面减速度下界（绝对值最小值）(m/s^2)
  double parking_speed_profile_w;         // 泊车速度剖面最大横摆角速度 (rad/s)
  // 速度剖面曲率限速锚点（SmoothSpeedProfile 三个调用点共用，默认与原写死值一致）
  double speed_profile_curvature_r_min = 10.0;      // 半径 ≤ 该值 → 限 v_min (m)
  double speed_profile_curvature_r_max = 60.0;      // 半径 ≥ 该值 → 不再因曲率限速 (m)
  double speed_profile_curvature_v_min_kmh = 5.0;   // 最小半径锚点处限速 (km/h)
  double speed_profile_curvature_v_max_kmh = 10.0;  // 最大半径锚点处限速 (km/h)
  double planning_upper_speed_limit; // Maximum speed (m/s) in planning.
  double max_spline_length;          
  double max_constraint_interval;
  double change_lane_speed_relax_percentage; //"The percentage of change lane speed relaxation."
  double reference_line_weight;          
  double history_path_weight;                
  double derivative_weight;
  double first_spline_weight_factor;
  double second_derivative_weight;
  double third_derivative_weight;
  double lane_change_mid_l;

  double FLAGS_dl_bound; //"The bound for derivative l in s-l coordinate system."
  uint32_t spline_order;
  double time_resolution;
  uint32_t num_output; //
  double point_constraint_s_position;
  double cross_lane_lateral_extension;
  double FLAGS_default_reference_line_width;
  // 会车时左侧车道范围加宽：left_width = max(left_width, 自车 max_l + 该缓冲)
  double meeting_left_width_buffer_m = 0.5;
  double FLAGS_default_reference_line_offset;
  double unit_t;
  double safe_distance;
  double total_path_length; 
  double total_time;
  uint32_t dense_dimension_s; 
  double dense_unit_s;        
  double sparse_unit_s;       
  uint32_t matrix_dimension_s;
  double matrix_dimension_t;
  double obstacle_weight;
  double default_obstacle_cost;
  double spatial_potential_penalty;
  double reference_weight;
  double keep_clear_low_speed_penalty;
  double default_speed_cost;
  double exceed_speed_penalty;
  double low_speed_penalty;
  double reference_speed_penalty;
  double accel_penalty;
  double decel_penalty;
  double positive_jerk_coeff;
  double negative_jerk_coeff;

  bool FLAGS_use_st_drivable_boundary;
  bool FLAGS_enable_dp_reference_speed;

  bool FLAGS_use_navigation_mode;
  bool IsChangeLanePath;            
  bool IsClearToChangeLane;        
  int sample_points_num_each_level; //[default = 9];
  int navigator_sample_num_each_level;
  double lateral_sample_offset; //[default = 0.5];
  double lateral_adjust_coeff;  //[default = 0.5];
  double sidepass_distance;

  // Trajectory Cost Config
  double eval_time_interval;          // [default = 0.1];
  double path_resolution;             // [default = 0.1];
  double obstacle_ignore_distance;    // [default = 20.0];
  double obstacle_collision_distance; // [default = 0.2];
  double obstacle_risk_distance;      // [default = 2.0];
  double obstacle_collision_cost;     // [default = 1e3];
  double path_l_cost;
  double path_dl_cost;
  double path_ddl_cost;
  double path_l_cost_param_l0;
  double path_l_cost_param_b;
  double path_l_cost_param_k;
  double path_out_lane_cost;
  double path_end_l_cost;
  double FLAGS_prediction_total_time; 
  double FLAGS_lateral_ignore_buffer; 
  double FLAGS_slowdown_profile_deceleration;
  double FLAGS_trajectory_time_min_interval;
  double FLAGS_trajectory_time_max_interval;        //"(seconds) Trajectory time interval when publish. The is the max value."
  double FLAGS_trajectory_time_high_density_period; //(seconds) Keep high density in the next this amount of seconds.

  // QpStSpeedConfig
  bool FLAGS_use_osqp_optimizer_for_qp_st;
  bool FLAGS_enable_follow_accel_constraint; // "Enable follow acceleration  raint."
  double number_of_discrete_graph_t;
  double accel_kernel_weight;
  double jerk_kernel_weight;
  double stop_weight;
  double cruise_weight;
  double follow_weight;
  double regularization_weight;
  double follow_drag_distance;
  double dp_st_reference_weight; 
  double init_jerk_kernel_weight;
  double yield_weight;
  double yield_drag_distance;
  double number_of_evaluated_graph_t;

  // StBoundaryConfig
  double boundary_buffer;
  double high_speed_centric_acceleration_limit;
  double low_speed_centric_acceleration_limit;
  double high_speed_threshold;
  double low_speed_threshold;
  double minimal_kappa;
  double point_extension;
  double lowest_speed; 
  double num_points_to_avg_kappa;
  double static_obs_nudge_speed_ratio;
  double dynamic_obs_nudge_speed_ratio;
  double centri_jerk_speed_coeff;
  bool FLAGS_enable_nudge_slowdown;

  
  double xy_grid_resolution;
  double phi_grid_resolution;
  double grid_a_star_xy_resolution;
  double node_radius;
  double step_size;
  bool FLAGS_enable_parallel_hybrid_a;

  double max_forward_v;
  double max_reverse_v;
  double max_forward_acc;
  double max_reverse_acc;
  double max_acc_jerk;

  double next_node_num;
  double delta_t;
  double traj_forward_penalty;
  double traj_back_penalty;
  double traj_gear_switch_penalty;
  double traj_steer_penalty;
  double traj_steer_change_penalty;
  bool FLAGS_use_s_curve_speed_smooth;

double  interpolated_delta_s;
double reanchoring_trails_num;
double reanchoring_pos_stddev;
double reanchoring_length_stddev;
bool estimate_bound;
double default_bound ;
double vehicle_shortest_dimension;
double collision_decrease_ratio;

double acc_weight ;
double jerk_weight ;
double kappa_penalty_weight ;
double ref_s_weight ;
double ref_v_weight ;
double fallback_total_time ;
double fallback_time_unit ;

double qp_delta_s ;
double min_look_ahead_time ;
double min_look_ahead_distance ;
double lateral_buffer ;
double path_output_resolution ;

bool FLAGS_plan_mode;
bool FLAGS_cur_gear;

//3.0新增参数
double truck_height;

//皮卡
double pickup_length;
double pickup_width;
double pickup_height;
double pickup_rear_to_back;
double pickup_rear_to_front;

//挖机半径
double excavator_radius;

public:
  Param_Configs();
  ~Param_Configs();
};