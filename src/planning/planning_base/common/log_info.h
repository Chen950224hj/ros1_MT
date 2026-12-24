
/*!
 * @file log_info.h
 * @brief 日志数据
 * @author HuPeiLin
 * @date 2025-08-10
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

 #pragma once


 namespace zpollo {
 namespace planning {
 
 
 /**
  * @brief: 日志数据
  */
 struct DataRecord
 {
     // 接收定位的数据
     struct FromLocalization
     {
         double position_x = 0.0;  // 位置x，单位为米
         double position_y = 0.0;  // 位置y，单位为米
         double heading = 0.0;     // 航向，单位为度
         double speed = 0.0;       // 速度，单位为米/秒
     } from_localization;
 
     // 接收底盘的数据
     struct FromChassis
     {
         int gear = 0;    // 档位，0空档，1前进，2后退
     } from_chassis;
 
     // 接收决策的数据
     struct FromDecision
     {
         std::string task_id = "";              // 任务ID
         double reference_offset = 0.0;          // 均衡碾压参考线偏离值，默认为0
         bool auto_driving_detour_switch = false;  // true为开启路网自动绕障, false(默认)为关闭
         bool auto_parking_detour_switch = false;  // true为开启区域自动绕障, false(默认)为关闭
         bool perception_switch = false;           // true(默认)为开启感知, false为关闭
         bool is_connected = false;                // 是否支持任务衔接, true为开启, false(默认)为关闭
         int sub_task_num = 0;                 // 子任务数目(最大为2)
         int sub1_task_type = 0;               // 子任务1类型
         int sub2_task_type = 0;               // 子任务2类型
 
         // 区域规划任务参数
         int region_id = 0;                    // 目标区域类型
         int target_type = 0;                  // 泊车目标类型
         double start_x = 0.0;                  // 泊车起始x坐标
         double start_y = 0.0;                  // 泊车起始y坐标
         double start_heading = 0.0;            // 泊车起始航向角
         double target_x = 0.0;                  // 泊车目标x坐标
         double target_y = 0.0;                  // 泊车目标y坐标
         double target_heading = 0.0;            // 泊车目标航向角
         double grid_forward_speed = 0.0;        // 区域规划前向速度
         double grid_backward_speed = 0.0;       // 区域规划后向速度
 
         // 路网规划任务参数
         std::vector<std::string> road_sequence_name = {}; // 路段序列名
         std::vector<double> road_sequence_speed = {};     // 路段序列速度
         std::string terminate_road = "";                  // 发生任务终止的路网段名称
         double terminate_x = 0.0;                  // 发生任务终止的停车目标x坐标
         double terminate_y = 0.0;                  // 发生任务终止的停车目标y坐标
         double terminate_heading = 0.0;            // 发生任务终止的停车目标航向角
 
         // 动作命令
         int cmd_type = 0;                     // 动作类型
         double stop_x = 0.0;                    // 停止点x
         double stop_y = 0.0;                    // 停止点y
         double stop_heading = 0.0;              // 停止点航向
         double actual_speed_limit = 0.0;        // 实时限速值，单位km/h
     } from_decision;
 
     // 接收mqtt的数据
     struct FromMqtt
     {
         int vehicle_num = 0;                  // 车辆数量
     } from_mqtt;
 
     // 发送决策的数据
    struct ToDecision
    {
        std::string task_id = "";              // 当前执行的任务id
        int task_status = 0;                  // 当前任务执行状态
        int current_sub_task_index = -1;      // 正在执行的子任务下标(0基), -1 无
        int finished_sub_task_index = -1;     // 最近完成的子任务下标, 单调只增, -1 尚未完成
        int primary_fault = 0;                // 规划一级故障
         int secondary_fault = 0;              // 规划二级故障
         double current_speed_limit = 0.0;       // 当前规划速度限制，单位m/s
         int live_cnt = 0;                     // 生命信号
 
         // 规划信息
         struct PlanningInfo
         {
             double travelled_distance = 0.0;              // 已行驶距离
             double goal_dis = 0.0;                        // 离终点距离
             double control_lat_error = 0.0;               // 控制误差
             double plan_lat_error = 0.0;                  // 车道偏差值
             double reference_offset = 0.0;                // 均衡碾压参考线偏离值
            bool meet_flag = false;                         // 会车标志
            bool car_following_model = false;               // 跟车标志
            bool detour_flag = false;                       // 绕障标志
            bool overtaking_flag = false;                   // 强行超车标志(与绕障互斥)
            double computing_time = 0.0;                  // 规划计算耗时
             double yaw_error = 0.0;                       // 航向偏差
             double stop_dis = 0.0;                        // 停车距离
             double current_road_speed_limit = 0.0;        // 当前路段限速
             std::string current_road = "";               // 当前路段名称
         } planning_info;
 
         struct ObstacleInfo
         {
             double obs_dis = 0.0;                     // 障碍物距离
             std::string obs_id = "";
            int obs_type = 0;
            int obs_shape = -1;                       // 障碍物形状，-1表示当前无有效障碍物
            double obs_speed = 0.0;                   // 障碍物纵向速度，单位m/s，负数表示倒车
            double obs_heading = 0.0;                 // 障碍物航向，单位度
             double per_start_s = 0.0;                 // 感知障碍物轮廓横向最近点
             double per_end_s = 0.0;                   // 感知障碍物轮廓横向最远点
             double per_start_l = 0.0;                 // 感知障碍物轮廓纵向最近点
             double per_end_l = 0.0;                   // 感知障碍物轮廓纵向最远点
             double mqtt_start_s = 0.0;                // mqtt障碍物轮廓横向最近点
             double mqtt_end_s = 0.0;                  // mqtt障碍物轮廓横向最远点
             double mqtt_start_l = 0.0;                // mqtt障碍物轮廓纵向最近点
             double mqtt_end_l = 0.0;                  // mqtt障碍物轮廓纵向最远点
         } obstacle_info;
     } to_decision;
 
     // 发送mqtt的数据
     struct ToMqtt
     {
         int trajectory_length = 0;           // 待走轨迹长度
     } to_mqtt;
 
     // 发送控制的数据
     struct ToControl
     {
         int plan_mode = 0;                             /* 1为栅格2为路网3为轨迹文件
                                                         100为障碍物停车101为故障停车
                                                         102紧急停车 */
         double max_v = 0.0;                            // 当前路段最大速度
         double min_v = 0.0;                            // 当前路段最小速度
 
         // 规划轨迹第一个轨迹点
         double x = 0.0;                 // 路径x坐标
         double y = 0.0;                 // 路径y坐标
         double z = 0.0;                 // 路径z坐标
         double yaw = 0.0;               // 路径航向
         double kappa = 0.0;             // 曲率
         double s = 0.0;                 // 已行驶距离
         double dkappa = 0.0;            // 曲率变化率
         double ddkappa = 0.0;           // 曲率变化率的变化率
         double x_derivative = 0.0;      // x方向导数
         double y_derivative = 0.0;      // y方向导数
         double speed = 0.0;             // 车速
         double a = 0.0;                 // 加速度
         double relative_time = 0.0;     // 相对时间
         double da = 0.0;                // 加加速度
         double angle = 0.0;             // 转角
         double d = 0.0;                 // 横向距离,l值
         int type = 0;                   // 路径类型
         int direction = 0;              // 行驶方向     
     } to_control;
 
     // 规划内部数据
     struct PlanningData
     {
         std::string path_type = "";
         int ref_index = 0;
         bool has_reference_line = false;
         int obs_num = 0;
         int original_obs_num = 0;
         double total_elapsed_time = 0.0;                  // 规划核心线程计算总耗时
         double routing_elapsed_time = 0.0;                // 规划核心线程路由路径和参考线生成耗时
         double traffic_elapsed_time = 0.0;                // 规划核心线程交通规则计算总耗时
         double plan_elapsed_time = 0.0;                   // 规划核心线程实时规划计算总耗时
     } planning_data;
 };
 
 } // namespace planning
 } // namespace zpollo
