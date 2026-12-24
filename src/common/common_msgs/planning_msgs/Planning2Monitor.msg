string date_time    # 日期时间
# 接收定位的数据
float64 position_x  # 位置x，单位为米
float64 position_y  # 位置y，单位为米
float64 heading     # 航向，单位为度
float64 speed       # 速度，单位为米/秒

# 接收底盘的数据
int32 gear    # 档位，0空档，1前进，2后退

# 接收决策的数据
string des_task_id              # 任务ID
float64 des_reference_offset          # 均衡碾压参考线偏离值，默认为0
#bool auto_driving_detour_switch  # true为开启路网自动绕障, false(默认)为关闭
#bool auto_parking_detour_switch  # true为开启区域自动绕障, false(默认)为关闭
#bool perception_switch           # true(默认)为开启感知, false为关闭
#bool is_connected                # 是否支持任务衔接, true为开启, false(默认)为关闭
int32 sub_task_num                 # 子任务数目(最大为2)
int32 sub1_task_type               # 子任务1类型
int32 sub2_task_type               # 子任务2类型

# 区域规划任务参数
int32 region_id                    # 目标区域类型
int32 target_type                  # 泊车目标类型
float64 target_x                  # 泊车目标x坐标
float64 target_y                  # 泊车目标y坐标
float64 target_heading            # 泊车目标航向角
float64 grid_forward_speed        # 区域规划前向速度
float64 grid_backward_speed       # 区域规划后向速度

# 路网规划任务参数
string[] road_sequence_name # 路段序列名
float64[] road_sequence_speed     # 路段序列速度

# 动作命令
int32 cmd_type                     # 动作类型
#float64 stop_x                    # 停止点x
#float64 stop_y                    # 停止点y
#float64 stop_heading              # 停止点航向
float64 actual_speed_limit        # 实时限速值，单位km/h

# 接收mqtt的数据
int32 vehicle_num                  # 车辆数量

# 发送决策的数据
string task_id              # 当前执行的任务id
int32 task_status                  # 当前任务执行状态
int32 current_sub_task_index       # 正在执行的子任务下标(0基), -1: 无
int32 finished_sub_task_index      # 最近完成的子任务下标(单调只增), -1: 尚未完成
int32 primary_fault                # 规划一级故障
int32 secondary_fault              # 规划二级故障
float64 current_speed_limit       # 当前规划速度限制，单位m/s
int32 live_cnt                     # 生命信号

# 规划信息
float64 travelled_distance              # 已行驶距离
float64 goal_dis                        # 离终点距离
float64 control_lat_error               # 控制误差
float64 plan_lat_error                  # 车道偏差值
float64 reference_offset                # 均衡碾压参考线偏离值
bool meet_flag                         # 会车标志
bool car_following_model               # 跟车标志
bool detour_flag                       # 绕障标志
bool overtaking_flag                   # 强行超车标志(与绕障标志互斥上报)
#float64 computing_time                  # 规划计算耗时
float64 yaw_error                       # 航向偏差
float64 stop_dis                        # 停车距离
#float64 current_road_speed_limit        # 当前路段限速
#string current_road               # 当前路段名称

# 挡路障碍物信息（来自 des_status_info.obs_status.outline_obs）
string block_obs_id       # 当前挡路障碍物ID
int32 block_obs_type      # 当前挡路障碍物类型
int32 block_obs_shape     # 当前挡路障碍物形状，-1表示无有效障碍物
float64 block_obs_speed   # 当前挡路障碍物速度，m/s
float64 block_obs_heading # 当前挡路障碍物航向，度

#float64 obs_dis                     # 障碍物距离
float64 per_start_s                 # 感知障碍物轮廓横向最近点
float64 per_end_s                   # 感知障碍物轮廓横向最远点
float64 per_start_l                 # 感知障碍物轮廓纵向最近点
float64 per_end_l                   # 感知障碍物轮廓纵向最远点
float64 mqtt_start_s                # mqtt障碍物轮廓横向最近点
float64 mqtt_end_s                  # mqtt障碍物轮廓横向最远点
float64 mqtt_start_l                # mqtt障碍物轮廓纵向最近点
float64 mqtt_end_l                  # mqtt障碍物轮廓纵向最远点

# 发送mqtt的数据
int32 trajectory_length           # 待走轨迹长度

# 发送控制的数据
int32 plan_mode                             # 1为栅格2为路网3为轨迹文件
                                          # 100为障碍物停车101为故障停车
                                          # 102紧急停车

# 规划内部数据
string path_type
int32 ref_index

