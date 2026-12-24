Header header                   # 消息头,包含时间戳信息
int32 task_id                   # 任务ID
int32 task_status               # 任务状态, 0(默认): 任务未开始, 1: 行驶中, 2: 行驶暂停中, 3: 任务完成
int32 primary_fault             # 一级故障码, 0(默认): 无故障, 1: 流程错误，规划失败, 2: 起点不在边界，
                                    # 3: 终点不在边界，4: 位置发生移动不规划，5: 路径冲突，
                                    # 6: 其他车辆路径卡住，无法协同, 7: 文件格式不匹配，8: 文件路点太少，
                                    # 9: 文件不存在, 10: 相邻路段衔接较远，11: 规划起点路段太远，
                                    # 12: 规划器接收车辆类型未知，13: 规划器平滑失败，14: 规划器生成轨迹类失败,
                                    # 15: 规划器横向无解，16: 规划器纵向无解, 17: 规划器绕障空间不足, 
                                    # 18: 启动横向误差大，19: 起始航向偏差大, 20: 车辆卡住, 21: 障碍物停车,
                                    # 22: 车辆行驶中收到新的规划任务, 23: 车道偏移停车
                                    
int32 secondary_fault           # 二级故障码, 0(默认): 无故障，1: 行驶中横向误差大, 2: 绕障路径存在碰撞,
                                    # 3: 障碍物跳动/障碍物感知距离太近,影响绕障路径连续性, 4: 绕障速度过快停车
float64 current_speed_limit     # 实时限速值反馈,单位:m/s

# int32 present_index
# int32 path_point_num
# int32 current_path_num
# int32 total_path_num
# int32 Live_cnt
# int32 Finish_status
# float64 end_distance
# float64 v
# float64 min_dis
# int32 global_plan_status
# int32 error_type #０为没有错误，１为文件格式不对，２为文件点数量太少，３为文件不存在，４为横向误差过大,5是左侧空间太小无法避障，６是两侧均无法避障
# int32 track_sync_cnt

# int32 local_plan_status