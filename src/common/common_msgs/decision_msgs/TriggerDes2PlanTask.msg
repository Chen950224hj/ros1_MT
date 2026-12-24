std_msgs/Header header                  # 消息头,包含时间戳信息
string task_id                          # 任务ID
float64 reference_offset                # 均衡碾压参考线偏离值，默认为0
TaskType[] sub_task                     # 子任务,size大于1为组合任务
bool auto_driving_detour_switch         # true为开启路网自动绕障, false(默认)为关闭
bool auto_parking_detour_switch         # true为开启区域自动绕障, false(默认)为关闭
bool perception_switch                  # true(默认)为开启感知, false为关闭
bool is_connected   