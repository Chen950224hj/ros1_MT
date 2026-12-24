Header header                           # 消息头,包含时间戳信息
int32 task_id                           # 任务ID
TaskType sub_task[]                    # 子任务,size大于1为组合任务
bool auto_driving_detour_switch         # true为开启路网自动绕障, false(默认)为关闭
bool auto_parking_detour_switch         # true为开启区域自动绕障, false(默认)为关闭
bool perception_switch                  # true(默认)为开启感知, false为关闭
bool is_connected                       # 是否支持任务衔接, true为开启, false(默认)为关闭
