#调度系统发送给矿卡的任务指令

# int8      type   #（1-装载点、2-卸载点、3-排队点）
# int16      task_id     #任务ID
# float64[4]  target_position     #行驶目标信息[x,y,z,w]

# 路径规划调度服务发布规划路径
# RouteData[] road_list   #路段信息数组

string  task_id        #任务ID
string  msg_id         #消息ID
int8    state_type     #20260914新增，任务状态：1-装载任务,2-卸载任务,3-补能任务,4-收车任务,5-维修任务,6-避爆任务,8-卸料任务
int8    load_status    #是否重载，0：空载， 1：重载
int8    auto_diving_detour_switch #是否开启路网自动绕障 0-关闭 1 -开启
int8    auto_parking_detourswitch #是否开启区域自动绕障 0-关闭 1 -开启
int8    per_switch    #是否关闭感知开关 0-开启 1-关闭
int8    action_number  #子任务数量 对应下面actionID个数
ActionData[]    action_data     #子任务列表
