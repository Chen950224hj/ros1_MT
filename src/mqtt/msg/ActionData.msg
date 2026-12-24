#   子任务列表

int8    id    #子任务ID号,从1开始递增
int8    type  #子任务类型 1-泊车规划,  2- 行车规划 3-卸斗 4-装料
int8    sub_state_type   #20260914新增，子任务状态：1-驶向目标区域入口,2-到达目标区域入口,3-驶向目标区域排队车位,4-到达目标区域排队车位,5-驶向目标区域下一个排队车位,6-到达目标区域下一个排队车位,7-驶向目标区域目标点,8-到达目标区域目标点,9-驶向目标区域出口,10-到达目标区域出口,11 开始卸料，12开始装料
int8    region_id   #区域编号 1-装载区  2-卸载区  3-停车场
float64     velocity_limit  #区域限速
float64     start_position_x  #掉头task中间栅格规划起点坐标x
float64     start_position_y  #掉头task中间栅格规划起点坐标y
float64     start_position_heading  #掉头task中间栅格规划起点航向
float64     target_position_x  #目标点坐标x
float64     target_position_y  #目标点坐标y
float64     target_position_heading  #目标点航向
int8        target_position_type   #属性：1-装载区排队点,2-装载区装载点,3-卸载区排队点,
                                      #4-卸载点,5-区域出口点,6-区域入口点,7-其他区域排队点
string      target_area_name       #区域名
int8        road_number         #路段数
string[]    road_code           #本车道路网轨迹段
string[]    road_code_return    #对向车道路网轨迹段
float64[]   road_vel_limit      #路段文件对应限速值
float64[]   road_back_vel_limit  #后退路段文件对应限速值
int32[]     road_type            #路段文件对应类型 0-前进路段，1-后退路段
string      road_code_str          #发生任务终止后的路网路段编码
float64     road_code_position_x   #
float64     road_code_position_y
float64     road_code_position_heading
string      traj_file              #轨迹文件名称
int8[]      extra_commands      #数字数组，该action额外操作，1表示进入卸载点挡墙扫描，2表示离开卸载点挡墙扫描。   extra_operate
UnloadSpace[] unload_spaces     #对应 extraOperate.data.unloadSpace 列表
