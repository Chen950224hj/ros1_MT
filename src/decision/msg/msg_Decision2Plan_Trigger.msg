bool          collect_traj_cmd              #采集路点 #0-关闭  1-启动
string        collect_traj_name             #人工采集路点文件名

uint16        plan_mode     	            #0-无规划任务 1-栅格地图规划 2-路网路段规划  3-UI轨迹点规划 4-调度轨迹点规划 
uint16        track_sync_cnt                #轨迹跟踪同步计数           

string        ui_traj_name                  #UI轨迹文件名

float64       tgt_x                         #目标点ｘ
float64       tgt_y                         #目标点ｙ
float64       tgt_yaw                       #目标点航向角
int8             tgt_type                   #目标点类型 1-装载区排队点 2-装载点 3-卸载区排队点 4-卸载点 5-区域出口点
string         tgt_area_name                #目标区域名

uint16        road_num                      #路段数目
string[]      road_sequeue                  #路段序列
uint16[]     road_vel_limit                 #路段限速

uint16        grid_forward_limit_speed      #栅格前向限速
uint16        grid_backward_limit_speed     #栅格后向限速
uint16        road_forward_limit_speed      #路网前向限速
uint16        road_backward_limit_speed     #路网后向限速
uint16        traj_speed                    #跟踪速度

string        dispatch_traj_name            #调度轨迹文件名

float64       line_offset                   #参考线整体偏移，左正右负(m)






