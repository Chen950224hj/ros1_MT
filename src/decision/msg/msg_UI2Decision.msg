uint16        drive_mode_cmd           #驾驶模式 0-人工驾驶 1-自动驾驶 2-远程手动驾驶 3-远程自动驾驶 4-仿真模式
 
bool          collect_traj_cmd         #人工采集路点命令 0-关闭  1-启动
string        collect_traj_name        #人工采集路点文件名

uint16        plan_mode_cmd            #规划模式命令 1-栅格地图规划 2-路网路段规划 3-UI轨迹文件规划 

float64       tgt_x                    #目标点ｘ
float64       tgt_y                    #目标点ｙ
float64       tgt_yaw                  #航向角

string        local_traj_name          #本地路点文件名

string        roadnet_traj_name        #路网文件名
                                    
bool          trace_traj_cmd           #跟踪轨迹 0-关闭  1-启动

uint16        forward_limit_speed      #前向限速

uint16        backward_limit_speed     #后向限速

uint16        traj_speed               #跟踪速度

uint16        load_status              #带载状态 0-调度空/重载 1-本地空载 2-本地重载

bool          percept_switch           #是否关闭感知 0-开启  1-关闭
