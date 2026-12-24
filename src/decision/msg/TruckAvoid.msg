# 无人矿卡感知障碍物发送信息到调度
string            task_id         #任务ID号

float64[3]        position        #GPS坐标x、y、z
float64           heading         #航向角

float64           obs_dis         #障碍物中心点与车头距离
float64           obs_x           #障碍物中心点坐标X
float64           obs_y           #障碍物中心点坐标Y
int32             obs_type        #-1为未知，０为人，１为车，２为碎石

string            time            #-时间戳