float64 x
float64 y
float64 v
float64 yaw
float64 angle
int32 present_index
int32 plan_mode # 1是栅格，2是路网，3是轨迹文件，100是障碍物停车， 101是故障停车，102是紧急停车
int32 path_point_num
int32 current_path_num
int32 total_path_num
float64 max_a  #need
float64 min_a   #neede
float64 max_v   #need
float64 min_v    #need
float64 ped_a  # 停障减速度
float64 latError_dis # 横向位置误差

bool replan_required

vehicle_plan/TrajectoryPoint[] trajectory_points
