std_msgs/Header header
float64 current_x                          # 当前点x坐标
float64 current_y                          # 当前点y坐标
float64 current_yaw                        # 当前点航向
float64 current_v                          # 当前点速度
string current_road                        # 当前路段
int32 direction                            # 当前方向
float64 current_road_length                # 当前路段总长度
float64 dis2current_road_start             # 与当前路段起点的距离
int32 current_index                        # 当前位置索引号
int32 total_point_num                      # 当前任务总轨迹点数
float64 point_gap                          # 轨迹点间隔距离
#vehicle_plan/Point[] unreached_trajectory  # 未行驶轨迹
vehicle_plan/TrajectoryPoint[] unreached_trajectory  # 未行驶轨迹
