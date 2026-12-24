std_msgs/Header header
string frame_id                                 # 车辆id标识
VehiclePose vehicle_pose                        # 其它车辆当前位姿
float64 vel                                     # 车辆速度
float64 acc                                     # 车辆加速度
float64 angle                                   # 车辆转角
TrajectoryPoint[] unreached_trajectory          # 规划未行驶路径（路网：6s未行驶路径；栅格：未行驶的整条路径）