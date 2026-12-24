int32 type                          # 泊车任务类型, 0: 泊入, 1: 泊出 
geometry_msgs/Pose pose             # 泊车目标位姿,包含坐标,航向
float64 forward_limit_vel           # 前向最大速度,单位:km/h
float64 backward_limit_vel          # 后向最大速度,单位:km/h
