int32 type                          # 泊车任务类型, 0: 泊入, 1: 泊出
int32 region_id                     # 泊车区域编号, 0：
VehiclePose start_pose              # 泊车起始位姿,包含坐标,航向
VehiclePose target_pose             # 泊车目标位姿,包含坐标,航向
float64 forward_limit_vel           # 前向最大速度,单位:km/h
float64 backward_limit_vel          # 后向最大速度,单位:km/h
