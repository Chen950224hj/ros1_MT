float64 travelled_distance              #规划距离
float64 goal_dis                        #离当前参考线终点距离
float64 control_lat_error               #控制误差
float64 plan_lat_error                  #车道偏差值
float64 reference_offset                #均衡碾压参考线偏离值
bool meet_flag                          #会车标志
bool car_following_model                #跟车标志
bool detour_flag                        #绕障标志: 决策下发的绕障(停障后绕障/自动绕障)正在执行
bool overtaking_flag                    #超车标志: 决策下发的强行超车(type=8)正在执行(底层同绕障, 两者互斥上报)
float64 computing_time                  #规划计算耗时
float64 yaw_error                       #航向偏差
float64 stop_dis                        #停车距离
TrajInfo current_road_limit             #实时路段号和限速值
