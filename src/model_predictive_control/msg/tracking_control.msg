int32 Drive_mode  #驾驶室模式
float64 cur_x
float64 cur_y
float64 cur_yaw
float64 cur_vel
float64 cur_angle
float64 tar_x
float64 tar_y
float64 tar_yaw
float64 tar_vel
float64 tar_angle
int32 ctr_Gear   #档位
float64 ctr_vel  #目标车速
float64 ctr_angle  #目标转角
float64 TargetCurve #目标曲率
float64 Acc    #目标加速度
float64 Dec #减速度
int32 Parkcmd #手刹
int32 plan_mode
int32 unload_request
bool arrived_flag #0 未到达；1到达终点
#float64 heading
float64 pitch
#float64 roll
string date_time
int16 exceeding_speed_limit
int16 load_status
int16 cur_gear
float64 cal_time
float64 publish_time
int16 decision_state
int16 park_status
int16 is_stuck
int16 is_slip_flag
int16 fl_slip
int16 fr_slip
int16 rl_slip
int16 rr_slip
float64 eror
int16 stucking_flag
int16 turn_light_enable #转向灯
int16 LowBeamReq #近光灯
int16 HighBeamReq #远光灯
int16 BlindLampReq #盲区灯
int16 FrontWorkLampReq  #前工作照明灯
int16 HornReq #喇叭
int16 PlatWorkLampReq #平台工作照明灯
int16 FogLampReq #雾灯
float64 end_dis #规划路段终点距离
int16 plan_size #规划轨迹数量
bool replan_required #重规划
bool plan_vel_normal #规划速度异常：1异常0正常
int16 present_index
bool plan_message_error #0 正常；1异常
int16 gear_fail #0 正常；1异常
int16 is_redundant_brake
float64 SteerOffset_Est #测试前轮转角offset，卡尔曼估计法
float64 SteerOffset_WinEst #测试前轮转角offset,窗口均值法