float64 obs_dis                     #障碍物距离   说明：obs_dis ≤30&横向距离侵入车道记录转发轮廓信息，轮廓为白色，障碍物停车状态触发，轮廓为红色
float64 per_start_s                 #感知障碍物轮廓横向最近点
float64 per_end_s                   #感知障碍物轮廓横向最远点
float64 per_start_l                 #感知障碍物轮廓纵向最近点
float64 per_end_l                   #感知障碍物轮廓纵向最远点
float64 mqtt_start_s                #mqtt障碍物轮廓横向最近点
float64 mqtt_end_s                  #mqtt障碍物轮廓横向最远点
float64 mqtt_start_l                #mqtt障碍物轮廓纵向最近点
float64 mqtt_end_l                  #mqtt障碍物轮廓纵向最远点
DynamicObject outline_obs           #障碍物停车信息（id/类型/轮廓）
