uint32      life_count               #生命信号 周期性递增，达到最大值翻转 

bool 		auto_drive_allow  		 #自动驾驶申请：0-自动驾驶不允许 1-自动驾驶允许

uint8  		dump_action	          	 #车斗动作 0-未请求卸货 1-举升 2-保持 3-回落

uint8  		load_status	          	 #带载状态 0-默认 1-空载 2-重载

uint8  		horn_req    	         #喇叭请求 0-关闭  1-开启

uint8  		low_beam_req	         #近光灯请求 0-关闭  1-开启

uint8  		high_beam_req	         #远光灯请求 0-关闭  1-开启

uint8  		blind_Lamp_req	         #盲区照明灯请求 0-关闭  1-开启

uint8  		front_work_lamp_req	     #前工作照明灯请求 0-关闭  1-开启

uint8  		plat_work_lamp_req	     #IPC平台工作照明灯请求 0-关闭  1-开启

uint8  		fog_lamp_req          	 #雾灯请求 0-关闭  1-开启

uint8  		is_redundant_brake	     #是否启动冗余制动 0-关闭  1-开启

float64     total_weight             #货物、货箱总重量  0～655.35   T

uint8       front_left_wheel_slip    #前轴左轮  0-不打滑 1-打滑 

uint8       front_right_wheel_slip   #前轴右轮  0-不打滑 1-打滑 

uint8       rear1_left_wheel_slip    #后轴1右轮 0-不打滑 1-打滑 

uint8       rear1_right_wheel_slip   #后轴1右轮 0-不打滑 1-打滑 

uint8       rear2_left_wheel_slip    #后轴2左轮 0-不打滑 1-打滑 

uint8       rear2_right_wheel_slip   #后轴2右轮 0-不打滑 1-打滑 




