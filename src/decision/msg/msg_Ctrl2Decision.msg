uint32        life_count                   #生命信号 周期性递增，达到最大值翻转 

bool          exceeding_speed_limit   	   #是否超速 0-未超速 1-超速

bool          is_stuck                     #是否卡住 0-未卡住 1-卡住

bool          is_plan_vel_normal           #规划速度是否异常  0-正常 1-异常

bool          plan_message_error           #规划话题无消息  0-正常 1-异常

bool          start_shift_normal           #启动挂挡是否异常  0-正常 1-异常
                                       
bool          is_slip                      #是否打滑  0-正常 1-打滑
