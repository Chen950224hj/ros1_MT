#   设备执行任务的回执
int8                  type             #指令类型 1-task 2-command 3-switch 4-detour

string              task_id            #任务ID号

string              msg_id             #action ID号

int8                  status           #任务执行情况  0-执行成功 1-执行失败

uint32          task_error_code        #task执行情况 0-正常 0x01-规划失败-起点不在栅格区域 0x02-规划失败-目标点不在栅格区域 0x04-规划失败-算法错误 0x08-启动横向误差大
                                                                    #0x10-无法到达终点位置  0x20-位置发生移动不规划  0x40-接收到原地掉头路网序列 0x80-规划器未关闭接收到新任务
                                                                    #0x100-无法到达排土点(执行到排土点任务时车辆卡住)  0x200-无法到达装载点(执行到装载点任务时车辆卡住)

uint32          cmd_error_code         #cmd执行情况 0-正常 

uint32          switch_error_code      #switch执行情况 0-正常 0x01-自动驾驶切换失败

uint32          detour_error_code      #detour执行情况 0-正常 0x01-左右侧无法绕障 0x02-左右侧无法绕障 
