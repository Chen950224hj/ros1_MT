## 1. Compiler
 **C++11 or C++0x Compiler**
## 2.library
sudo apt-get install ros-melodic-costmap-*
sudo apt-get install ros-melodic-map-server
sudo apt-get install ros-melodic-tf
sudo apt-get install libeigen3-dev
sudo apt-get install libgoogle-glog-dev
## 3. Run Hybrid A Star
source devel/setup.bash
roslaunch global_plan run_global_plan.launch
## 4. input topic
/msg_decision2plan_trigger
/gps_data
/initialpose #仿真
/move_base_simple/goal #仿真
## 5. out topic
/run_global_plan/AliveMode #生命信号 (1:alive)
/run_global_plan/grid_path #栅格全局路径 (该话题里Plan_Status      0:“算法错误，规划失败” 1:“规划成功” 2:“当前起点碰撞风险，引导安全员驶离” 3：“当前目标点碰撞风险，重新设置目标点”
					         poses[]        轨迹点
						 directions[]   0：前进，1：后退，2：停
						 phi[] :        转角)
湘钢矿
起点(56.007,-3.465,184.9)
区域入口：(-32.808 , -4.47 , -0.090976弧度=-5.2度)
装载排队点: (-3.475,5.33,41.845)
装载点：(11.017 , 14.326 , 3.1454弧度=180.23142度)
卸载排队点：(4.932,-1.07,28.958)
卸载点：(44.57 , 5.234 , 5.257弧度=301.2度)
区域出口：(-14.221 , 39.33 , 2.057933弧度=118度)

rosbag record /Data_test /plan_info_ctrl /run_global_plan/grid_path
乌山矿
装载区入口：(519484.64 , 5476635.49 , 朝向：弧度，3.058384  角度，175.2325)
装载排队点: (x: 519476.37   y: 5476636.55   朝向：175.2325)
装载点1：(x: 519387  y: 5476610    朝向：-30)
装载点2：(x: 519396.068  y: 5476582.198   朝向：-28.5)
装载区出口：(x: 519484.14, y: 5476629.51, 朝向：弧度，-0.083209   角度，-4.7675)
