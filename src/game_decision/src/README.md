# 常用命令

创建包：catkin_create_pkg nash_decision_show std_msgs rospy roscpp



![冲突路口](image/冲突路口.jpg)

## 运行代码命令：
```
roslaunch compare compare.launch
```
## 约束条件：

速度约束  v_max = 15.0 m/s
加速度约束 a_min = -2.0 m/s², a_max = 2.0 m/s²

## 需要确定的参数：
```
Vehicle(double d, double v, double a, DriverType t): distance(d), speed(v), accel(a), type(t) {}
HD初始距离 39.0 m
IV初始距离 49.0 m
HD初始速度 12.5 m/s
IV初始速度 11.0 m/s
HD初始加速度 0.0 m/s²
IV初始加速度 0.0 m/s²

安全防撞时间间隔(s) t_th = 3.0
最大加速度(m/s²)  a_max = 2.0
最大减速度(m/s²)  a_min = -2.0

安全收益权重 alpha = 0.5
效率收益权重 beta = 0.3
舒适性收益权重 gamma = 0.2

最大影响距离 L_max = 100.0


驾驶员类型因子
保守型：DriverType::CONSERVATIVE 0.8
普通型：DriverType::NORMAL       1.0
冲动型：DriverType::AGGRESSIVE   1.2

时间步长 dt = 0.1

```