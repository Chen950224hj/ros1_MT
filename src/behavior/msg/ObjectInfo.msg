string      object_id       #目标车辆id,01-04
string      lane_id         #当前车道id,
float64     velocity        #速度
int8        direction
float64     lane_pos         #距离当前路段起点的距离
int8        narrow

#float64     distance        #路径距离，行驶方向前正后负
float64[3]  position        #坐标,[x,y,z]
float64[3]  acceleration    #加速度
#int8        scenario        #当前场景,0-巡航，1-跟车，2-会车，3-超车，4-绕障
#int8        task            #当前调度任务
#float64     interval
#int8        index

