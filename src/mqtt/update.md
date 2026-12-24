V1.16 新增接收调度下载地图指令
V1.17 座舱数据MQTT发送迁移，新增ADCU、IC、RDC话题
V1.18 新增与调度的ack、avoid消息握手机制
V1.19 新增连接情况log
V1.20 新增status发送log，发送失败log及连接失败log
V1.21 将缓冲区设置为INT MAX，并暂时取消IC，RDC，EXTRA等消息发布
V1.22 对周期性发送的话题增加是否连接判断，还原IC，RDC，EXTRA等信息发布，并暂时取消traj的消息发布
V1.23 更改触发型发布QoS为0，减少负载率
V1.24 更改backendreply协议
V1.25 新增backendreply订阅，解决ack和aviod的回复问题

V2.0  稳定测试版本
V2.1  新增GPSMsg中速度、加速度、实际曲率信息，供规划使用
V2.2  新增ActionData中區域出口點名稱信息areaName，供決策使用；优化log文件格式;新增plan_mode_state参数
V2.3  新增status中软件版本号


V     //新增建图车gps定位数据接收

V2.5  新增调度系统发送指令，掉头task中间栅格规划的起点，start_position_x，start_position_y，start_position_heading。20260114
V2.6  1、新增另外6台车，目前这一版本可以容纳9台车。2、解决JSON error 异常是因为JSON 解析库（nlohmann::json）在把收到的 payload 转成 C++ 变量时，发现某个“本应该是数字”的字段实际为 null，于是抛出
      type_error.302 – “type must be number, but is null”。20260122
V2.7  多车通信更新速度，在R档即agear == 2时，速度给负值，其余是正值。20260126
V2.8  新增挡墙信息的传递。20260629
V2.9  ActionData.msg消息文件新增extra_operate变量，相对应的程序都进行了修改。20260706
V3.0  TruckChassisStateCallBack回调函数中新增BuildVehicleSoftVersion()函数（新撰写在最开头）调用，用于输出底盘软件版本号，已仿真验证通过。20260810
V3.1  TruckWaypointsVisCallBack()回调函数，在else中,定义cli.Post("/grid/localWaypointGridPlanResult",新增局部规划路径。20260811
V3.2  新增两个mqtt主题+话题，包括1、distance/miningtruck/[machineID]话题，发送实时跟车距离；2、overTaking/miningtruck/[machineID]话题，发送是否强行超车信息。新增是否打滑信息。
      新增FollowDistance.msg和OverTaking.msg两个消息文件，新增/followDistance_info和/overTaking_info两个话题发布。20260820
V3.3  新增Topic: paintobstacle/miningtruck/[machineID]。调度系统在地图中指定需要绕障的障碍物轮廓信息。调度系统发布，单机接收，再转发。20260902
V3.4  新增调度系统指定障碍物输出给规划的的话题。通过paintobstacle/miningtruck/[machineID]进行数据接收，并通过RosPubPaintObstacleInfo()函数/planning_mqtt_detour_obstacles话题进行发布。20260908
V3.5  1、Topic: task/miningtruck/[machineID], 新增stateType任务状态，以及action中新增subStateType子状态字段，用于计算矿卡实时运行状态。20260914
      2、Topic: loadTask/miningtruck/[machineID],新增矿卡装载操作信息，用于计算矿卡实时运行状态。20260914
      3、Topic: ack/[machineID]、reply/miningtruck/[machineID]，新增type类型：12-loadTask，装载任务指令的ack与reply。20260914
V3.6  新增Topic: status/miningtruck/[machineID] 调度任务状态机-父状态码、调度任务状态机-子状态码、完整状态码 20260922，decision包中的TruckState.msg包新增parentStateCode、subStateCode、fullStateCode三个变量。20260922
V3.7  1、在task/miningtruck/[machineID]任务中，新增road_back_vel_limit和road_type两个变量，分别表示后退路段文件对应限速值、路段文件对应类型 0-前进路段，1-后退路段。20261014
      2、最新的CAN协议中下发的目标曲率转变为了目标转角，因此进行了相对应的程序修改。
V3.8  新增Topic: areaUpdate/miningtruck/[machineID]。矿卡发送给调度系统的排土场卸载区与装载区域更新范围。接收/perception/boundary_points话题（obstacle_msg::Point2DArray），按协议组装token、areaType、positions后发布，QoS 0。areaType固定为0-装载区，token保留为空字符串。20261109
