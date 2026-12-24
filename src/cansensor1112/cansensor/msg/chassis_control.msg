#线控底盘控制协议——变量定义
float64 TargetThrottle        #IPC目标油门开度         取值范围：0～100
float64 TargetDec             #IPC目标车辆减速度       取值范围：-20.47～20.47
int8 TargetGear               #IPC目标档位            0：N，1：D，2：R，3：预留
float64 TargetCurverature     #IPC目标曲率            取值范围：-8032～8031.8
int8 Parkcmd                  #IPC驻车请求            0释放驻车，1请求驻车
int8 IPC_RedunBrkReq          #IPC冗余制动请求         取值范围：0～3
int8 IPC_VehStartReq          #IPC车辆启动请求         取值范围：0～3
int8 auto_driving_enable      #IPC自动驾驶请求         取值范围：0～3   0不允许，1允许
int8 IPC_live_count           #IPC生命信号            取值范围：0～15
int8 IPC_BrkCtrlMode          #IPC制动控制方式         取值范围：0～3
float64 IPC_EBSDeceReq        #IPC EBS减速度请求       取值范围：-20.47～20.47
float64 IPC_ElecTqPctReq      #IPC电制动扭矩百分比请求  取值范围：0～100
float64 IPC_RtdTqPctReq       #IPC缓速器扭矩百分比请求  取值范围：0～100
int8 IPC_WireCalibReq         #IPC线控标定请求         取值范围：0～3  0：无请求，1：请求进入线控标定，2、3：预留
int8 IPC_WireCalibGearEna     #IPC线控标定档位使能      0：不使能，1：使能
int8 IPC_WireCalibThroEna     #IPC线控标定油门使能      0：不使能，1：使能
int8 IPC_WireCalibBrkEna      #IPC线控标定制动使能      0：不使能，1：使能
int8 IPC_WireCalibParkEna     #IPC线控标定驻车使能      0：不使能，1：使能
int8 IPC_WireCalibSteerEna    #IPC线控标定转向使能      0：不使能，1：使能
int8 IPC_AutoDrvSwSta         #IPC自动驾驶开关状态      0：关闭，1：开启
int8 turn_light_enable        #IPC转向灯请求命令        0：未请求，1：请求左转灯，2：请求右转灯，3：请求双闪灯
int8 LowBeamReq               #IPC近光灯请求           0：关闭，1：开启
int8 HighBeamReq              #IPC远光灯请求           0：关闭，1：开启
int8 BlindLampReq             #IPC盲区工作照明灯请求    0：关闭，1：开启
int8 FrontWorkLampReq         #IPC前工作照明灯请求      0：关闭，1：开启
int8 PlatWorkLampReq          #IPC平台工作照明灯请求     0：关闭，1：开启
int8 FogLampReq               #IPC雾灯请求             0：关闭，1：开启
int8 HornReq                  #IPC喇叭请求             0：关闭，1：开启
int8 IPC_PositionLampReq      #IPC示廓灯请求            0：关闭，1：开启
int8 IPC_RotWarnLampSta       #IPC旋转警灯请求          0：关闭，1：开启
int8 IPC_AxleDiffValveSta     #IPC轴差速阀请求          0：关闭，1：开启
int8 IPC_WiperReq             #IPC雨刮请求(车载端不支持，预留) 0：关闭，1：雨刮慢档，2：雨刮快档，3：雨刮间歇档
int8 IPC_EACReq               #IPC空调控制请求   0:无请求,1:制冷低档,2:制冷中档,3:制冷高档,4:制热低档(预留),5:制热中档(预留),6:制热高档(预留)
int8 unload_request           #IPC货箱控制请求   0:货箱控制关闭,1:货箱举升,2:货箱保持,3:货箱回落
int8 load_status              #IPC装载状态      0:无效，1：空载，2：满载，3：半载
int8 IPC_VehMode              #车辆模式控制      0:不控制，1:混动禁止模式，2:纯电模式，3:停车发电模式
int8 IPC_OilTankChangCmd      #主副油箱切换控制   0:不控制,1:切换至主油箱,2:切换至副油箱,3:保留
