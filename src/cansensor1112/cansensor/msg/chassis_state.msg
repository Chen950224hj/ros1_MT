#线控底盘反馈信号——变量定义
Header header
int32 Auto_Drive_Ready         #ADCU自动驾驶准备状态    0：没准备好，1：已准备好
int8 ADCU_Drive_Mode           #驾驶模式               0：人工驾驶，1：自动驾驶，2：线控标定，5：下线调检模式
int32 park_status              #驻车状态               0不可获取，1挂上，2释放，3错误
int8 ADCU_KeyOnSta             #钥匙KeyOn状态          0：无效，1;有效
int8 ADCU_EmergStopSwSta       #急停开关状态            0：无效，1;有效
float64 ADCU_BrkPedPos         #制动踏板开度            0~100
float64 ActualCurverature      #ADCU转发实际曲率 （实际曲率）              取值范围：-8032～8031.75
int32 EHPS_Operation_State     #外部控制模式  0:off关闭，1:ready就绪， 2：steering wheel torque方向盘扭矩叠加 ，3：steering angle角度模式，4：cancel取消，5：error错误   ～～～～～变了
float64 ADCU_CurrPwr           #驱动系统瞬时功率     ～～～～新增
int32 live_count               #ADCU生命信号               取值范围：0～15
float64 ADCU_OutShaftTq        #变速箱输出轴扭矩       -25000～35000
float64 ADCU_OutShiftSpd       #变速箱输出轴转速       0~8031.875
float64 ActualSpeed            #ADCU车速信号（当前车速 ）    取值范围：0～200
float64 ADCU_ActAccPedPos      #真实油门踏板开度   0～100
int32 ActualGear               #ADCU实际挡位（当前档位）  0：N，1：D，2：R，3：预留
float64 ADCU_THCU_CurrentGear  #变速箱实际档位
float64 ADCU_SCU_ReqGear       #换档杆档位  0x00:N档，0x63:M-，0x64:M，0x65:M+，0x2B:R档，0xC1:D档，0xFB:P档
float64 ADCU_AMTSpd            #AMT总成转速     -30000～30000     ～～～～～～变化了
int8 ADCU_AMTActTq             #AMT总成实际扭矩   -30000～30000    ～～～～～～变化了
int8 wagon_status             #货箱状态    0货箱未控制，1举升中，2举升上限，3保持，4回落中，5回落到底，6货箱控制系统故障，7预留
int8 ADCU_WagonBoxPos         #货箱位置    0货箱下放到位，1货箱中间位置，2货箱举升到位，3异常
int8 ADCU_AxleDiffValveSw     #轴差速开关  0无效，1有效
int8 ADCU_EBS_ABS_Actv        #ABS激活状态  0：非运行状态，1：运行状态，2：保留，3：无效值
int32 foundation_brake        #EBS常规制动        0没有使用常规制动，1正在使用常规制动，2保留，3无效
int8 ADCU_EBS_XBRSystemSta    #XBR系统状态  0：接受任何外部制动请求，1：仅接受XBR最高优先级，2：不接受外部请求，3：不支持
int8 ADCU_EBS_XBRActiveCtrlMode  #XBR主动控制模式 0：没有执行刹车请求，1：执行司机的脚刹,没有外部制动，2：XBR加速控制的附加模式被执行，3：XBR加速控制的最大模式被执行，4～14：预留，15：不支持
int8 EPB_System_State        #EPB无人驾驶响应状态     0:Driverless not Ready,1：Driverless Ready，2：Driverless Active,3:Not available
int8 ADCU_EPB_ParkBtSwSta    #EPB面板驻车启动开关状态  0:无效，1：有效
int8 ADCU_EPB_RelsBtSwSta    #EPB面板驻车释放开关状态   0:无效，1：有效
float64 ADCU_SteerOilPress_Mpa  #转向系统液压油压力    0~40.95
float64 ADCU_OilTemp_deg        #液压油温度          -40~215
int8 ADCU_FaultLvl_EBS       #EBS故障等级   0:无故障，1：一级故障（轻微），2：二级故障（严重），3：保留
int8 ADCU_FaultLvl_EPB       #EPB故障等级   0:无故障，1：一级故障（轻微），2：二级故障（严重），3：保留
int8 ADCU_FaultLvl_EHI       #EHI故障等级   0:无故障，1：一级故障（轻微），2：二级故障（严重），3：保留
int8 ADCU_FaultLvl_Rtd       #缓速器故障等级 0:无故障，1：一级故障（轻微），2：二级故障（严重），3：保留
int32 ADCU_FaultCode         #ADCU故障码(线控系统)    多个故障同时存在时轮询发送故障码
int8 ADCU_FaultLvl           #ADCU故障等级(线控系统)   0:无故障，1：一级故障（轻微），2：二级故障（严重），3：保留
int8 ADCU_Z_OilTankSta       #主副油箱状态   0：无效，1：主邮箱，2：副邮箱，3保留
int8 ADCU_Z_Rtd_WorkCondition     #缓速器具备工作条件  0:不具备，1：具备
int8 ADCU_EmergencySteeringSta    #应急转向电机开启状态   0：未开启， 1：开启
int32 ADCU_HwVerNum          #硬件版本号     0～63   若开发阶段号为1，版本信息显示为“硬件版本号-开发阶段号-版本迭代号-年月日”
int32 ADCU_MajVerNum         #主版本号       0～63
int32 ADCU_MinVerNum         #子版本号       0～63
int32 ADCU_ReVerNum          #修订版本号      0～63
int32 ADCU_DevelopStageNum   #开发阶段号     0～7   若开发阶段号为其它，则版本信息显示方式为“硬件版本号-主版本号-子版本号-修订版本号-年月日”
int32 ADCU_VerIteraNum       #版本迭代号     0～8191
int32 ADCU_YearNum           #ADCU软件年份   0～63      显示数字+2000,比如2024
int32 ADCU_MonthNum          #ADCU软件月份   0～15
int32 ADCU_DayNum            #ADCU软件日期   0～63
int32 ADCU_AutoDrvNotRdyReason  #自动驾驶无法进入原因  0～255   多个原因同时存在时轮询发送: 1:钥匙KeyOn关闭 2:急停开关打开 3:档位非空档 4:未处于停车状态 5:取力开关打开 6:ADCU二级故障
                                #7:发动机转速过低 8:THCU末Ready 9:THCU二级故障 10:刹车踏板踩下 11:EPB驻车拉起开关有效 12:EPB驻车释放开关有效 13:EHI处于安全模式 14:智驾目标档位非空档
                                #15:智驾目标油门开度不为0 16:智驾请求释放驻车 17:智驾请求货箱卸货 18:THCU线控档位模式未Ready 19:THCU线控驱动模式未Ready 20:THCU线控电制动模式未Ready
                                #21:EPB无人驾驶状态未Ready
int32 ADCU_AutoDrvExistReason   #自动驾驶退出原因   0～255   多个原因同时存在时轮询发送: 1:智驾请求退出自动驾驶 2:智驾控制器通讯故障 3:钥匙KeyOn关团 4:急停开关打开 5:发动机转速过低
                                #6:THCU挿Ready 7:THCU二级故障 8:ADCU二级故障 9:刹车普板摆下 10:EPB驻车拉起开关有效 11:EPB驻车释放开关有效 12:EHI退出线控模式 13:THCU线控档位模式未Ready
                                #14:THCU线控驱动模式未Ready 15:THCU线控电制动模式未Ready 16:EPB无人驾驶状态未Ready 17:EBS不接受XBR外部请求
float64 ADCU_LowBatVolt         #ADCU检测到的蓄电池电压   0～50
int32 ADCU_WireSysFaultDevice  #线控系统部件编号     线控系统故障码:部件编号-故障码    0~255
int32 ADCU_WireSysFaultCode    #线控系统故障码       线控系统故障码:部件编号-故障码    0~255
int32 THCU_SysAvaiDrvTq        #动力系统可用驱动扭矩   0～65535
int32 THCU_SysAvaiBrkTq        #动力系统可用回馈扭矩   0～65535
float64 ADCU_AccPedPos         #油门踏板开度     0~100
int8 THCU_VehReadySta          #整车Ready状态        Ready有效表示整车动力系统就绪,0:未Ready,1:Ready,其它:无效
int8 THCU_VehFaultSta          #整车故障状态(动力系统) 0:无故障,1:一级故障(报警),2:二级故障(跛行),3:三级故障(禁行)
int8 THCU_WireCtrlGearMode     #线控档位模式反馈      0:未准备就绪,1:准备就绪,2:激活,3:保留
int8 THCU_WireCtrlDrvMode      #线控驱动模式反馈      0:未准备就绪,1:准备就绪,2:激活,3:保留
int8 THCU_WireCtrlBrkMode      #线控电制动模式反馈    0:未准备就绪,1:准备就绪,2:激活,3:保留
int8 THCU_VehMode            #车辆模式反馈          0:THCU自动控制,1:混动禁止模式,2:纯电模式,3:停车发电模式
int8 THCU_LiveCnt            #VCU生命信号         0~15循环发送
float64 THCU_IM_MotSpd       #IM电机转速 rpm  -30000～35535
float64 THCU_TM_MotSpd       #TM电机转速 rpm  -30000～35535
float64 THCU_IM_MotTq        #IM电机扭矩 Nm   -30000～35535
float64 THCU_TM_MotTq        #TM电机扭矩 Nm   -30000～35535
float64 VCU_MCU1_MotTrq      #电机1实际扭矩    -30000～30000
float64 VCU_MCU1_MotSpd      #电机1实际转速    -12000～12000
float64 VCU_MCU2_MotTrq      #电机2实际扭矩    -30000～30000
float64 VCU_MCU2_MotSpd      #电机2实际转速    -12000～12000
float64 VCU_MCU1_MCUTemp     #电机控制器温度   -40～215
float64 VCU_MCU1_MotTemp     #电机温度        -40～215
float64 VCU_MCU2_MCUTemp     #电机控制器温度   -40～215
float64 VCU_MCU2_MotTemp     #电机温度        -40～215
int8 BMS_LowInsRes           #绝缘报警
int8 BMS_ChrgMode1           #电池1充电状态
int8 BMS_ChrgMode2           #电池2充电状态
int8 BMS_DCGunConectSta1     #充电枪1连接状态
int8 BMS_DCGunConectSta2     #充电枪2连接状态
int8 BMS_LowSOC              #SOC过低报警
int8 BMS_PackFireWarn        #火灾报警
int8 BMS_OverTemp            #电芯温度过高报警
float64 BMS_PackInsideVolt   #电池端高压(主继电器内侧)
float64 Total_current_of_battery_pack1  #电池包1总电流
float64 Total_current_of_battery_pack2  #电池包2总电流
float64 BMS_AvgTemp1   #电芯1温度平均值
float64 BMS_AvgTemp2   #电芯2温度平均值
float64 BMS_MaxTemp1   #电芯1温度最大值
float64 BMS_MinTemp1   #电芯1温度最小值
float64 BMS_MaxTemp2   #电芯2温度最大值
float64 BMS_MinTemp2   #电芯2温度最小值
float64 BMS1_SOC       #电池包1SOC
float64 BMS2_SOC       #电池包2SOC
float64 BMS_PsvInsRes1   #电池包1正极绝缘值
float64 BMS_NegInsRes1   #电池包1负极绝缘值
float64 BMS_PsvInsRes2   #电池包2正极绝缘值
float64 BMS_NegInsRes2   #电池包2负极绝缘值
float64 B2V_AvailInpulseDischrgCurr    #BMS允许的脉冲放电电流
float64 B2V_AvailInpulseChrgCurr       #BMS允许的脉冲回充电流
float64 B2V_AvailFollowChrgCurr        #BMS允许的持续回充电流
float64 B2V_AvailFollowDishrgCurr      #BMS允许的持续充放电电流量
float64 BMS_MainPos1Rlysta   #主正1继电器温度
float64 BMS_MainPos2Rlysta   #主正2继电器温度
float64 BMS_MainNeg1Rlysta   #主负1继电器温度
float64 BMS_MainNeg2Rlysta   #主负2继电器温度
int8 THCU_PTOSwSta           #取力器开关状态   0:开关关闭，1：开关打开，2：无效，3：无效
int8 THCU_PTOReq             #取力器请求      0:没有取力器工作需求，1:有取力器工作需求，3:无效
int8 THCU_PTOSta             #取力器状态      0:取力器断开，1:取力器结合，3:无效
int8 THCU_FaultLvl_BMS       #BMS故障等级     0:无故障，1：一级故障（轻微），2：二级故障（一般），3：三级故障（严重）
int8 THCU_FaultLvl_IMMot     #IM电机故障等级   0:无故障，1：一级故障（轻微），2：二级故障（一般），3：三级故障（严重）
int8 THCU_FaultLvl_TMMot     #TM电机故障等级   0:无故障，1：一级故障（轻微），2：二级故障（一般），3：三级故障（严重）
int8 THCU_FaultLvl_TCU       #TCU故障等级     0:无故障，1：一级故障（轻微），2：二级故障（一般），3：三级故障（严重）
int8 THCU_FaultLvl_HCU       #HCU故障等级     0:无故障，1：一级故障（轻微），2：二级故障（一般），3：三级故障（严重）
int8 THCU_FaultLvl_CCU       #CCU(离合器)故障等级  0:无故障，1：一级故障（轻微），2：二级故障（一般），3：三级故障（严重）
int8 THCU_FaultLvl_Eng       #发动机故障等级       0:无故障，1：一级故障（轻微），2：二级故障（一般），3：三级故障（严重）
float64 THCU_VehSpd          #车速     0～200km/h
float64 THCU_VehFaultCode    #整车故障码(动力系统)  0~65536  多个故障同时存在时轮询发送故障码
float64 WS_TotalWeight        #拉货总重量          ～～～～新增
float64 VCU_PwrLmt           #驱动系统最大功率    ～～～～新增
float64 VCU_CurrPwr          #驱动系统瞬时功率    ～～～～新增
float64 VCU_AvgEleConsp      #平均功耗          ～～～～新增
float64 VCU_DrvRange         #续驶里程         ～～～～新增
float64 VCU_RtdOilTemp       #缓速器油温       ～～～～新增
float64 VCU_RtdWaterTemp     #缓速器水温      ～～～～新增
float64 IC_BatSOC            #电池电量             0~100%
float64 IC_FuelLevel         #燃油液位百分比(主油箱) 0~100%
float64 IC_VehSpd            #车速                 km/h   需发送带小数点的车速(高精度)
int8 IC_BrkPressLowWarn      #制动压力低报警        0:无效，1：有效
int8 IC_UpGradeCmd           #仪表升级指令          0：无指令，1：确认升级，2：延迟升级，3：取消升级
float64 IC_EngOilPress       #机油压力             0～1000Kpa
float64 IC_EngWaterTemp      #发动机冷却液温度       -40～215deg
float64 IC_BatTemp           #电池温度              -40～215deg
float64 IC_FuelLevel_Aux     #燃油液位百分比(副油箱)      0～100%
float64 IC_FrontPress        #行车制动器气压回路1 (前桥)   0～2000Kpa
float64 IC_RearPress         #行车制动器气压回路2 (后桥)   0～2000Kpa
float64 IC_TripDistance      #小计里程       0～526385151.90Km
float64 IC_TotalDistance     #累计里程       0～526385151.90Km
float64 IC_TotalHours        #累计运行时间    0～526385151.9        ～～～～新增
int8 ADCU_HighBeamSta        #远光灯状态     0：关闭，1：开启
int8 ADCU_LowBeamSta         #近光灯状态     0：关闭，1：开启
int8 LCC_PositionLampSta     #示廓灯状态     0：关闭，1：开启         ～～～～新增
int8 ADCU_FogLampSta         #雾灯状态       0：关闭，1：开启
int8 ADCU_BlindLampSta       #盲区/后部工作照明灯状态    0：关闭，1：开启
int8 ADCU_FrontWorkLampSta   #前工作照明灯状态          0：关闭，1：开启
int8 LCC_HornAirSta          #气喇叭状态               0：关闭，1：开启
int8 LCC_LeftTurnSta         #左转向灯状态             0：关闭，1：开启
int8 LCC_RightTurnSta        #右转向灯状态             0：关闭，1：开启
int8 LCC_BrkLampSta          #制动灯状态               0：关闭，1：开启
int8 LCC_PlatWorkLampSta     #平台工作照明灯状态        0：关闭，1：开启
int8 LCC_BackupLampSta       #倒车灯+倒车蜂鸣器状态     0：关闭，1：开启
int8 LCC_WagonBoxUpWorkSta   #货箱举升电磁阀状态        0：关闭，1：开启
int8 LCC_WagonBoxDownWorkSta #货箱下降电磁阀状态         0：关闭，1：开启
int8 LCC_RotWarnLampSta      #旋转警灯状态              0：关闭，1：开启
int8 LCC_AxleDiffValveSta    #轴差速阀状态              0：关闭，1：开启
int8 LCC_HornElcSta          #电喇叭状态                0：关闭，1：开启
int8 LCC_PTOValveSta         #取力器阀状态              0：关闭，1：开启       0：关闭，1：开启
int8 LCC_EACWorkSta          #空调运行状态     0:无请求，1:制冷低档，2:制冷中档，3:制冷高档，4:制热低档(预留)，5:制热中档(预留)，6:制热高档(预留)
int8 LCC_RedunBrkSta         #冗余制动电磁阀状态    0:冗余制动关闭，1:冗余制动开启，2:预留，3:预留
float64 EBS_FrontAxle_AvgSpd     #前轴平均速度             0～250.996km/h
float64 EBS_FrontAxleLeft_RelSpd     #前轴左轮相对速度     -7.8125~7.8125km/h
float64 EBS_FrontAxleRight_RelSpd     #前轴右轮相对速度    -7.8125~7.8125km/h
float64 EBS_RearAxle1Left_RelSpd     #后轴1左轮相对速度    -7.8125~7.8125km/h
float64 EBS_RearAxle1Right_RelSpd     #后轴1右轮相对速度   -7.8125~7.8125km/h
float64 EBS_RearAxle2Left_RelSpd     #后轴2左轮相对速度    -7.8125~7.8125km/h
float64 EBS_RearAxle2Right_RelSpd     #后轴2右轮相对速度   -7.8125~7.8125km/h
float64 EBS_FrontAxleLeft_BrkPress     #制动压力前桥左      0~1250kPa
float64 EBS_FrontAxleRight_BrkPress     #制动压力前桥右     0~1250kPa
float64 EBS_RearAxle1Left_BrkPress     #制动压力后桥1左     0~1250kPa
float64 EBS_RearAxle1Right_BrkPress    #制动压力后桥1右     0~1250kPa
float64 EBS_RearAxle2Left_BrkPress     #制动压力后桥2左     0~1250kPa
float64 EBS_RearAxle2Right_BrkPress    #制动压力后桥2右     0~1250kPa
float64 EBS_RearAxle3Left_BrkPress     #制动压力后桥3左     0~1250kPa
float64 EBS_RearAxle3Right_BrkPress    #制动压力后桥3右     0~1250kPa
float64 EBS_FrontLeftWheelSpeed        #前轴，左轮轮速      0~250.996     ～～～～新增
float64 EBS_FrontRightWheelSpeed       #前轴，右轮轮速      0~250.996     ～～～～新增
float64 EBS_RearLeftWheelSpeed         #后轴，左轮轮速      0~250.996     ～～～～新增
float64 EBS_RearRightWheelSpeed        #后轴，右轮轮速      0~250.996     ～～～～新增
float64 TPMS_TireLocation              #轮胎ID   Commemt备注高四位为轴位置,从前往后,从0开启,一轴从0开始编号;低四位为轮胎位置,从左到右,从0开启,最左侧轮从0开始编号;
float64 TPMS_TirePress                 #轮胎压力 kPa 0x00-0xFA:有压力版本，0xFB-0xFC:未使用，0xFD:未使用，0xFE:错误，0xFF:上电前无胎压数据
float64 TPMS_TireTemp                  #轮胎温度 °C  0x00-0xFAFF:有温度版本，0xFB00-0xFDFF:未使用，0xFE00-0xFEFF:错误，0xFF00-0xFFFF:上电前无胎温数据
int8 TPMS_TireSensorVoltFault          #胎压传感器供电故障   0:无故障，1:故障，2:低电量报警，3:不支持
int8 TPMS_TireSta                      #轮胎状态    0:无故障，1:轮胎漏气报警，2:传感器信号丢失，3:不支持
float64 TPMS_TireSensorSta             #车轮传感器状态  0:未安装传感器，1:安装传感器，2:上电前无数据，3:不支持
float64 TPMS_TireAirLeakageRate        #轮胎漏气速率  0x00-0xFAFF:有数据版本，0xFB00-0xFDFF:未使用，0xFE00-0xFEFF:错误，0xFF00-0xFFFF:不可用
int8 TPMS_TirePressWarn                #轮胎气压报警  0:正常，1:低压报警，2:超低压报警，3:高压报警，0x4-0x5:不支持，6:传感器故障，7:不可用
int8 TPMS_TireTempWarn                 #轮胎温度报警  0:正常，1:高温报警，2-5:不支持，6:传感器故障，7:不可用
int8 TPMS_TireProofSta                 #轮胎防爆装置状态 0:未安装防爆应急安全装置，1:已安装防爆应急安全装置，2:不支持，3:防爆应急安全装置故障
int8 ACC_ZeroCorSta                    #零位校准状态  0:未校准，1:已校准，2:校准过程中，3:本次校准结果无效
int8 ACC_TurnFlag                      #转向标志     0:无转向，1:有转向，2:预留，3:无效
float64 ACC_AccsrAxisX                 #X轴加速度(纵向)     汽车长度方向,指向车尾为正    m/s2
float64 ACC_AccsrAxisZ                 #Z轴加速度(垂直方向)  汽车高度方向,垂直水平面向上为正  m/s2
float64 ACC_AccsrAxisY                 #Y轴加速度(横向)   汽车宽度方向,指向驾驶方向右侧为正   m/s2
float64 ACC_Error                      #传感器故障    0:无故障，1:传感器芯片故障
int8 EPB_ParkBrkSta           #驻车系统状态        ～～～～新增
int8 EPB_AHBrkStatus          #临停制动状态        ～～～～新增
int8 EPB_AHParkActive         #临停激活状态        ～～～～新增
int8 EPB_WorkMode             #EPB工作模式        ～～～～新增
int8 EPB_ErrCode              #故障码        ～～～～新增
int8 EPB_ChildLockActive      #童锁开关状态        ～～～～新增
int8 EPB_LowPressUnparkLmt    #低压释放限制        ～～～～新增
int8 EPB_ResponsePriority     #响应优先        ～～～～新增
int8 EPB_IdepedtBraOly        #挂车功能        ～～～～新增
int8 EPB_PrakBraForcTest      #        ～～～～新增
int8 EPB_DriveHillStatus      #        ～～～～新增
int8 EPB_BrkSwitch            #EPB制动开关        ～～～～新增
int8 EPB_ParkBtSwitch         #驻车开关状态        ～～～～新增
int8 EPB_RelsBtSwitch         #缓解开关状态        ～～～～新增
int8 EPB_AHBtSwitch           #临停开关状态        ～～～～新增
int8 EPB_IdepedtBtSwitch      #        ～～～～新增
int8 EPB_ForcTestBtSwitch     #        ～～～～新增
int8 EPB_DriverlessSysSta     #无人驾驶响应状态        ～～～～新增
int8 EPB_WarningStatus        #警告状态        ～～～～新增
float64 EPB_ParkBrkPress      #驻车气压        ～～～～新增
float64 BMS_TotChrgEngy       #累计充电电量 0~1677721.4
float64 BMS_TotDchrgEngy      #累计放电电量
float64 BMS_SnglChrgEngy      #单次充电电量
float64 BMS_MaxUcell          #电芯电压值最大值
float64 BMS_MaxUcellCSCNo     #电芯电压最大值所在CSC编号
float64 BMS_MaxUcellPos       #电芯电压最大值所在CSC内单体编号
float64 BMS_AvgUcell          #电芯电压平均值
float64 BCM_Oilpressure       #转向液压油压
float64 EHI_ReqSpoolPos       #请求阀芯位置
float64 EHI_ActSpoolPos       #实际阀芯位置
float64 EHI_WheelAngle1Volt   #车轮转角1电压值
float64 EHI_WheelAngle2Volt   #车轮转角2电压值
int8 Rtd_CtrlSta              #缓速器控制状态
float64 Rtd_ActTq             #缓速器实际扭矩
float64 Rtd_DrvReqTq          #缓速器驾驶请求扭矩
float64 Rtd_MaxAvaiTq         #缓速器可工作的最大力矩
int8 Rtd_HighTempSta          #缓速器高温信息   0：缓速器线圈温度正常；1：缓速器高温




#int8 Rtd_TqMode                        #缓速器转矩方式    0:no request,1:operator selection(制动档),2:cruise control(恒速档),7:ABS is active(ABS限制),8:torque limiting(油水温超限),10:brake system(TSC1_XX,外部设备通过TSC1报文请求缓速器扭矩),other:not support
#int8 Rtd_BrkAssistSwEna                #缓速器使能-制动辅助开关
#int8 Rtd_ShiftAssistSwEna              #缓速器启用-变速辅助开关
#float64 ADCU_RtdActTqPct               #缓速器实际扭矩百分比   -125~125
#float64 ADCU_RtdTgtTqPct               #缓速器目标扭矩百分比   -125~125
#int8 Rtd_EngCoolantloadIncrease        #发动机冷却剂负荷增加  0:No coolant load increase,1:Coolant load increase possible,2:Error,3:Not available
#int8 Rtd_ReqBrkLight                   #缓速器请求刹车灯      0:not request,1:request,2:Reserved,3:Not available
#int8 Rtd_RoadSpeedLimitSw              #道路限速开关          0:关，1：开，2：保留，3：无效值
#int8 Rtd_RoadSpeedExceededSta          #缓速器道路速度超过状态  0:关，1：开，2：保留，3：无效值
#float64 Rtd_SourceAddressCtrl          #控制设备源地址          0～255
#float64 Rtd_DrverDemandTqPct           #驾驶员要求扭矩百分比     -125～125
#float64 Rtd_SelectionTqPct             #手柄(等)位置百分比       0～100
#float64 Rtd_MaxAvaiTqPct               #实际最大有效扭矩百分比    -125～125
#float64 EHI_ReqSpoolPos                #请求阀芯位置  0对应阀芯向左移动10mm,1000是阀芯中间位置,2000对应阀芯向右移动10mm，65535:信息不可用
#float64 EHI_ActSpoolPos                #实际阀芯位置  0对应阀芯向左移动10mm,1000是阀芯中间位置,2000对应阀芯向右移动10mm，65535:信息不可用
#float64 EHI_WheelAngle1Volt            #车轮转角1电压值  65535:信息不可用  mV
#float64 EHI_WheelAngle2Volt            #车轮转角2电压值  65535:信息不可用  mV
#float64 WS_TotalWeight                 #货物、货箱总重量  0～655.35   T
int8 remote_cabine_feedback            #远程座舱模式反馈  0：非远程座舱模式，1：远程座舱模式
int8 vehicle_in_press_button_feedback  #车内模式按钮使能反馈  0：不使能，1：使能
int8 vehicle_out_press_button_feedback #车外模式按钮使能反馈  0：不使能，1：使能
int8 unmanned_mode_command_response     #无人模式指令下发反馈  0：未下发，1：已下发
int8 vehicle_out_keyOn_electric_state   #车外钥匙ON上下电状态  0：未上电，1：上电
int8 vehicle_out_electric_output_feedback #车外上下电输出反馈  0：未上电，1：上电
int8 red_mode_light_state               #红色模式灯状态  0：不亮，1：亮
int8 green_mode_light_state             #绿色模式灯状态  0：不亮，1：亮
int8 yellow_mode_light_state            #黄色模式灯状态  0：不亮，1：亮
