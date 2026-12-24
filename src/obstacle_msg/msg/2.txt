int8 cam_no_forward       # 相机检测-未接收前向相机数据
int8 cam_forward_occlude  # 相机检测-前向相机被遮挡，请及时清理镜头表面
int8 lidar_back_no_data   # 后向激光雷达-激光雷达没数据
int8 lidar_back_timeout   # 后向激光雷达-数据接收超时 2s
int8 lidar_forward_no_data# 前向激光雷达-激光雷达没数据
int8 lidar_lr_no_data     # [左侧|右侧]激光雷达-激光雷达没数据
int8 lidar_ext_err        # [前向|后向|左侧|右侧]激光雷达外参异常
int8 lidar_dust_occlude   # [前向|后向|左侧|右侧]激光雷达灰尘遮挡
int8 lidar_time_diff_large# [前向|后向|左侧|右侧]激光雷达时间差过大，请检查传感器授时、系统时间是否正常
int8 lidar_time_abnormal  # [前向|后向|左侧|右侧]激光雷达时间异常，请检查传感器同步线束是否正常
int8 lidar_noise_front    # 激光检测节点-车辆前方出现大量激光雷达噪点，限速行驶
int8 lidar_noise_back     # 激光检测节点-车辆后方出现大量激光雷达噪点，限速行驶
int8 mmw_forward_no_data  # 前毫米波雷达-未接收到雷达数据
int8 mmw_back_no_data     # 后毫米波雷达-未接收到雷达数据
int8 loc_std_exceed       # 融合定位节点-融合定位结果标准差超过较大阈值
int8 fusion_no_cam       # 感知融合-未接收相机检测数据
int8 fusion_no_mmw_back   # 感知融合-未接收后向毫米波数据
int8 fusion_no_lidar_det  # 感知融合-未接收激光检测模块数据
int8 fusion_no_ins        # 感知融合-未接收到组合导航数据
int8 fusion_no_mmw_forward# 感知融合-未接收前向毫米波数据
int8 fusion_cam_lidar_fwd_calib_err # 感知融合-前向相机与激光雷达联合标定参数异常
int8 fusion_cam_lidar_bwd_calib_err # 感知融合-后向相机与激光雷达联合标定参数异常
int8 fusion_no_cloud3d_det # 感知融合-未接收到点云3D检测模块数据
int8 obu_heart_err        # OBU节点-OBU心跳异常

