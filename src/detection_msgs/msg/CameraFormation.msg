Header      header         # 标准ros头消息
int32       nof_objects    # 检测目标数量

sensor_msgs/Image img #提供对应的图像信息
CameraObject[]    objects  # 2D检测目标信息