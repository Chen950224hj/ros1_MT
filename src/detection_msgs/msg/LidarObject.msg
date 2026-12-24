# lidar object
point3D   direction   #朝向
int32     type             # 目标类型值   聚类的type设置为-1； -1：unknow、0：car、1：person、2：stone
point3D center         # 目标框中心坐标值

float64   length           # 目标框长
float64   width            # 目标框宽
float64   height           # 目标框高
point3D[] polygon_points  #包络框的点




