#include "Obstacle/Obstacle_handle.h"

// ObstacleHandle::ObstacleHandle(const mqtt::GPSData& obs_gps, const std::string obs_id)
// {

//     obs_gps_ = obs_gps;
//     obs_id_ = obs_id;
//     is_truck_ = true;
// }

// ObstacleHandle::ObstacleHandle(const object_msgs::DynamicObject &msgs, ros::Time timestamp)
// {

//     other_obs_ = msgs;
//     timestamp_ = timestamp;
//     is_truck_ = false;
// }

bool ObstacleHandle::updataTruck(const mqtt::GPSData& obs_gps, const std::string obs_id){
    obs_gps_ = obs_gps;
    obs_id_ = obs_id;
    is_truck_ = true;
}

bool ObstacleHandle::updataObs(const object_msgs::DynamicObject &msgs, ros::Time timestamp){
    other_obs_ = msgs;
    timestamp_ = timestamp;
    is_truck_ = false;
}

bool ObstacleHandle::init()
{
    // if (obs_gps_->position[0] == 0 || obs_gps_->position[1] == 0)
    // {
    //     return false;
    // }
    // if (obs_id_ == "")
    //     return false;
if (is_truck_)
    {
        return calTruckData();
    }
    else
    {
        return calObsData();
    }
     return true;
}

// 计算MQTT其他矿卡
bool ObstacleHandle::calTruckData()
{
    // // 填充ID
    // obs_.obstacle_id = "d-car";
    // // 填充障碍物类型
    // obs_.obstacle_type = 1;  // CAR = 1
    // // 填充障碍物形状
    // obs_.obstacle_shape = 2;  // POLYGON = 2

    // 填充ID
    obs_.obstacle_id = obs_id_;
    // 填充障碍物类型
    obs_.obstacle_type = 2;
    // 填充障碍物形状
    obs_.obstacle_shape = 0;
    // 填充几何中心点
    PPose center = Math::GeometricMethod::calCenterPoint(obs_gps_.position[0], obs_gps_.position[1],
                                                        obs_gps_.position[3] / 57.3, 9.65, 2.835);

    obs_.centerpoint.position.x = center.x;
    obs_.centerpoint.position.y = center.y;
    obs_.centerpoint.position.z = 0;
    // obs_.centerpoint.rotation = tf::createQuaternionMsgFromRollPitchYaw(0, 0, center.heading);

    // 填充顶点信息
    // PPose front_left, back_left, back_right, front_right;
    // Math::GeometricMethod::CalculateCarBoundaryPoint(9.65, 4.36, center, front_left,
    //                                                 back_left, back_right, front_right);
    //                         std::cout << front_left.x << "," << front_left.y << std::endl;

    // geometry_msgs::Pose pose_tmp1, pose_tmp2, pose_tmp3, pose_tmp4;
    // // 左下角（车辆右后角）
    // pose_tmp1.position.x = back_right.x;
    // pose_tmp1.position.y = back_right.y;
    // pose_tmp1.position.z = 0; // 压缩二维
    // obs_.pinnacle.poses.push_back(pose_tmp1);
    // obs_.polygon_points.push_back(Vec2d(back_right.x, back_right.y));

    // // 左上角（车辆左后角）
    // pose_tmp2.position.x = back_left.x;
    // pose_tmp2.position.y = back_left.y;
    // pose_tmp2.position.z = 0; // 压缩二维
    // obs_.pinnacle.poses.push_back(pose_tmp2);
    // obs_.polygon_points.push_back(Vec2d(back_left.x, back_left.y));

    // // 右上角（车辆左前角）
    // pose_tmp3.position.x = front_left.x;
    // pose_tmp3.position.y = front_left.y;
    // pose_tmp3.position.z = 0; // 压缩二维
    // obs_.pinnacle.poses.push_back(pose_tmp3);
    // obs_.polygon_points.push_back(Vec2d(front_left.x, front_left.y));

    // // 右上角（车辆右前角）
    // pose_tmp4.position.x = front_right.x;
    // pose_tmp4.position.y = front_right.y;
    // pose_tmp4.position.z = 0; // 压缩二维
    // obs_.pinnacle.poses.push_back(pose_tmp4);
    // obs_.polygon_points.push_back(Vec2d(front_right.x, front_right.y));
    // 填充几何信息 (后续读取配置文件)
    obs_.obstacle_radius = 0;
    obs_.obstacle_length = 9.65;
    obs_.obstacle_width = 4.36;
    obs_.obstacle_height = 3;
    PlanningTrajectoryPoint p_center;
    p_center.x = center.x;
    p_center.y = center.y;
    p_center.theta = obs_gps_.position[3] / 57.3;
    Box2d box = obs_.GetBoundingBox(p_center);
    obs_.polygon_points = box.get_corners();
    // 填充速度
    // obs_.obstacle_velocity = obs_gps_.velocity;
    obs_.obstacle_velocity = 0;
    // 填充加速度
    obs_.obstacle_acc = obs_gps_.acceleration[1];
    // obs_.obstacle_acc = 0;

    // 填充障碍物朝向
    obs_.obstacle_theta = obs_gps_.position[3] / 57.3;

    // 填充预测轨迹
    if (obs_.obstacle_velocity > 0.2)
    {
    oba_.Generater_Trajectory(obs_.trajectory_prediction, obs_.centerpoint,
                              Config_.dynamic_obs_predict_time, obs_.obstacle_theta, obs_.obstacle_velocity, obs_.obstacle_acc);
    }

    // 填充时间
    obs_.timestamp_ = ros::Time::now();
    return true;
}

// 计算感知障碍物转换至障碍物类
bool ObstacleHandle::calObsData()
{
    // 填充ID

    obs_.obstacle_id = other_obs_.id;
    // 填充障碍物类型
    obs_.obstacle_type = other_obs_.semantic.type;
    // 填充障碍物形状
    obs_.obstacle_shape = other_obs_.shape.type;
    // 填充几何中心点
    obs_.centerpoint.position.x = other_obs_.state.pose_covariance.pose.position.x;
    obs_.centerpoint.position.y = other_obs_.state.pose_covariance.pose.position.y;
    obs_.centerpoint.position.z = 0;
    // 填充障碍物朝向
    obs_.obstacle_theta = tf::getYaw(other_obs_.state.pose_covariance.pose.orientation);

    // 填充几何信息
    obs_.obstacle_radius = 0;
    obs_.obstacle_length = other_obs_.shape.dimensions.x;
    obs_.obstacle_width = other_obs_.shape.dimensions.y;
    obs_.obstacle_height = other_obs_.shape.dimensions.z;
    PlanningTrajectoryPoint p_center;
    p_center.x = obs_.centerpoint.position.x;
    p_center.y = obs_.centerpoint.position.y;
    p_center.theta = obs_.obstacle_theta;
    Box2d box = obs_.GetBoundingBox(p_center);
    obs_.polygon_points = box.get_corners();
    // 填充速度
    obs_.obstacle_velocity = other_obs_.state.twist_covariance.twist.linear.x;
    // obs_.obstacle_velocity = 0;

    // 填充加速度
    obs_.obstacle_acc = 0;
    // obs_.obstacle_acc = 0;

    // 填充预测轨迹
    if (obs_.obstacle_velocity > 0.2)
    {
        oba_.Generater_Trajectory(obs_.trajectory_prediction, obs_.centerpoint,
                                  Config_.dynamic_obs_predict_time, obs_.obstacle_theta, obs_.obstacle_velocity, obs_.obstacle_acc);
    }
    // 填充时间(默认时间为感知发送这一帧障碍物时的时间)
    // obs_.timestamp_ = ros::Time::now();
    obs_.timestamp_ = timestamp_;

    return true;
}