/* obstacle_converter.cpp
 *
 * 简单中转节点:
 *   订阅 bag 发出来的老结构体 obstacle_msg::dynamic_obstaclesArray
 *   解析后转成新版 object_msgs::DynamicObjectArray
 *   发布到新话题 (默认 /global_obstacles_new)
 *
 * 字段映射:
 *   dynamic_obstaclesArray.header            -> DynamicObjectArray.header (透传)
 *   dynamic_obstacles.boxes[i].x/y/z         -> objects[i].state.pose_covariance.pose.position
 *   dynamic_obstacles.boxes[i].qw/qx/qy/qz   -> objects[i].state.pose_covariance.pose.orientation
 *   dynamic_obstacles.boxes[i].dim_x/y/z     -> objects[i].shape.dimensions
 *   dynamic_obstacles.boxes[i].is_dynamic    -> (仅影响 semantic.type 为 UNKNOWN,老结构无类型信息)
 *   objects[i].shape.type                    -> BOUNDING_BOX(0)
 *   objects[i].state.orientation_reliable     -> true (老结构有四元数)
 *   objects[i].state.twist_reliable          -> false (老结构无速度)
 *   objects[i].semantic.type                 -> 0 (UNKNOWN,老结构无类型)
 *   objects[i].id                            -> 字符串化的索引
 */

#include <ros/ros.h>

#include <obstacle_msg/dynamic_obstacles.h>
#include <obstacle_msg/dynamic_obstaclesArray.h>

#include <object_msgs/DynamicObject.h>
#include <object_msgs/DynamicObjectArray.h>

#include <string>

namespace {

ros::Publisher g_pub;
uint64_t g_count = 0;

void convertCallback(
    const obstacle_msg::dynamic_obstaclesArray::ConstPtr &in) {
  object_msgs::DynamicObjectArray out;
  out.header = in->header;
  out.objects.reserve(in->boxes.size());

  for (size_t i = 0; i < in->boxes.size(); ++i) {
    const auto &src = in->boxes[i];

    object_msgs::DynamicObject obj;

    // id: 老结构没有 id,用索引字符串代替
    obj.id = std::to_string(static_cast<unsigned long>(i));

    // semantic: 老结构没有类型信息,填 UNKNOWN
    obj.semantic.type = object_msgs::Semantic::UNKNOWN;
    obj.semantic.confidence = 0.0;

    // state: 位置 + 姿态四元数
    obj.state.pose_covariance.pose.position.x = src.x;
    obj.state.pose_covariance.pose.position.y = src.y;
    obj.state.pose_covariance.pose.position.z = src.z;

    // 四元数归一化防御
    const double qnorm =
        std::sqrt(src.qw * src.qw + src.qx * src.qx + src.qy * src.qy +
                  src.qz * src.qz);
    if (qnorm > 1e-9) {
      obj.state.pose_covariance.pose.orientation.w = src.qw / qnorm;
      obj.state.pose_covariance.pose.orientation.x = src.qx / qnorm;
      obj.state.pose_covariance.pose.orientation.y = src.qy / qnorm;
      obj.state.pose_covariance.pose.orientation.z = src.qz / qnorm;
      obj.state.orientation_reliable = true;
    } else {
      // 零四元数退化:用单位四元数占位
      obj.state.pose_covariance.pose.orientation.w = 1.0;
      obj.state.pose_covariance.pose.orientation.x = 0.0;
      obj.state.pose_covariance.pose.orientation.y = 0.0;
      obj.state.pose_covariance.pose.orientation.z = 0.0;
      obj.state.orientation_reliable = false;
    }

    // twist/acceleration:老结构没有速度/加速度信息,标记不可信
    obj.state.twist_reliable = false;
    obj.state.acceleration_reliable = false;

    // shape: 老结构 dim_x/y/z -> shape.dimensions
    obj.shape.type = object_msgs::Shape::BOUNDING_BOX;
    obj.shape.dimensions.x = src.dim_x;
    obj.shape.dimensions.y = src.dim_y;
    obj.shape.dimensions.z = src.dim_z;
    // footprint: 老结构无多边形轮廓,留空

    out.objects.push_back(obj);
  }

  g_pub.publish(out);
  ++g_count;
  ROS_INFO_THROTTLE(
      1.0, "[obstacle_converter] #%llu  boxes=%zu  -> objects=%zu",
      static_cast<unsigned long long>(g_count), in->boxes.size(),
      out.objects.size());
}

}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "obstacle_converter");
  ros::NodeHandle pnh("~");

  std::string input_topic, output_topic;
  pnh.param<std::string>("input_topic", input_topic,
                         std::string("/global_obstacles"));
  pnh.param<std::string>("output_topic", output_topic,
                         std::string("/global_obstacles_new"));

  g_pub = pnh.advertise<object_msgs::DynamicObjectArray>(output_topic, 10);

  ros::Subscriber sub =
      pnh.subscribe<obstacle_msg::dynamic_obstaclesArray>(
          input_topic, 10, convertCallback);

  ROS_INFO(
      "[obstacle_converter] input=%s  output=%s  "
      "(obstacle_msg::dynamic_obstaclesArray -> object_msgs::DynamicObjectArray)",
      input_topic.c_str(), output_topic.c_str());

  ros::spin();
  return 0;
}
