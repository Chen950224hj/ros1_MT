// obstacle_show_node
//
// 独立显示节点：仅订阅 /global_obstacles 的原始 object_msgs/DynamicObjectArray，
// 不做任何过滤/处理，把每个障碍物的：
//   - 轮廓点坐标 (shape.footprint)
//   - id  (DynamicObject.id)
//   - 类型 (semantic.type)
//   - 速度 (state.twist_covariance.twist.linear.x)
//   - 航向 (state.pose_covariance.pose.orientation -> yaw)
//   - 形状 (shape.type / shape.dimensions)
// 以 visualization_msgs/MarkerArray 发布到 RViz 显示。
//
// 话题：
//   订阅 /global_obstacles          (object_msgs/DynamicObjectArray)
//   发布 ~marker_topic (默认 /obstacle_show/markers)  (visualization_msgs/MarkerArray)

#include <ros/ros.h>

#include <object_msgs/DynamicObject.h>
#include <object_msgs/DynamicObjectArray.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/Point.h>
#include <gpscom/Gpscom.h>
#include <tf/tf.h>

#include <cmath>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <vector>

namespace
{

const char *kDefaultMarkerTopic = "/obstacle_show/markers";
const double kLineWidth = 0.25;  // POLYGON 轮廓线宽 [m]

// ---- 自车 GPS（UTM 东/北）缓存，供距离参考点匹配用 ----
static double g_self_e = 0.0;          // 自车 UTM 东向
static double g_self_n = 0.0;          // 自车 UTM 北向
static bool   g_self_valid = false;    // 是否已收到自车 GPS

// 判断一个坐标值数量级是否为 UTM 大地坐标(东向/北向均极大)；本地小坐标(如 -10)判为 false
bool IsUtmCoord(double cx, double cy)
{
  return std::fabs(cx) > 50000.0 && std::fabs(cy) > 50000.0;
}

// 将 Unix 时间戳(秒，float)转为北京时间字符串，精确到毫秒  "YYYY-MM-DD HH:MM:SS.mmm"
// 北京无夏令时，直接加 UTC+8
std::string BeijingMsStr(double t_sec)
{
  const int64_t ms_total = static_cast<int64_t>(t_sec * 1000.0 + 0.5);
  time_t sec = static_cast<time_t>(ms_total / 1000) + 8 * 3600;
  int ms = static_cast<int>(ms_total % 1000);
  struct tm tm;
  gmtime_r(&sec, &tm);
  char buf[32];
  char out[40];
  std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm);
  std::snprintf(out, sizeof(out), "%s.%03d", buf, ms);
  return std::string(out);
}

// 自车 GPS 订阅回调：缓存 UTM 东/北坐标
void SelfGpsCallback(const gpscom::GpscomConstPtr &msg)
{
  g_self_e = msg->e;
  g_self_n = msg->n;
  g_self_valid = true;
}

// 给不同类型分配不同的固定颜色，便于在 GUI 里区分
void TypeColor(uint32_t type, float *r, float *g, float *b)
{
  switch (type)
  {
    case object_msgs::Semantic::CAR:        *r = 1.0f; *g = 0.2f; *b = 0.2f; break;  // 红
    case object_msgs::Semantic::TRUCK:      *r = 1.0f; *g = 0.6f; *b = 0.0f; break;  // 橙
    case object_msgs::Semantic::BUS:        *r = 1.0f; *g = 1.0f; *b = 0.0f; break;  // 黄
    case object_msgs::Semantic::BICYCLE:    *r = 0.2f; *g = 1.0f; *b = 0.2f; break;  // 绿
    case object_msgs::Semantic::MOTORBIKE:  *r = 0.2f; *g = 0.8f; *b = 1.0f; break;  // 青
    case object_msgs::Semantic::PEDESTRIAN: *r = 1.0f; *g = 0.2f; *b = 1.0f; break;  // 品红
    case object_msgs::Semantic::ANIMAL:     *r = 0.6f; *g = 0.4f; *b = 0.2f; break;  // 棕
    default:                                *r = 0.0f; *g = 1.0f; *b = 0.0f; break;  // 默认为绿
  }
}

std::string TypeName(uint32_t type)
{
  switch (type)
  {
    case object_msgs::Semantic::CAR:        return "CAR";
    case object_msgs::Semantic::TRUCK:      return "TRUCK";
    case object_msgs::Semantic::BUS:        return "BUS";
    case object_msgs::Semantic::BICYCLE:    return "BICYCLE";
    case object_msgs::Semantic::MOTORBIKE:  return "MOTORBIKE";
    case object_msgs::Semantic::PEDESTRIAN: return "PEDESTRIAN";
    case object_msgs::Semantic::ANIMAL:     return "ANIMAL";
    default: return "UNKNOWN";
  }
}

std::string ShapeName(uint8_t type)
{
  switch (type)
  {
    case object_msgs::Shape::BOUNDING_BOX: return "BOUNDING_BOX";
    case object_msgs::Shape::CYLINDER:     return "CYLINDER";
    case object_msgs::Shape::POLYGON:      return "POLYGON";
    default: return "UNKNOWN";
  }
}

// 障碍物 footprint 质心到参考点的平面距离 [m]；无 footprint 时退回 pose 中心坐标
bool FootprintCentroid(const object_msgs::DynamicObject &obj, double *cx, double *cy);  // 前置声明

// 点 (px,py) 到线段 (ax,ay)-(bx,by) 的最短距离
static double PointSegDist(double px, double py,
                           double ax, double ay, double bx, double by)
{
  const double dx = bx - ax, dy = by - ay;
  const double L2 = dx * dx + dy * dy;
  double t = 0.0;
  if (L2 > 1e-12)
    t = std::max(0.0, std::min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2));
  return std::hypot(px - (ax + t * dx), py - (ay + t * dy));
}

// 障碍物递归轮廓(闭合)到参考点的最近距离 [m]：遍历 footprint 每条边求点到边最近距离的最小值；
// 无 footprint 时退回质心，再无则退回 pose 中心。
bool ObstacleDistance(const object_msgs::DynamicObject &obj,
                      double rx, double ry, double *dist)
{
  const auto &pts = obj.shape.footprint.points;
  if (pts.size() >= 2)
  {
    double best = 1e300;
    for (size_t i = 0; i < pts.size(); ++i)
    {
      const geometry_msgs::Point32 &a = pts[i];
      const geometry_msgs::Point32 &b = pts[(i + 1) % pts.size()];
      best = std::min(best, PointSegDist(rx, ry, a.x, a.y, b.x, b.y));
    }
    *dist = best;
    return true;
  }

  double cx, cy;
  const geometry_msgs::Pose &pose = obj.state.pose_covariance.pose;
  if (!FootprintCentroid(obj, &cx, &cy))
  {
    cx = pose.position.x;
    cy = pose.position.y;
  }
  *dist = std::hypot(cx - rx, cy - ry);
  return true;
}

// 将 footprint 全部顶点按原始顺序拼成字符串，共用 raw_poly_grid 一个表头：
// "x0,y0;x1,y1;..."(6位小数)，最近顶点在该点后加 "*" 标记。同时求出该最近顶点
// 到参考点(自车)的距离，以及最近顶点下标(0起)。无顶点时 near_dist 返回 -1。
int FootprintToStr(const object_msgs::DynamicObject &obj, double rx, double ry,
                   std::string *pts_str, double *near_dist)
{
  const auto &pts = obj.shape.footprint.points;
  std::string s;
  int best_idx = -1;
  double best_d = 1e300;
  std::vector<size_t> start_pos;  // 每个顶点在串中的起始偏移
  char buf[48];
  for (size_t k = 0; k < pts.size(); ++k)
  {
    const geometry_msgs::Point32 &p = pts[k];
    const double d = std::hypot(p.x - rx, p.y - ry);
    if (d < best_d)
    {
      best_d = d;
      best_idx = static_cast<int>(k);
    }
    start_pos.push_back(s.size());
    std::snprintf(buf, sizeof(buf), "%.6f,%.6f", p.x, p.y);
    if (k) s += ";";
    s += buf;
  }
  // 标记最近顶点：在该点坐标末尾追加 "*"(如 "x2,y2*")
  if (best_idx >= 0 && best_idx < static_cast<int>(start_pos.size()))
  {
    const size_t off = start_pos[static_cast<size_t>(best_idx)];
    size_t end = s.find(';', off);
    if (end == std::string::npos) end = s.size();
    s.insert(end, "*");
  }
  *pts_str = s;
  *near_dist = (best_idx >= 0) ? best_d : -1.0;
  return best_idx;
}

// 从四元数提取航向角 yaw [rad]
double QuatToYaw(const geometry_msgs::Quaternion &q)
{
  tf::Quaternion quat(q.x, q.y, q.z, q.w);
  double roll, pitch, yaw;
  tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);
  return yaw;
}

// 计算 footprint 顶点质心（用于定位形状中心/文字标签）。
// footprint 是 UTM/全局 系下的绝对坐标，而 pose.position 可能是本地系，
// 因此以 footprint 顶点为锚点，形状和标签才能与真实障碍物位置一致。
bool FootprintCentroid(const object_msgs::DynamicObject &obj, double *cx, double *cy)
{
  const auto &pts = obj.shape.footprint.points;
  if (pts.empty())
    return false;
  double sx = 0.0, sy = 0.0;
  for (const geometry_msgs::Point32 &p : pts)
  {
    sx += p.x;
    sy += p.y;
  }
  *cx = sx / pts.size();
  *cy = sy / pts.size();
  return true;
}

// 把 footprint 顶点点集填入 Marker.points（world 系绝对坐标）
void FillFootprintPoints(const object_msgs::DynamicObject &obj, double z,
                         std::vector<geometry_msgs::Point> *out)
{
  out->clear();
  for (const geometry_msgs::Point32 &p : obj.shape.footprint.points)
  {
    geometry_msgs::Point q;
    q.x = p.x;
    q.y = p.y;
    q.z = z;  // 稍微抬高，避免与地面 Z 面相交时被遮挡
    out->push_back(q);
  }
}

// 构建障碍物的“形状”Marker（填充多边形/包围盒/圆柱）
visualization_msgs::Marker BuildShapeMarker(const object_msgs::DynamicObject &obj,
                                            int id, const std::string &frame_id,
                                            const ros::Time &stamp)
{
  visualization_msgs::Marker m;
  m.header.frame_id = frame_id;
  m.header.stamp = stamp;
  m.ns = "obstacle_show_shape";
  m.id = id;
  m.action = visualization_msgs::Marker::ADD;
  m.lifetime = ros::Duration(1.5);

  const geometry_msgs::Pose &pose = obj.state.pose_covariance.pose;

  float r, g, b;
  TypeColor(obj.semantic.type, &r, &g, &b);
  m.color.r = r;
  m.color.g = g;
  m.color.b = b;

  if (obj.shape.type == object_msgs::Shape::POLYGON)
  {
    // 填充多边形：footprint 是 world 系绝对坐标，
    // pose 必须为单位阵，否则点坐标会被 pose 再次平移而错位
    // TRIANGLE_LIST：把顶点按“以点0为公共点”的扇区三角带展开成三角形列表
    m.type = visualization_msgs::Marker::TRIANGLE_LIST;
    m.pose.orientation.w = 1.0;
    m.points.clear();
    std::vector<geometry_msgs::Point> fp;
    FillFootprintPoints(obj, 0.05, &fp);
    if (fp.size() >= 3)
    {
      for (size_t i = 1; i + 1 < fp.size(); ++i)
      {
        m.points.push_back(fp[0]);
        m.points.push_back(fp[i]);
        m.points.push_back(fp[i + 1]);
      }
    }
    m.color.a = 0.5f;  // 半透明填充，容易看到
  }
  else if (obj.shape.type == object_msgs::Shape::CYLINDER)
  {
    m.pose = pose;
    m.pose.position.z = obj.shape.dimensions.z / 2.0;
    m.color.a = 0.6f;
    m.type = visualization_msgs::Marker::CYLINDER;
    m.scale.x = obj.shape.dimensions.x;
    m.scale.y = obj.shape.dimensions.y;
    m.scale.z = std::max(0.05, obj.shape.dimensions.z);
  }
  else  // BOUNDING_BOX 或未知，一律按立方体显示
  {
    m.pose = pose;
    m.pose.position.z = obj.shape.dimensions.z / 2.0;
    m.color.a = 0.6f;
    m.type = visualization_msgs::Marker::CUBE;
    m.scale.x = obj.shape.dimensions.x;
    m.scale.y = obj.shape.dimensions.y;
    m.scale.z = std::max(0.05, obj.shape.dimensions.z);
  }
  return m;
}

// 多边形外轮廓（LINE_STRIP，描边用）
visualization_msgs::Marker BuildShapeOutlineMarker(const object_msgs::DynamicObject &obj,
                                                   int id, const std::string &frame_id,
                                                   const ros::Time &stamp)
{
  visualization_msgs::Marker m;
  m.header.frame_id = frame_id;
  m.header.stamp = stamp;
  m.ns = "obstacle_show_outline";
  m.id = id;
  m.type = visualization_msgs::Marker::LINE_STRIP;
  m.action = visualization_msgs::Marker::ADD;
  m.lifetime = ros::Duration(1.5);
  m.pose.orientation.w = 1.0;
  m.scale.x = kLineWidth;  // LINE_STRIP 用 x 做线宽
  // 青色高对比轮廓，便于在半透明填充上清晰可见
  m.color.r = 0.0f;
  m.color.g = 1.0f;
  m.color.b = 1.0f;
  m.color.a = 1.0f;
  FillFootprintPoints(obj, 0.05, &m.points);
  if (!m.points.empty())
    m.points.push_back(m.points.front());  // 闭合
  return m;
}

// 构建障碍物的文字标签 Marker：id/类型/速度/航向/距离（锚定在 footprint 质心）
visualization_msgs::Marker BuildTextMarker(const object_msgs::DynamicObject &obj,
                                           int id, const std::string &frame_id,
                                           const ros::Time &stamp, double dist)
{
  visualization_msgs::Marker m;
  m.header.frame_id = frame_id;
  m.header.stamp = stamp;
  m.ns = "obstacle_show_text";
  m.id = id;
  m.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
  m.action = visualization_msgs::Marker::ADD;
  m.lifetime = ros::Duration(1.5);

  const geometry_msgs::Pose &pose = obj.state.pose_covariance.pose;
  double cx = pose.position.x, cy = pose.position.y;
  FootprintCentroid(obj, &cx, &cy);  // 有 footprint 则用质心，否则退回 pose

  m.pose.position.x = cx;
  m.pose.position.y = cy;
  m.pose.position.z = obj.shape.dimensions.z + 1.0;  // 标签悬浮在障碍物上方
  m.pose.orientation.w = 1.0;
  m.scale.z = 0.5;

  m.color.r = 1.0f;
  m.color.g = 1.0f;
  m.color.b = 1.0f;
  m.color.a = 1.0f;

  const double v_mps = obj.state.twist_covariance.twist.linear.x;
  const double yaw = QuatToYaw(pose.orientation);
  char buf[128];
  snprintf(buf, sizeof(buf),
           "%s %s V%.1f H%.1f D%.1f",
           obj.id.c_str(), TypeName(obj.semantic.type).c_str(),
           v_mps, yaw * 180.0 / M_PI, dist);
  m.text = buf;
  return m;
}

}  // namespace

int main(int argc, char **argv)
{
  ros::init(argc, argv, "obstacle_show");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  std::string obstacle_topic = "/global_obstacles";
  std::string marker_topic = kDefaultMarkerTopic;
  std::string frame_id = "map";
  std::string gps_topic = "/gps_data";  // 自车 GPS(UTM 东/北)话题，用于距离参考点匹配
  // 数据日志目录（按时间戳生成 CSV 文件并存到该目录）
  // 用 $HOME 动态定位用户主目录，兼容多机器（如 /home/zoomlion、/home/nvidia 等不同用户名）
  std::string log_dir = "logs/plan/obstacle";  // 缺 $HOME 时的回退（相对路径）
  if (const char *home = std::getenv("HOME"); home && *home)
    log_dir = std::string(home) + "/work/Mining_truck_ws/logs/plan/obstacle";
  double ref_x = 0.0, ref_y = 0.0;  // 距离参考点（非 UTM 时用，默认原点）
  pnh.param<std::string>("obstacle_topic", obstacle_topic, obstacle_topic);
  pnh.param<std::string>("marker_topic", marker_topic, marker_topic);
  pnh.param<std::string>("frame_id", frame_id, frame_id);
  pnh.param<std::string>("gps_topic", gps_topic, gps_topic);
  pnh.param<double>("ref_x", ref_x, ref_x);
  pnh.param<double>("ref_y", ref_y, ref_y);

  // 订阅自车 GPS，缓存 UTM 东/北坐标作为障碍物(UTM)的距离参考点
  ros::Subscriber gps_sub = nh.subscribe(gps_topic, 10, SelfGpsCallback);

  // 确保日志目录存在；按当前时间生成文件名，形如 obstacle_YYYYmmdd-HHMMSS.csv
  std::system(("mkdir -p '" + log_dir + "'").c_str());
  time_t now_t = time(nullptr);
  std::tm now_tm{};
  localtime_r(&now_t, &now_tm);
  char ts[32];
  std::strftime(ts, sizeof(ts), "%Y%m%d-%H%M%S", &now_tm);
  const std::string log_file = log_dir + "/obstacle_" + std::string(ts) + ".csv";

  // 打开 CSV 日志文件（时间戳文件必然是新建，直接写表头）
  std::ofstream log_ofs(log_file, std::ios::app);
  if (!log_ofs)
  {
    ROS_WARN("[obstacle_show] cannot open log file '%s', logs disabled", log_file.c_str());
  }
  else
  {
    log_ofs << "t_beijing_ms,id,type,v_mps,yaw_deg,shape,len_m,wid_m,dist_m,cx,cy,ref_x,ref_y,"
           "n_pts,nearest_idx,nearest_vertex_dist_m,raw_poly_grid,recv_freq_hz\n";
    log_ofs.flush();
    ROS_INFO("[obstacle_show] data will be logged to '%s'", log_file.c_str());
  }

  ros::Publisher marker_pub =
      nh.advertise<visualization_msgs::MarkerArray>(marker_topic, 10);

  // 先发一帧空数组，清掉上一轮残留的 Marker
  visualization_msgs::MarkerArray clear;
  visualization_msgs::Marker del;
  del.action = visualization_msgs::Marker::DELETEALL;
  clear.markers.push_back(del);
  marker_pub.publish(clear);

  ros::Subscriber sub = nh.subscribe<object_msgs::DynamicObjectArray>(
      obstacle_topic, 300,
      [&marker_pub, &frame_id, &ref_x, &ref_y, &log_ofs](const object_msgs::DynamicObjectArrayConstPtr &arr) {
        // 该帧感知数据的到达时间：优先用感知帧自带时间戳，无效则用当前时刻，北京时间精确到毫秒
        double ts_sec = arr->header.stamp.isValid() ? arr->header.stamp.toSec() : ros::Time::now().toSec();
        const std::string ts_str = BeijingMsStr(ts_sec);

        // 接收频率：相邻两帧到达时刻(ros::Time::now)的倒数，单位 Hz
        static double last_recv = 0.0;
        const double now_sec = ros::Time::now().toSec();
        double recv_freq = 0.0;
        if (last_recv > 0.0 && now_sec > last_recv)
          recv_freq = 1.0 / (now_sec - last_recv);
        last_recv = now_sec;

        // 仅记录以下类型的障碍物到日志：TRUCK / CAR / BUS / PEDESTRIAN
        visualization_msgs::MarkerArray markers;
        bool wrote_log = false;  // 本帧是否写过日志行
        for (size_t i = 0; i < arr->objects.size(); ++i)
        {
          const object_msgs::DynamicObject &obj = arr->objects[i];
          // 供显示/日志共用
          const double v = obj.state.twist_covariance.twist.linear.x;
          const double yaw = QuatToYaw(obj.state.pose_covariance.pose.orientation);
          double cx, cy, dist = 0.0;
          double rx = ref_x, ry = ref_y;  // 参考点（非 UTM 时默认原点）
          FootprintCentroid(obj, &cx, &cy);
          if (IsUtmCoord(cx, cy))
          {
            // 障碍物为 UTM 大地坐标：用自车 GPS 作参考点；未收到则退回原点并提醒
            if (g_self_valid)
            {
              rx = g_self_e;
              ry = g_self_n;
            }
            else
            {
              ROS_WARN_THROTTLE(2.0,
                                "[obstacle_show] obstacle is UTM but no /gps_data, dist to origin");
            }
          }
          ObstacleDistance(obj, rx, ry, &dist);

          // 原始多边形顶点(按原始顺序，6位小数) + 自车到各顶点最近距离与最近顶点下标
          std::string pts_str;
          double near_vert_dist = -1.0;
          const int near_vert_idx = FootprintToStr(obj, rx, ry, &pts_str, &near_vert_dist);

          // 长宽：所有障碍物都会发布长宽数据，直接读取 dimensions.x/y
          const double len_m = obj.shape.dimensions.y;  // 约定 y 为长，x 为宽
          const double wid_m = obj.shape.dimensions.x;

          markers.markers.push_back(
              BuildShapeMarker(obj, static_cast<int>(i) * 10 + 1, frame_id, arr->header.stamp));
          if (obj.shape.type == object_msgs::Shape::POLYGON && !obj.shape.footprint.points.empty())
            markers.markers.push_back(
                BuildShapeOutlineMarker(obj, static_cast<int>(i) * 10 + 3, frame_id, arr->header.stamp));
          markers.markers.push_back(
              BuildTextMarker(obj, static_cast<int>(i) * 10 + 2, frame_id, arr->header.stamp, dist));

          // 写 CSV 日志文件：只记录 TRUCK/CAR/BUS/PEDESTRIAN 类型；第一列为该帧感知时间(北京毫秒)
          if (log_ofs)
          {
            const uint32_t t = obj.semantic.type;
            const bool keep = (t == object_msgs::Semantic::TRUCK ||
                               t == object_msgs::Semantic::CAR ||
                               t == object_msgs::Semantic::BUS ||
                               t == object_msgs::Semantic::PEDESTRIAN);
            if (keep)
            {
              log_ofs << ts_str
                      << "," << obj.id
                      << "," << TypeName(t)
                      << "," << v
                      << "," << yaw * 180.0 / M_PI
                      << "," << ShapeName(obj.shape.type)
                      << "," << len_m << "," << wid_m
                      << "," << std::fixed << std::setprecision(6) << dist
                      << "," << std::fixed << std::setprecision(6) << cx
                      << "," << std::fixed << std::setprecision(6) << cy
                      << "," << rx << "," << ry
                      << "," << obj.shape.footprint.points.size()
                      << "," << near_vert_idx
                      << "," << std::fixed << std::setprecision(6) << near_vert_dist
                      << "," << pts_str
                      << "," << std::fixed << std::setprecision(2) << recv_freq
                      << "\n";
              log_ofs.flush();
              wrote_log = true;
            }
          }
        }

        // 该帧没有任何符合条件的障碍物：记一行仅保留时间与接收频率的空行(其余列空)
        if (log_ofs && !wrote_log)
        {
          log_ofs << ts_str << std::string(17, ',') << recv_freq << "\n";  // 18 列，仅时间列与频率列有值
          log_ofs.flush();
        }

        marker_pub.publish(markers);
        ROS_INFO_THROTTLE(2.0, "[obstacle_show] show %zu obstacle(s) (frame=\"%s\")",
                          arr->objects.size(), frame_id.c_str());
      });

  ROS_INFO("[obstacle_show] subscribe '%s' -> publish markers on '%s'",
           obstacle_topic.c_str(), marker_topic.c_str());

  ros::spin();
  return 0;
}