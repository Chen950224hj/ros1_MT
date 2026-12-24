/* global_track_node.cpp
 *
 * 全局(map)坐标系目标跟踪节点:
 *   订阅车身(base_link)坐标系的障碍物话题 (默认 /vehicle_obstacles),
 *   运行 IMM(CV/CTRV/RM) + UKF + JPDA 跟踪,叠加航迹管理与语义类型平滑。
 *   同时订阅 GPS 话题,将稳定跟踪的车辆系航迹统一转到 map 系后发布。
 *
 * 设计:
 *   - 跟踪器工作在车辆系,靠外部提供的 ego_dx/ego_dy/ego_dyaw 做自车运动补偿;
 *   - 无 GPS 时 tracker 仍持续输出车辆系航迹(frame_id=base_link),
 *     仅在 GPS 可用时才发布 map 系结果(frame_id=map);
 *   - 单线程 ros::spin(),回调内状态无需加锁。
 */
#include <ros/ros.h>

#include <object_msgs/DynamicObjectArray.h>
#include <visualization_msgs/MarkerArray.h>

#include <tf/transform_broadcaster.h>

#include <gpscom/Gpscom.h>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "cluster_track/global_track.h"

namespace {

cluster_track::GlobalTrackManager g_tracker;
ros::Publisher g_pub;            // 车辆系跟踪结果 (始终发布)
ros::Publisher g_pub_map;        // map 系跟踪结果 (仅 GPS 有效时发布)
ros::Publisher g_marker_pub;     // 可视化标记 (仅当 publish_markers 为 true 时发布)
tf::TransformBroadcaster *g_tf_broadcaster = nullptr;  // 必须 ros::init 之后再创建
bool g_publish_markers = true;

// 坐标系名称 (可通过 yaml/launch 配置)
std::string g_map_frame = "map";
std::string g_body_frame = "truck_1/base_link";

// 输入看门狗
bool g_has_input = false;
double g_last_input_stamp = 0.0;
ros::WallTime g_last_input_wall;
double g_input_timeout = 0.5;

// footprint 平滑缓存: track_id -> 上一帧平滑后的 polygon
// 每个 track_id 独立做指数移动平均,帧间抖动显著降低。
std::map<int, geometry_msgs::Polygon> g_footprint_cache;
// 微小物体冻结形状缓存: track_id -> 首帧 footprint 相对质心的点集。
// 微小物体朝向/形状不可靠, 冻结首帧相对形状后只按当前质心重定位, 杜绝旋转。
std::map<int, std::vector<std::pair<double, double>>> g_fp_frozen_rel;
// 尺寸/朝向时间平滑缓存: track_id -> 平滑后的尺寸 / yaw
std::map<int, geometry_msgs::Vector3> g_dim_cache;
std::map<int, double> g_yaw_cache;

// ---------- footprint 平滑参数 (可通过 yaml/launch 配置) ----------
bool   g_fp_smooth_enabled = true;      // 总开关:是否启用 footprint 平滑
double g_fp_alpha          = 0.3;       // 时间平滑 α: 新观测权重 (0~1, 越小越稳)
double g_fp_dp_tolerance   = 0.15;      // Douglas-Peucker 简化阈值 (m)
int    g_fp_resample_n     = 16;        // 均匀重采样点数 (固定输出长度)
// 矩形判定阈值:DP 简化后 4 个点 + 内角接近直角 + 对边近似相等
double g_fp_rect_angle_tol = 25.0;      // 内角偏离 90° 的容差 (度)
double g_fp_rect_side_tol  = 0.15;      // 对边长度偏差容差 (相对较短边的比例)

// ---------- 尺寸/朝向时间平滑参数 (可通过 yaml/launch 配置) ----------
bool   g_shape_smooth_enabled = true;   // 总开关:是否对 shape.dimensions / yaw 做时间平滑
double g_shape_alpha          = 0.3;    // EMA 新观测权重 (0~1, 越小越稳)

// ---------- GPS 缓存:上一帧自车 pose + 当前 pose ----------
// 用 ENU 平面: e(东)、n(北)、alt(高度)、Heading/Pitch/Roll (弧度)。
// body->map 变换与 perception_main_car.cpp 保持一致:
//   gps_q = AngleAxis(Heading,Z) * AngleAxis(-Pitch,Y) * AngleAxis(Roll,X)
//   gps_t = (e, n, Altitude)
struct GpsState {
  bool valid = false;      // 最近一条是否可用
  double e = 0.0, n = 0.0; // 最近一条 ENU
  double alt = 0.0;        // 最近一条 Altitude (m)
  double yaw = 0.0;        // 最近一条 heading (弧度)
  double pitch = 0.0;      // 最近一条 pitch (弧度)
  double roll = 0.0;       // 最近一条 roll (弧度)
  double vel = 0.0;        // 自车速度 (m/s),用于目标绝对速度补偿
  double acc_z = 0.0;      // 横摆角速度 (deg/s),沿用 perception 的横向速度估算
};
GpsState g_gps;            // 当前
GpsState g_gps_prev;       // 上一帧 (算 ego 增量)

// GPS body->map 变换
struct BodyToMap {
  bool valid = false;     // false = GPS 未同步,输出 frame_id=base_link
  Eigen::Quaterniond q;  // 完整姿态 (Heading/Pitch/Roll)
  Eigen::Vector3d t;     // (e, n, Altitude)
};
// GPS 姿态 -> body->map 旋转 (与 perception_main_car.cpp 一致)
static Eigen::Quaterniond gpsQuaternion(const GpsState &g) {
  return Eigen::Quaterniond(
      Eigen::AngleAxisd(g.yaw, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(-g.pitch, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(g.roll, Eigen::Vector3d::UnitX()));
}
BodyToMap getBodyToMap() {
  BodyToMap b2m;
  b2m.valid = g_gps.valid && g_gps_prev.valid;
  if (!b2m.valid) return b2m;
  b2m.q = gpsQuaternion(g_gps);
  b2m.t = Eigen::Vector3d(g_gps.e, g_gps.n, g_gps.alt);
  return b2m;
}

// 发布 map -> truck_1/base_link 的 TF。
// RViz 的 Fixed Frame 必须在 TF 树里存在,否则整个场景不渲染。
// GPS 可用时用 GPS 位姿;不可用时退化为单位变换,保证帧存在可显示。
void broadcastMapToBaseLink(const ros::Time &stamp) {
  if (g_tf_broadcaster == nullptr) return;
  tf::Transform map_base;
  if (g_gps.valid) {
    // 与目标转换使用同一套完整位姿 (含高度/俯仰/横滚)
    const Eigen::Quaterniond q = gpsQuaternion(g_gps);
    map_base.setOrigin(tf::Vector3(g_gps.e, g_gps.n, g_gps.alt));
    map_base.setRotation(tf::Quaternion(q.x(), q.y(), q.z(), q.w()));
  } else {
    map_base.setIdentity();
  }
  g_tf_broadcaster->sendTransform(
      tf::StampedTransform(map_base, stamp, g_map_frame, g_body_frame));
}

// ---------- GPS 增量 (上一帧 → 当前帧) ----------
// 补偿量在"上一帧车辆系"下:
//   ego_dx = cos(yaw_prev)*(e_cur-e_prev) + sin(yaw_prev)*(n_cur-n_prev)
//   ego_dy = -sin(yaw_prev)*(e_cur-e_prev) + cos(yaw_prev)*(n_cur-n_prev)
//   ego_dyaw = yaw_cur - yaw_prev
struct EgoDelta {
  bool valid = false;
  double dx = 0.0, dy = 0.0, dyaw = 0.0;
};
EgoDelta computeEgoDelta() {
  EgoDelta d;
  if (!g_gps.valid || !g_gps_prev.valid) return d;
  const double de = g_gps.e - g_gps_prev.e;
  const double dn = g_gps.n - g_gps_prev.n;
  const double cy = std::cos(g_gps_prev.yaw), sy = std::sin(g_gps_prev.yaw);
  d.dx = cy * de + sy * dn;
  d.dy = -sy * de + cy * dn;
  d.dyaw = std::atan2(std::sin(g_gps.yaw - g_gps_prev.yaw),
                      std::cos(g_gps.yaw - g_gps_prev.yaw));
  d.valid = true;
  return d;
}

// 消息 -> 跟踪量测 (车辆系)
void toMeasurements(const object_msgs::DynamicObjectArray &msg,
                    std::vector<cluster_track::Box> *boxes,
                    std::vector<int> *types) {
  boxes->clear();
  types->clear();
  boxes->reserve(msg.objects.size());
  types->reserve(msg.objects.size());

  for (size_t i = 0; i < msg.objects.size(); ++i) {
    const auto &o = msg.objects[i];
    cluster_track::Box box;
    box.id = static_cast<int>(i);
    box.position = Eigen::Vector3f(
        static_cast<float>(o.state.pose_covariance.pose.position.x),
        static_cast<float>(o.state.pose_covariance.pose.position.y), 0.0f);
    box.dimension = Eigen::Vector3f(
        o.shape.dimensions.x, o.shape.dimensions.y, o.shape.dimensions.z);

    if (o.state.twist_reliable) {
      const double vx = o.state.twist_covariance.twist.linear.x;
      const double vy = o.state.twist_covariance.twist.linear.y;
      if (std::isfinite(vx) && std::isfinite(vy)) {
        box.velocity = Eigen::Vector3f(static_cast<float>(vx),
                                       static_cast<float>(vy), 0.0f);
        box.has_velocity = true;
      }
    }

    const auto &q = o.state.pose_covariance.pose.orientation;
    const Eigen::Quaterniond oq(q.w, q.x, q.y, q.z);
    const Eigen::Matrix3d R = oq.toRotationMatrix();
    box.quaternion = Eigen::Quaternionf(Eigen::AngleAxisf(
        static_cast<float>(std::atan2(R(1, 0), R(0, 0))),
        Eigen::Vector3f::UnitZ()));

    boxes->push_back(box);
    types->push_back(static_cast<int>(o.semantic.type));
  }
}

// ============== footprint 空间/时间平滑 ==============

// 线段 ab 上点 c 的距离
static double segDist2D(double ax, double ay, double bx, double by,
                        double cx, double cy) {
  const double dx = bx - ax, dy = by - ay;
  const double len2 = dx * dx + dy * dy;
  if (len2 < 1e-9) return std::hypot(cx - ax, cy - ay);
  double t = ((cx - ax) * dx + (cy - ay) * dy) / len2;
  t = std::max(0.0, std::min(1.0, t));
  const double px = ax + t * dx, py = ay + t * dy;
  return std::hypot(cx - px, cy - py);
}

// Douglas-Peucker 简化 (闭合多边形)
static std::vector<std::pair<double, double>> douglasPeucker(
    const std::vector<std::pair<double, double>> &pts, double tol) {
  const int n = static_cast<int>(pts.size());
  if (n < 3) return pts;
  std::vector<bool> keep(n, true);
  // 闭合多边形:先找到距离首尾点连线最远的点做起点,然后两边递归
  double max_d = 0;
  int max_i = 0;
  for (int i = 1; i < n - 1; ++i) {
    const double d = segDist2D(pts.front().first, pts.front().second,
                                pts.back().first, pts.back().second,
                                pts[i].first, pts[i].second);
    if (d > max_d) { max_d = d; max_i = i; }
  }
  if (max_d <= tol) {
    // 所有点都在线段首尾附近,直接返回首尾 + 最远点
    keep.assign(n, false);
    keep.front() = keep.back() = keep[max_i] = true;
  } else {
    std::function<void(int, int)> rdp = [&](int lo, int hi) {
      if (hi - lo <= 1) return;
      double mxd = 0; int mxi = lo + 1;
      for (int i = lo + 1; i < hi; ++i) {
        const double d = segDist2D(pts[lo].first, pts[lo].second,
                                   pts[hi].first, pts[hi].second,
                                   pts[i].first, pts[i].second);
        if (d > mxd) { mxd = d; mxi = i; }
      }
      if (mxd > tol) {
        rdp(lo, mxi);
        rdp(mxi, hi);
      } else {
        for (int i = lo + 1; i < hi; ++i) keep[i] = false;
      }
    };
    rdp(0, n - 1);
  }
  std::vector<std::pair<double, double>> out;
  for (int i = 0; i < n; ++i) if (keep[i]) out.push_back(pts[i]);
  // 如果末尾和首点几乎重合,去掉末尾
  if (out.size() >= 2) {
    const auto &f = out.front(), &b = out.back();
    if (std::hypot(b.first - f.first, b.second - f.second) < 0.05) out.pop_back();
  }
  return out;
}

// 闭合多边形绕序: 1=逆时针, -1=顺时针
static int polygonWinding(const std::vector<std::pair<double, double>> &pts) {
  if (pts.size() < 3) return 1;
  double area = 0;
  for (size_t i = 0; i < pts.size(); ++i) {
    const auto &a = pts[i], &b = pts[(i + 1) % pts.size()];
    area += a.first * b.second - b.first * a.second;
  }
  return area > 0 ? 1 : -1;
}

// 确保顺时针绕序(统一绕序才可以做逐点平均)
static void ensureClockwise(std::vector<std::pair<double, double>> *pts) {
  if (polygonWinding(*pts) == 1) std::reverse(pts->begin(), pts->end());
}

// 沿周长均匀重采样到 N 个点 (闭合多边形)
static std::vector<std::pair<double, double>> resampleUniform(
    const std::vector<std::pair<double, double>> &pts, int n_out) {
  if (pts.empty() || n_out < 3) return pts;
  const int n = static_cast<int>(pts.size());
  // 计算每段长度
  std::vector<double> cum = {0.0};
  for (int i = 0; i < n; ++i) {
    const auto &a = pts[i], &b = pts[(i + 1) % n];
    cum.push_back(cum.back() + std::hypot(b.first - a.first, b.second - a.second));
  }
  const double total = cum.back();
  if (total < 1e-6) return pts;  // 退化 polygon
  std::vector<std::pair<double, double>> out(n_out);
  for (int j = 0; j < n_out; ++j) {
    const double t = (cum.back() * j) / n_out;  // 目标距离
    // 二分查找所在段
    int lo = 0, hi = n;
    while (lo < hi - 1) {
      int mid = (lo + hi) / 2;
      if (cum[mid] <= t) lo = mid; else hi = mid;
    }
    const double seg = cum[hi] - cum[lo];
    const double ratio = (seg > 1e-9) ? (t - cum[lo]) / seg : 0.0;
    out[j].first = pts[lo].first + ratio * (pts[hi % n].first - pts[lo].first);
    out[j].second = pts[lo].second + ratio * (pts[hi % n].second - pts[lo].second);
  }
  return out;
}

// 计算 footprint 的 OBB 面积和短边长度 (PCA 主轴), 用于判定是否为朝向不可靠的微小物体。
static void footprintObbSize(const std::vector<std::pair<double, double>> &pts,
                             double &area, double &min_side) {
  area = 0.0; min_side = 0.0;
  const int n = static_cast<int>(pts.size());
  if (n < 3) return;
  double cx = 0, cy = 0;
  for (const auto &p : pts) { cx += p.first; cy += p.second; }
  cx /= n; cy /= n;
  double sxx = 0, syy = 0, sxy = 0;
  for (const auto &p : pts) {
    const double dx = p.first - cx, dy = p.second - cy;
    sxx += dx * dx; syy += dy * dy; sxy += dx * dy;
  }
  const double yaw = 0.5 * std::atan2(2 * sxy, sxx - syy);
  const double cs = std::cos(yaw), sn = std::sin(yaw);
  double mn1 = 1e9, mx1 = -1e9, mn2 = 1e9, mx2 = -1e9;
  for (const auto &p : pts) {
    const double e1 = (p.first - cx) * cs + (p.second - cy) * sn;
    const double e2 = -(p.first - cx) * sn + (p.second - cy) * cs;
    mn1 = std::min(mn1, e1); mx1 = std::max(mx1, e1);
    mn2 = std::min(mn2, e2); mx2 = std::max(mx2, e2);
  }
  const double w = mx1 - mn1, h = mx2 - mn2;
  area = w * h;
  min_side = std::min(w, h);
}

// 综合对齐: 将 curr 绕质心旋转 (0/90/180/270°) 并循环移位, 使其与稳定的 prev 最佳对齐。
// 处理通用路径下两类导致旋转的歧义:
//   1) 近矩形/方形的朝向 90°/180° 对称 —— 检测器帧间选出的主轴不同, 实际点云被
//      整体旋转 90°/180° 报出, 单纯相位对齐无法纠正;
//   2) 闭合多边形起始顶点的相位错位。
// 以平滑后的 prev 为参考锚点, 非对称形状会自然选到正确旋转, 近对称形状则锁定到
// 历史朝向, 保证帧间一致。复杂度 O(4·n²), n≤~40, 可忽略。
// lock_rotation=true 时只尝试 0° 旋转 (用于微小物体: 朝向不可靠, 直接锁死历史朝向,
//   仅靠相位对齐保持顶点对应, 杜绝可见旋转)。
static std::vector<std::pair<double, double>> alignPolygonToReference(
    const std::vector<std::pair<double, double>> &curr_in,
    const std::vector<std::pair<double, double>> &prev,
    bool lock_rotation = false) {
  const int n = static_cast<int>(curr_in.size());
  if (n < 3 || static_cast<int>(prev.size()) != n) return curr_in;

  double cx = 0, cy = 0;
  for (const auto &p : curr_in) { cx += p.first; cy += p.second; }
  cx /= n; cy /= n;

  double best_sum = 1e18;
  std::vector<std::pair<double, double>> best = curr_in;
  const double rots[4] = {0.0, M_PI / 2, M_PI, 3 * M_PI / 2};
  const int nrot = lock_rotation ? 1 : 4;   // 微小物体只允许 0° 旋转, 锁朝向
  for (int ri = 0; ri < nrot; ++ri) {
    const double r = rots[ri];
    const double cs = std::cos(r), sn = std::sin(r);
    std::vector<std::pair<double, double>> rot(n);
    for (int i = 0; i < n; ++i) {
      const double dx = curr_in[i].first - cx, dy = curr_in[i].second - cy;
      rot[i] = {cx + dx * cs - dy * sn, cy + dx * sn + dy * cs};
    }
    for (int k = 0; k < n; ++k) {
      double sum = 0.0;
      for (int i = 0; i < n; ++i) {
        const auto &a = rot[(i + k) % n];
        const auto &b = prev[i];
        const double ddx = a.first - b.first, ddy = a.second - b.second;
        sum += ddx * ddx + ddy * ddy;
      }
      if (sum < best_sum) {
        best_sum = sum;
        for (int i = 0; i < n; ++i) best[i] = rot[(i + k) % n];
      }
    }
  }
  return best;
}

// --- 矩形参数:中心点,朝向,长宽 ---
// 矩形走"参数层面 EMA",避免角点逐点 EMA 后变成圆角。
struct RectParams {
  bool valid = false;
  double cx = 0, cy = 0;   // 中心
  double yaw = 0;           // 主方向弧度 (车辆长轴方向)
  double w = 0, h = 0;     // 长宽 (w ≥ h)
};

// 用原始 polygon 的所有点 (不 DP 简化) 判定是否近似矩形,并返回参数。
// 判定条件:
//   1) Douglas-Peucker 简化后恰好 4 个点;
//   2) 四个内角都接近 90° (|cosθ| < sin(g_fp_rect_angle_tol°));
//   3) 对边长度近似相等 (相对偏差 < g_fp_rect_side_tol)。
// 满足以上条件 → 重建为精确矩形;否则 valid=false。
static RectParams detectRectParams(
    const std::vector<std::pair<double, double>> &pts) {
  RectParams rp;
  if (pts.size() < 4) return rp;
  // 1) DP 简化,容差稍松一点让噪声角点被并掉
  auto simp = douglasPeucker(pts, g_fp_dp_tolerance);
  if (simp.size() != 4) return rp;

  // 2) 四个内角
  auto angleAt = [&](int i) -> double {
    const auto &prev = simp[(i + 3) % 4];
    const auto &curr = simp[i];
    const auto &next = simp[(i + 1) % 4];
    const double v1x = curr.first  - prev.first;
    const double v1y = curr.second - prev.second;
    const double v2x = next.first - curr.first;
    const double v2y = next.second - curr.second;
    const double d1 = std::hypot(v1x, v1y);
    const double d2 = std::hypot(v2x, v2y);
    if (d1 < 1e-6 || d2 < 1e-6) return 0.0;
    // cos(内角):两个相邻边向量的点积 / (|v1||v2|)
    // 四边形内角 + 外角 = 180°,外角 = 两个边向量夹角,所以 cos(内角) = -cos(外角)
    const double cos_ext = (v1x * v2x + v1y * v2y) / (d1 * d2);
    // 替换原来那一行
    double c = cos_ext;
    if(c > 1.0) c = 1.0;
    if(c < -1.0) c = -1.0;
    return std::acos(c) * 180.0 / M_PI;

   // return std::acos(std::clamp(cos_ext, -1.0, 1.0)) * 180.0 / M_PI;
  };
  const double tol_rad = g_fp_rect_angle_tol * M_PI / 180.0;
  const double sin_tol = std::sin(tol_rad);  // |cos(内角)| < sin_tol 等价于 |90° - 内角| < tol
  for (int i = 0; i < 4; ++i) {
    // prev→curr 和 curr→next 的夹角外角,内角 = 180° - 外角
    const auto &a = simp[(i + 3) % 4];
    const auto &b = simp[i];
    const auto &c = simp[(i + 1) % 4];
    const double ux = b.first - a.first, uy = b.second - a.second;
    const double vx = c.first - b.first, vy = c.second - b.second;
    const double cu = std::hypot(ux, uy), cv = std::hypot(vx, vy);
    if (cu < 1e-6 || cv < 1e-6) return rp;
    const double dot = ux * vx + uy * vy;
    const double cos_ext = dot / (cu * cv);
    // 内角接近 90° → 外角接近 90° → |cos_ext| 接近 0
    if (std::fabs(cos_ext) > sin_tol) return rp;
  }

  // 3) 对边长度近似相等
  double side_len[4];
  for (int i = 0; i < 4; ++i) {
    const auto &a = simp[i], &b = simp[(i + 1) % 4];
    side_len[i] = std::hypot(b.first - a.first, b.second - a.second);
  }
  const double L = std::min(side_len[0], side_len[2]);  // 较短对边 1
  const double M = std::min(side_len[1], side_len[3]);  // 较短对边 2
  if (L < 1e-3) return rp;
  if (std::fabs(side_len[0] - side_len[2]) / L > g_fp_rect_side_tol) return rp;
  if (std::fabs(side_len[1] - side_len[3]) / M > g_fp_rect_side_tol) return rp;

  // 4) 提取参数:中心 + 主方向 + 长宽
  //    关键不变量: w 必须沿 yaw 方向 (rectToCorners 假设如此), h 垂直于 yaw。
  //    选较长的那组对边作为主方向, 令 w = 该组长度, yaw = 该边方向。
  double cx = 0, cy = 0;
  for (const auto &p : simp) { cx += p.first; cy += p.second; }
  cx /= 4.0; cy /= 4.0;
  const double lenA = std::max(side_len[0], side_len[2]);  // 对边组 A: 边 0/2
  const double lenB = std::max(side_len[1], side_len[3]);  // 对边组 B: 边 1/3
  double w, h, yaw;
  if (lenA >= lenB) {
    w = lenA; h = lenB;
    yaw = std::atan2(simp[1].second - simp[0].second, simp[1].first - simp[0].first);
  } else {
    w = lenB; h = lenA;
    yaw = std::atan2(simp[2].second - simp[1].second, simp[2].first - simp[1].first);
  }

  rp.valid = true;
  rp.cx = cx; rp.cy = cy;
  rp.yaw = yaw;
  rp.w = w; rp.h = h;
  return rp;
}

// 用矩形参数生成闭合 polygon (4 个角点,顺时针绕序)
static std::vector<std::pair<double, double>> rectToCorners(const RectParams &rp) {
  const double cy = std::cos(rp.yaw), sy = std::sin(rp.yaw);
  const double hx = rp.w * 0.5, hy = rp.h * 0.5;
  // 四个角,顺时针绕序
  std::vector<std::pair<double, double>> corners = {
    {rp.cx - cy * hx + sy * hy, rp.cy - sy * hx - cy * hy},  // 左下
    {rp.cx - cy * hx - sy * hy, rp.cy - sy * hx + cy * hy},  // 左上
    {rp.cx + cy * hx - sy * hy, rp.cy + sy * hx + cy * hy},  // 右上
    {rp.cx + cy * hx + sy * hy, rp.cy + sy * hx - cy * hy},  // 右下
  };
  return corners;
}

// 时间 EMA 在参数层面:cx,cy,w,h 直接做线性插值,yaw 处理角度环绕。
// 矩形在几何上对称: yaw 与 yaw+180° 等价(同 w,h), yaw 与 yaw+90° 等价(w,h 互换)。
// 若不消除这些等价, 检测器每帧选出的 yaw 可能在 0/90/180/270° 间跳变,
// EMA 会追着跳变目标跑, 表现为平滑后的矩形持续旋转。这里先把 curr 规整到
// 与 prev.yaw 角距最近的那个对称等价, 再做插值。
static RectParams blendRectParams(const RectParams &curr, const RectParams &prev, double alpha) {
  RectParams rp;
  rp.valid = true;

  // curr 的 4 个对称等价表示
  struct Cand { double yaw, w, h; };
  const Cand cands[4] = {
    {curr.yaw,               curr.w, curr.h},  //  0°
    {curr.yaw + M_PI / 2,    curr.h, curr.w},  // +90°, w/h 互换
    {curr.yaw + M_PI,        curr.w, curr.h},  // +180°
    {curr.yaw + 3 * M_PI / 2, curr.h, curr.w}, // +270°, w/h 互换
  };
  Cand best = cands[0];
  double best_dist = 1e9;
  for (const auto &c : cands) {
    double dy = std::fmod(c.yaw - prev.yaw, 2 * M_PI);
    if (dy > M_PI) dy -= 2 * M_PI;
    if (dy < -M_PI) dy += 2 * M_PI;
    if (std::fabs(dy) < best_dist) { best_dist = std::fabs(dy); best = c; }
  }

  rp.cx = alpha * curr.cx + (1 - alpha) * prev.cx;
  rp.cy = alpha * curr.cy + (1 - alpha) * prev.cy;
  rp.w  = alpha * best.w  + (1 - alpha) * prev.w;
  rp.h  = alpha * best.h  + (1 - alpha) * prev.h;
  // yaw 沿最短角距方向插值
  double dy = std::fmod(best.yaw - prev.yaw, 2 * M_PI);
  if (dy > M_PI) dy -= 2 * M_PI;
  if (dy < -M_PI) dy += 2 * M_PI;
  rp.yaw = std::fmod(prev.yaw + alpha * dy + M_PI, 2 * M_PI) - M_PI;
  return rp;
}

// --- 主入口: 对原始 footprint 做空间平滑 + 时间 EMA ---
static geometry_msgs::Polygon smoothFootprint(
    int track_id, const geometry_msgs::Polygon &raw_fp) {
  geometry_msgs::Polygon out;
  if (raw_fp.points.size() < 3) return out;

  // 开关关闭:直接原样返回,不做平滑(也不写缓存,避免开关反复切换时旧数据污染)
  if (!g_fp_smooth_enabled) {
    out = raw_fp;
    return out;
  }

  // 1) 原始点转 vector<pair>
  std::vector<std::pair<double, double>> pts;
  pts.reserve(raw_fp.points.size());
  for (const auto &p : raw_fp.points)
    pts.emplace_back(static_cast<double>(p.x), static_cast<double>(p.y));

  // ---- 矩形快速路径:规则四边形走参数层面 EMA,保证平滑后仍然是矩形 ----
  RectParams rp_curr = detectRectParams(pts);
  if (rp_curr.valid) {
    RectParams rp_blended = rp_curr;
    auto it = g_footprint_cache.find(track_id);
    if (it != g_footprint_cache.end() && it->second.points.size() >= 3) {
      // 从缓存 polygon 里提取上一帧矩形参数 —— 对缓存 polygon 做 DP 简化
      std::vector<std::pair<double, double>> prev_pts;
      prev_pts.reserve(it->second.points.size());
      for (const auto &p : it->second.points)
        prev_pts.emplace_back(static_cast<double>(p.x), static_cast<double>(p.y));
      RectParams rp_prev = detectRectParams(prev_pts);
      if (rp_prev.valid) rp_blended = blendRectParams(rp_curr, rp_prev, g_fp_alpha);
      // 如果缓存不是矩形 (比如之前是不规则的) 就跳过 EMA,直接用当前矩形参数
    }
    // 用参数重建精确矩形 polygon (4 角点,保持矩形)
    std::vector<std::pair<double, double>> rect_corners = rectToCorners(rp_blended);
    for (const auto &p : rect_corners) {
      geometry_msgs::Point32 q;
      q.x = static_cast<float>(p.first);
      q.y = static_cast<float>(p.second);
      q.z = 0.0f;
      out.points.push_back(q);
    }
    g_footprint_cache[track_id] = out;
    return out;
  }
  // ---- 矩形路径结束,以下是不规则 polygon 的原逻辑 ----

  // 2) 空间: Douglas-Peucker 简化 (去掉 LiDAR 扫描线噪声)
  pts = douglasPeucker(pts, g_fp_dp_tolerance);

  // 2.5) 判定是否为朝向不可靠的微小物体 (面积过小或短边过短):
  //      这类目标多为杂波/小物体, 朝向本就不可观, 时间平滑只会把输入的朝向抖动
  //      放大成可见旋转。对它们锁死历史朝向 (仅相位对齐), 不允许 90°/180° 翻转。
  constexpr double kMinSmoothArea = 0.25;   // m²
  constexpr double kMinSmoothSide = 0.25;   // m
  double fp_area = 0, fp_min_side = 0;
  footprintObbSize(pts, fp_area, fp_min_side);
  const bool is_small = (fp_area < kMinSmoothArea || fp_min_side < kMinSmoothSide);

  // 3) 空间: 顺时针绕序归一化 (保证缓存帧间绕序一致)
  ensureClockwise(&pts);

  // 3.5) 微小物体: 冻结首帧相对形状, 仅按当前质心重定位, 不做时间 EMA。
  //      这样即使原始输入朝向/关联抖动, 输出形状也永不旋转, 位置仍跟随当前质心。
  if (is_small && !pts.empty()) {
    double ccx = 0, ccy = 0;
    for (const auto &p : pts) { ccx += p.first; ccy += p.second; }
    ccx /= pts.size(); ccy /= pts.size();
    auto fit = g_fp_frozen_rel.find(track_id);
    if (fit != g_fp_frozen_rel.end() && !fit->second.empty()) {
      // 复用冻结相对形状, 重定位到当前质心
      pts.clear();
      pts.reserve(fit->second.size());
      for (const auto &rp : fit->second)
        pts.emplace_back(rp.first + ccx, rp.second + ccy);
    } else {
      // 首帧: 记录相对质心的形状作为冻结模板
      std::vector<std::pair<double, double>> rel;
      rel.reserve(pts.size());
      for (const auto &p : pts) rel.emplace_back(p.first - ccx, p.second - ccy);
      g_fp_frozen_rel[track_id] = std::move(rel);
    }
    // 微小物体不做时间 EMA, 直接落到最终重采样输出
  }

  // 4) 时间: 指数移动平均 (α=g_fp_alpha, 新观测权重) —— 仅非微小物体
  if (!is_small) {
    auto it = g_footprint_cache.find(track_id);
    if (it != g_footprint_cache.end() && it->second.points.size() >= 3) {
      std::vector<std::pair<double, double>> prev_pts;
      prev_pts.reserve(it->second.points.size());
      for (const auto &p : it->second.points)
        prev_pts.emplace_back(static_cast<double>(p.x), static_cast<double>(p.y));

      // 对 prev_pts 也做 DP + 重采样, 和当前对齐
      prev_pts = douglasPeucker(prev_pts, g_fp_dp_tolerance);
      ensureClockwise(&prev_pts);

      // 两个 polygon 都重采样到固定 N 点, 朝向+相位对齐到稳定的 prev 后再逐点平均
      const int n = std::max(pts.size(), prev_pts.size());
      if (n >= 3) {
        auto curr_r = resampleUniform(pts, n);
        auto prev_r = resampleUniform(prev_pts, n);
        curr_r = alignPolygonToReference(curr_r, prev_r, is_small);  // 微小物体锁朝向
        std::vector<std::pair<double, double>> blended(n);
        for (int i = 0; i < n; ++i) {
          blended[i].first  = g_fp_alpha * curr_r[i].first  + (1 - g_fp_alpha) * prev_r[i].first;
          blended[i].second = g_fp_alpha * curr_r[i].second + (1 - g_fp_alpha) * prev_r[i].second;
        }
        pts = std::move(blended);
      }
    }
  }

  // 5) 空间: 均匀重采样到固定 g_fp_resample_n 点 (下游用起来方便)
  pts = resampleUniform(pts, g_fp_resample_n);

  // 6) 写回缓存 + 输出
  for (const auto &p : pts) {
    geometry_msgs::Point32 q;
    q.x = static_cast<float>(p.first);
    q.y = static_cast<float>(p.second);
    q.z = 0.0f;
    out.points.push_back(q);
  }
  // 缓存存一份, 用于下一帧 EMA
  g_footprint_cache[track_id] = out;
  return out;
}

// --- 尺寸时间平滑: 对 shape.dimensions 做逐航迹 EMA, 避免逐帧跳动 ---
static geometry_msgs::Vector3 smoothDimensions(
    int track_id, const geometry_msgs::Vector3 &raw) {
  if (!g_shape_smooth_enabled) {
    g_dim_cache[track_id] = raw;
    return raw;
  }
  geometry_msgs::Vector3 out = raw;
  auto it = g_dim_cache.find(track_id);
  if (it != g_dim_cache.end()) {
    const double a = g_shape_alpha;
    out.x = a * raw.x + (1.0 - a) * it->second.x;
    out.y = a * raw.y + (1.0 - a) * it->second.y;
    out.z = a * raw.z + (1.0 - a) * it->second.z;
  }
  g_dim_cache[track_id] = out;
  return out;
}

// --- 朝向时间平滑: 角度沿最短角距做 EMA ---
static double smoothYaw(int track_id, double raw_yaw) {
  if (!g_shape_smooth_enabled) {
    g_yaw_cache[track_id] = raw_yaw;
    return raw_yaw;
  }
  double out = raw_yaw;
  auto it = g_yaw_cache.find(track_id);
  if (it != g_yaw_cache.end()) {
    const double d = std::atan2(std::sin(raw_yaw - it->second),
                                std::cos(raw_yaw - it->second));
    out = it->second + g_shape_alpha * d;
  }
  out = std::atan2(std::sin(out), std::cos(out));
  g_yaw_cache[track_id] = out;
  return out;
}

// --- 清理过期缓存条目 (每帧末调用) ---
static void pruneStaleFootprintCache(const std::vector<int> &active_ids) {
  // 标记活跃 id
  std::set<int> active_set(active_ids.begin(), active_ids.end());
  for (auto it = g_footprint_cache.begin(); it != g_footprint_cache.end(); ) {
    if (active_set.count(it->first) == 0)
      it = g_footprint_cache.erase(it);
    else ++it;
  }
  // 同步清理微小物体的冻结形状缓存
  for (auto it = g_fp_frozen_rel.begin(); it != g_fp_frozen_rel.end(); ) {
    if (active_set.count(it->first) == 0)
      it = g_fp_frozen_rel.erase(it);
    else ++it;
  }
  // 同步清理尺寸/朝向平滑缓存
  for (auto it = g_dim_cache.begin(); it != g_dim_cache.end(); ) {
    if (active_set.count(it->first) == 0)
      it = g_dim_cache.erase(it);
    else ++it;
  }
  for (auto it = g_yaw_cache.begin(); it != g_yaw_cache.end(); ) {
    if (active_set.count(it->first) == 0)
      it = g_yaw_cache.erase(it);
    else ++it;
  }
}

// 车辆系 footprint -> map 系 (p_map = R*p_body + t)
// R/t 与 perception_main_car.cpp 一致: 完整姿态 + ENU 平面位置
static void transformFootprint(
    const geometry_msgs::Polygon &body_fp, const BodyToMap &b2m,
    geometry_msgs::Polygon *map_fp) {
  map_fp->points.clear();
  const auto R = b2m.q.toRotationMatrix();
  map_fp->points.reserve(body_fp.points.size());
  for (const auto &p : body_fp.points) {
    Eigen::Vector3d p_body(p.x, p.y, 0.0);
    Eigen::Vector3d p_map = R * p_body + b2m.t;
    geometry_msgs::Point32 q;
    q.x = static_cast<float>(p_map.x());
    q.y = static_cast<float>(p_map.y());
    q.z = 0.0f;
    map_fp->points.push_back(q);
  }
}

// 组装并发布跟踪结果。
// 设计(三明确):
//   1) 跟踪器始终工作在车辆系,输出 trk.x/y/yaw/v 都是 base_link 下;
//   2) 可视化 + 主话题 /tracked_obstacles 始终为车辆系(frame_id=truck_1/base_link);
//   3) 副话题 /global_tracked_obstacles_map 仅在 GPS 有效(b2m.valid)时发布,
//      此时把同一份车辆系航迹整体转到 map 系输出,frame_id=map。
// raw/boxes/types 是车辆系下最近一帧量测,用于关联尺寸/类型/轮廓。
void publishTracks(const object_msgs::DynamicObjectArray *raw,
                   const std::vector<cluster_track::Box> &boxes,
                   const std::vector<int> &types,
                   const std_msgs::Header &header,
                   const BodyToMap &b2m) {
  const auto tracks = g_tracker.getConfirmedTracks();

  // ---------- 主输出: 车辆系 (每帧都发) ----------
  object_msgs::DynamicObjectArray out_body;
  out_body.header = header;
  out_body.header.frame_id = g_body_frame;
  out_body.objects.reserve(tracks.size());

  // ---------- 副输出: map 系 (仅 GPS 有效时组装) ----------
  object_msgs::DynamicObjectArray out_map;
  const bool publish_map = b2m.valid && g_pub_map;
  if (publish_map) {
    out_map.header = header;
    out_map.header.frame_id = g_map_frame;
    out_map.objects.reserve(tracks.size());
  }

  visualization_msgs::MarkerArray markers;
  markers.markers.reserve(tracks.size() * 3);
  const bool do_markers = g_publish_markers && !tracks.empty();
  // 订阅话题(原始量测)的轮廓可视化,用于和跟踪输出轮廓对比
  const bool do_raw_markers =
      g_publish_markers && raw != nullptr && !raw->objects.empty();

  for (const auto &trk : tracks) {
    // 关联本帧量测: 直接使用关联阶段产出的 matched_box_idx, 不再用航迹
    // 估计位置重新做最近邻匹配 —— 匈牙利/PDA 已把量测与航迹一对一锁定,
    // 事后 NN 可能因估计位置偏移而把邻近目标的尺寸/轮廓套错。
    const int matched = trk.matched_box_idx;
    const bool has_meas =
        raw != nullptr && matched >= 0 &&
        matched < static_cast<int>(raw->objects.size()) &&
        matched < static_cast<int>(boxes.size());

    const int smooth_type = g_tracker.smoothedType(trk.id);
    const int final_type = smooth_type >= 0 ? smooth_type
                         : (has_meas ? types[matched] : 0);
    // 朝向时间平滑: 输出 pose 与可视化统一使用平滑后的 yaw
    const double out_yaw = smoothYaw(trk.id, trk.yaw);

    // ----- 基础字段: dimension / footprint 形状 -----
    // 原始 perception 发布的 footprint → 空间去噪 + 时间 EMA 平滑;
    // dimensions 同样做时间 EMA, 避免尺寸逐帧跳动。
    geometry_msgs::Polygon body_fp;
    object_msgs::Shape shape;
    shape.type = object_msgs::Shape::POLYGON;
    if (has_meas) {
      shape.dimensions =
          smoothDimensions(trk.id, raw->objects[matched].shape.dimensions);
      // 对原始 footprint 做平滑:空间去噪 + 时间指数移动平均
      if (raw->objects[matched].shape.footprint.points.size() >= 3) {
        body_fp = smoothFootprint(trk.id, raw->objects[matched].shape.footprint);
      } else {
        // 本帧无量测轮廓时复用缓存里的平滑 polygon
        auto ci = g_footprint_cache.find(trk.id);
        if (ci != g_footprint_cache.end()) body_fp = ci->second;
      }
    } else {
      // 无匹配量测(纯预测滑行): 复用上一帧平滑后的尺寸/轮廓, 而非固定 1×1×1
      auto di = g_dim_cache.find(trk.id);
      if (di != g_dim_cache.end()) {
        shape.dimensions = di->second;
      } else {
        shape.dimensions.x = 1.0;
        shape.dimensions.y = 1.0;
        shape.dimensions.z = 1.0;
      }
      auto ci = g_footprint_cache.find(trk.id);
      if (ci != g_footprint_cache.end()) body_fp = ci->second;
    }

    // ----- 车辆系 obj -----
    object_msgs::DynamicObject obj_body;
    obj_body.id = std::string("t") + std::to_string(trk.id);
    obj_body.semantic.type = static_cast<uint32_t>(final_type);
    obj_body.shape = shape;
    obj_body.shape.footprint = body_fp;  // 原样车辆系 polygon
    // pose: 直接用 tracker 输出 (车辆系)
    obj_body.state.pose_covariance.pose.position.x = trk.x;
    obj_body.state.pose_covariance.pose.position.y = trk.y;
    const Eigen::Quaterniond q_body(
        Eigen::AngleAxisd(out_yaw, Eigen::Vector3d::UnitZ()));
    obj_body.state.pose_covariance.pose.orientation.x = q_body.x();
    obj_body.state.pose_covariance.pose.orientation.y = q_body.y();
    obj_body.state.pose_covariance.pose.orientation.z = q_body.z();
    obj_body.state.pose_covariance.pose.orientation.w = q_body.w();
    // 速度: tracker 输出 v,yaw → 车身系 vx,vy (雷达量测本身就是车身系相对速度)
    const double vx_body = trk.v * std::cos(trk.yaw);
    const double vy_body = trk.v * std::sin(trk.yaw);
    obj_body.state.twist_covariance.twist.linear.x = vx_body;
    obj_body.state.twist_covariance.twist.linear.y = vy_body;
    out_body.objects.push_back(obj_body);

    // ----- map 系 obj (条件组装) -----
    if (publish_map) {
      object_msgs::DynamicObject obj_map = obj_body;  // 拷贝语义/size/shape
      // pose: body→map (与 perception 一致: gps_q*p_body + gps_t)
      Eigen::Vector3d p_body(trk.x, trk.y, 0.0);
      Eigen::Vector3d p_map = b2m.q * p_body + b2m.t;
      obj_map.state.pose_covariance.pose.position.x = p_map.x();
      obj_map.state.pose_covariance.pose.position.y = p_map.y();
      // 朝向: 与 perception 一致, 直接四元数复合 gps_q * obs_q
      const Eigen::Quaterniond q_map = b2m.q * q_body;
      obj_map.state.pose_covariance.pose.orientation.x = q_map.x();
      obj_map.state.pose_covariance.pose.orientation.y = q_map.y();
      obj_map.state.pose_covariance.pose.orientation.z = q_map.z();
      obj_map.state.pose_covariance.pose.orientation.w = q_map.w();
      // 速度: 相对速度(车身系) + 自车速度(车身系) -> 绝对速度 -> 旋到 map 系
      // (自车速度补偿方式与 perception_main_car.cpp 一致)
      const double ego_vx = g_gps.vel;
      const double ego_vy = g_gps.acc_z * M_PI / 180.0 * 8.0;
      Eigen::Vector3d v_map =
          b2m.q * Eigen::Vector3d(vx_body + ego_vx, vy_body + ego_vy, 0.0);
      obj_map.state.twist_covariance.twist.linear.x = v_map.x();
      obj_map.state.twist_covariance.twist.linear.y = v_map.y();
      // footprint: body polygon 整体转 map
      if (body_fp.points.size() >= 3) {
        geometry_msgs::Polygon map_fp;
        transformFootprint(body_fp, b2m, &map_fp);
        obj_map.shape.footprint = map_fp;
      }
      out_map.objects.push_back(obj_map);
    }

    // ---------------- RViz 可视化 (始终车辆系) ----------------
    if (!do_markers) continue;

    const double out_x = obj_body.state.pose_covariance.pose.position.x;
    const double out_y = obj_body.state.pose_covariance.pose.position.y;
    const double cyaw = std::cos(out_yaw), syaw = std::sin(out_yaw);
    const double hx = std::max(0.5, shape.dimensions.x * 0.5);
    const double hy = std::max(0.5, shape.dimensions.y * 0.5);
    const double hz = std::max(0.5, shape.dimensions.z);

    Eigen::Vector3d corner[8];
    int ci = 0;
    for (int zi = 0; zi < 2; ++zi)
      for (int yi = 0; yi < 2; ++yi)
        for (int xi = 0; xi < 2; ++xi) {
          const double lx = xi ? hx : -hx;
          const double ly = yi ? hy : -hy;
          corner[ci++] = Eigen::Vector3d(out_x + cyaw * lx - syaw * ly,
                                         out_y + syaw * lx + cyaw * ly,
                                         zi ? hz : 0.0);
        }
    static const int kEdges[12][2] = {{0, 1}, {1, 3}, {2, 3}, {0, 2},
                                      {4, 5}, {5, 7}, {6, 7}, {4, 6},
                                      {0, 4}, {1, 5}, {2, 6}, {3, 7}};

    visualization_msgs::Marker box;
    box.header = out_body.header;
    box.ns = "global_track_box";
    box.id = trk.id;
    box.type = visualization_msgs::Marker::LINE_LIST;
    box.action = visualization_msgs::Marker::ADD;
    box.pose.orientation.w = 1.0;
    box.scale.x = 0.08;
    box.lifetime = ros::Duration(0.3);
    box.color.a = 1.0f;
    if (trk.is_static) {
      // 静态: 蓝色
      box.color.r = 0.1f; box.color.g = 0.4f; box.color.b = 1.0f;
    } else {
      // 动态: 保持原有绿色方案
      box.color.r = 0.1f; box.color.g = 0.9f; box.color.b = 0.2f;
    }
    for (const auto &e : kEdges) {
      geometry_msgs::Point p;
      p.x = corner[e[0]].x(); p.y = corner[e[0]].y(); p.z = corner[e[0]].z();
      box.points.push_back(p);
      p.x = corner[e[1]].x(); p.y = corner[e[1]].y(); p.z = corner[e[1]].z();
      box.points.push_back(p);
    }
    markers.markers.push_back(box);

    // footprint 轮廓投影点 (2D LINE_STRIP + 闭合)
    if (body_fp.points.size() >= 3) {
      visualization_msgs::Marker poly;
      poly.header = out_body.header;
      poly.ns = "global_track_footprint";
      poly.id = trk.id;
      poly.type = visualization_msgs::Marker::LINE_STRIP;
      poly.action = visualization_msgs::Marker::ADD;
      poly.pose.orientation.w = 1.0;
      poly.scale.x = 0.1;
      poly.lifetime = ros::Duration(0.3);
      if (trk.is_static) {
        // 静态: 蓝色 (略亮于 box,增强对比度)
        poly.color.r = 0.2f; poly.color.g = 0.5f; poly.color.b = 1.0f;
      } else {
        // 动态: 保持原有绿色方案
        poly.color.r = 0.2f; poly.color.g = 1.0f; poly.color.b = 0.4f;
      }
      poly.color.a = 1.0f;
      for (const auto &pt : body_fp.points) {
        geometry_msgs::Point p;
        p.x = pt.x; p.y = pt.y; p.z = 0.1;
        poly.points.push_back(p);
      }
      if (!poly.points.empty()) {
        poly.points.push_back(poly.points.front());
      }
      markers.markers.push_back(poly);
    }

    visualization_msgs::Marker text;
    text.header = out_body.header;
    text.ns = "global_track_id";
    text.id = trk.id;
    text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::Marker::ADD;
    text.pose.position.x = out_x;
    text.pose.position.y = out_y;
    text.pose.position.z = hz + 0.5;
    text.pose.orientation.w = 1.0;
    text.scale.z = 0.9;
    // 字体统一红色 (静态/动态都红色,在蓝/绿 box 上都能看清)
    text.color.r = 1.0f; text.color.g = 0.0f; text.color.b = 0.0f; text.color.a = 1.0f;
    text.lifetime = ros::Duration(0.3);
    const char *type_str = "other";
    switch (final_type) {
      case 0: type_str = "unknown"; break;
      case 2: type_str = "car"; break;
      case 6: type_str = "person"; break;
      case 8: type_str = "stone"; break;
    }
    // 动静标签: static 对应静态目标, dynamic 对应动态目标
    const char *motion_label = trk.is_static ? "static" : "dynamic";
    char buf[96];
    std::snprintf(buf, sizeof(buf), "t%d [%s] %s v=%.1f", trk.id, motion_label, type_str, trk.v);
    text.text = buf;
    markers.markers.push_back(text);

    if (std::hypot(vx_body, vy_body) > 0.3) {
      visualization_msgs::Marker arrow;
      arrow.header = out_body.header;
      arrow.ns = "global_track_vel";
      arrow.id = trk.id;
      arrow.type = visualization_msgs::Marker::ARROW;
      arrow.action = visualization_msgs::Marker::ADD;
      arrow.pose.orientation.w = 1.0;
      arrow.scale.x = 0.12; arrow.scale.y = 0.25; arrow.scale.z = 0.35;
      arrow.color.r = 1.0f; arrow.color.g = 0.85f; arrow.color.b = 0.1f;
      arrow.color.a = 1.0f;
      arrow.lifetime = ros::Duration(0.3);
      geometry_msgs::Point p0, p1;
      p0.x = out_x; p0.y = out_y; p0.z = 0.5;
      p1.x = out_x + vx_body; p1.y = out_y + vy_body; p1.z = 0.5;
      arrow.points.push_back(p0);
      arrow.points.push_back(p1);
      markers.markers.push_back(arrow);
    }
  }

  // 原始输入量测的多边形轮廓 (未平滑, 橙色)
  if (do_raw_markers) {
    for (size_t i = 0; i < raw->objects.size(); ++i) {
      const auto &fp = raw->objects[i].shape.footprint;
      if (fp.points.size() < 3) continue;
      visualization_msgs::Marker poly;
      poly.header = out_body.header;
      poly.ns = "input_footprint";
      poly.id = static_cast<int>(i);
      poly.type = visualization_msgs::Marker::LINE_STRIP;
      poly.action = visualization_msgs::Marker::ADD;
      poly.pose.orientation.w = 1.0;
      poly.scale.x = 0.06;
      poly.lifetime = ros::Duration(0.3);
      poly.color.r = 1.0f; poly.color.g = 0.55f; poly.color.b = 0.0f;
      poly.color.a = 1.0f;
      for (const auto &pt : fp.points) {
        geometry_msgs::Point p;
        p.x = pt.x; p.y = pt.y; p.z = 0.05;
        poly.points.push_back(p);
      }
      poly.points.push_back(poly.points.front());
      markers.markers.push_back(poly);
    }
  }

  g_pub.publish(out_body);
  if (publish_map) g_pub_map.publish(out_map);
  if (do_markers || do_raw_markers) g_marker_pub.publish(markers);
  // 清理已消亡航迹的缓存,防止内存泄漏
  {
    std::vector<int> active_ids;
    active_ids.reserve(tracks.size());
    for (const auto &trk : tracks) active_ids.push_back(trk.id);
    pruneStaleFootprintCache(active_ids);
  }
  ROS_INFO_THROTTLE(1.0,
                    "[global_track] meas=%zu tracks=%zu confirmed=%zu "
                    "body_frame=%s gps=%s map_pub=%s",
                    boxes.size(), g_tracker.trackCount(), tracks.size(),
                    out_body.header.frame_id.c_str(),
                    b2m.valid ? "ok" : "off",
                    publish_map ? "on" : "off");
}

// GPS 回调:只更新当前值, prev 由主回调使用
void gpsCallback(const gpscom::GpscomConstPtr &msg) {
  // 与 perception_main_car.cpp 一致:位置用 e/n/Altitude,姿态用 Heading/Pitch/Roll
  g_gps.e = msg->e;
  g_gps.n = msg->n;
  g_gps.alt = msg->Altitude;
  g_gps.yaw = msg->Heading * M_PI / 180.0;
  g_gps.pitch = msg->Pitch * M_PI / 180.0;
  g_gps.roll = msg->Roll * M_PI / 180.0;
  g_gps.vel = msg->vel;
  g_gps.acc_z = msg->acc_z;
  g_gps.valid = true;
}

// 车辆系障碍物回调:量测在 base_link 系,tracker 用 ego 增量补偿
void vehicleObjectsCallback(const object_msgs::DynamicObjectArray::ConstPtr &msg) {
  // ego 增量: 用上一帧 gps 算到当前帧 gps
  // 但要注意: prev 是"上一次更新 tracker 时的 pose",不是上一次收到 GPS 消息
  // 这里简化为: 当前缓存 gps → 算 ego → 推给 tracker → 再把当前 gps 存到 prev
  EgoDelta ego = computeEgoDelta();

  std::vector<cluster_track::Box> boxes;
  std::vector<int> types;
  toMeasurements(*msg, &boxes, &types);

  const double stamp = msg->header.stamp.isZero()
                           ? ros::Time::now().toSec()
                           : msg->header.stamp.toSec();
  g_last_input_stamp = stamp;
  g_last_input_wall = ros::WallTime::now();
  g_has_input = true;

  // 推进 tracker (运动补偿关闭: ego_dx/dy/dyaw 恒 0)
  g_tracker.update(boxes, types, stamp * 1e6, 0.0, 0.0, 0.0);

  // 先发 TF,RViz 才能解析 Fixed Frame 并渲染 marker
  broadcastMapToBaseLink(msg->header.stamp.isZero() ? ros::Time::now()
                                                    : msg->header.stamp);

  // GPS pose (如果当前可用)
  BodyToMap b2m = getBodyToMap();

  publishTracks(msg.get(), boxes, types, msg->header, b2m);

  // 本帧处理完毕,把当前 gps 存为下一次的 prev
  if (g_gps.valid) g_gps_prev = g_gps;
}

// 看门狗:无输入时纯预测滑行,需要本帧 ego 增量来补偿
void inputWatchdogCallback(const ros::TimerEvent &) {
  if (!g_has_input) return;
  const double elapsed = (ros::WallTime::now() - g_last_input_wall).toSec();
  if (elapsed < g_input_timeout) return;

  const double stamp = g_last_input_stamp + elapsed;
  g_tracker.updateWithoutMeasurement(stamp * 1e6, 0.0, 0.0, 0.0);

  std_msgs::Header header;
  header.stamp = ros::Time().fromSec(stamp);
  broadcastMapToBaseLink(header.stamp);
  BodyToMap b2m = getBodyToMap();
  publishTracks(nullptr, std::vector<cluster_track::Box>(),
                std::vector<int>(), header, b2m);

  if (g_gps.valid) g_gps_prev = g_gps;
}

}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "global_track");
  ros::NodeHandle pnh("~");

  std::string input_topic, output_topic, marker_topic, gps_topic;
  cluster_track::GlobalTrackConfig cfg;
  pnh.param<std::string>("input_topic", input_topic,
                         std::string("/vehicle_obstacles"));
  pnh.param<std::string>("output_topic", output_topic,
                         std::string("/global_tracked_obstacles"));
  pnh.param<std::string>("marker_topic", marker_topic,
                         std::string("/global_tracked_obstacles_markers"));
  pnh.param<std::string>("gps_topic", gps_topic,
                         std::string("/gps_data"));
  pnh.param<bool>("publish_markers", g_publish_markers, g_publish_markers);
  pnh.param<int>("confirm_frames", cfg.confirm_frames, cfg.confirm_frames);
  pnh.param<int>("max_miss_frames", cfg.max_miss_frames, cfg.max_miss_frames);
  pnh.param<bool>("use_mn", cfg.use_mn, cfg.use_mn);
  pnh.param<int>("mn_m", cfg.mn_m, cfg.mn_m);
  pnh.param<int>("mn_n", cfg.mn_n, cfg.mn_n);
  pnh.param<double>("type_decay", cfg.type_decay, cfg.type_decay);
  pnh.param<bool>("use_hungarian", cfg.use_hungarian, cfg.use_hungarian);
  pnh.param<double>("input_timeout", g_input_timeout, g_input_timeout);

  // footprint 平滑参数
  pnh.param<bool>("fp_smooth_enabled", g_fp_smooth_enabled, g_fp_smooth_enabled);
  pnh.param<double>("fp_alpha",         g_fp_alpha,         g_fp_alpha);
  pnh.param<double>("fp_dp_tolerance",  g_fp_dp_tolerance,  g_fp_dp_tolerance);
  pnh.param<int>("fp_resample_n",       g_fp_resample_n,    g_fp_resample_n);
  pnh.param<double>("fp_rect_angle_tol", g_fp_rect_angle_tol, g_fp_rect_angle_tol);
  pnh.param<double>("fp_rect_side_tol",  g_fp_rect_side_tol,  g_fp_rect_side_tol);

  // 坐标系名称
  pnh.param<std::string>("map_frame",  g_map_frame,  g_map_frame);
  pnh.param<std::string>("body_frame", g_body_frame, g_body_frame);

  // 尺寸/朝向时间平滑参数
  pnh.param<bool>("shape_smooth_enabled", g_shape_smooth_enabled,
                  g_shape_smooth_enabled);
  pnh.param<double>("shape_alpha", g_shape_alpha, g_shape_alpha);

  // IMM-UKF-JPDA 核心算法参数
  {
    auto &tc = cfg.tracker_cfg;
    // JPDA 门限/概率
    pnh.param<double>("ukf_gamma", tc.gamma_g, tc.gamma_g);
    pnh.param<double>("ukf_pd", tc.p_d, tc.p_d);
    pnh.param<double>("ukf_pg", tc.p_g, tc.p_g);
    // 包围盒关联
    pnh.param<double>("bbox_distance_thres", tc.bbox_distance_thres,
                      tc.bbox_distance_thres);
    pnh.param<int>("bbox_lifetime_thres", tc.bbox_lifetime_thres,
                   tc.bbox_lifetime_thres);
    pnh.param<double>("bb_yaw_change_thres", tc.bb_yaw_change_thres,
                      tc.bb_yaw_change_thres);
    pnh.param<double>("bb_area_change_thres", tc.bb_area_change_thres,
                      tc.bb_area_change_thres);
    // UKF 过程噪声
    pnh.param<double>("ukf_std_a_cv", tc.std_a_cv, tc.std_a_cv);
    pnh.param<double>("ukf_std_a_ctrv", tc.std_a_ctrv, tc.std_a_ctrv);
    pnh.param<double>("ukf_std_a_rm", tc.std_a_rm, tc.std_a_rm);
    pnh.param<double>("ukf_std_yawdd_cv", tc.std_yawdd_cv, tc.std_yawdd_cv);
    pnh.param<double>("ukf_std_yawdd_ctrv", tc.std_yawdd_ctrv,
                      tc.std_yawdd_ctrv);
    pnh.param<double>("ukf_std_yawdd_rm", tc.std_yawdd_rm, tc.std_yawdd_rm);
    // UKF 激光量测噪声
    pnh.param<double>("ukf_std_laspx", tc.std_laspx, tc.std_laspx);
    pnh.param<double>("ukf_std_laspy", tc.std_laspy, tc.std_laspy);
    // 速度可信区间
    pnh.param<double>("vel_min", tc.vel_min, tc.vel_min);
    pnh.param<double>("vel_max", tc.vel_max, tc.vel_max);
    // 静/动分类阈值
    pnh.param<double>("static_early_dist", tc.static_early_dist,
                      tc.static_early_dist);
    pnh.param<double>("static_fast_dist", tc.static_fast_dist,
                      tc.static_fast_dist);
    pnh.param<double>("static_slow_dist", tc.static_slow_dist,
                      tc.static_slow_dist);
    pnh.param<double>("static_unlock_vel", tc.static_unlock_vel,
                      tc.static_unlock_vel);
    pnh.param<double>("static_unlock_dist", tc.static_unlock_dist,
                      tc.static_unlock_dist);
    pnh.param<double>("static_p_var", tc.static_p_var, tc.static_p_var);
    // 航迹失效保护
    pnh.param<double>("ukf_max_p_det", tc.max_p_det, tc.max_p_det);
    pnh.param<double>("ukf_max_p_vv", tc.max_p_vv, tc.max_p_vv);
    pnh.param<double>("ukf_max_s_det", tc.max_s_det, tc.max_s_det);
  }

  g_tracker.setConfig(cfg);
  g_tracker.reset();

  g_pub = pnh.advertise<object_msgs::DynamicObjectArray>(output_topic, 10);
  // 副话题: map 系跟踪结果 (仅 GPS 有效时发布)
  std::string output_map_topic;
  pnh.param<std::string>("output_map_topic", output_map_topic,
                         std::string("/global_tracked_obstacles_map"));
  g_pub_map = pnh.advertise<object_msgs::DynamicObjectArray>(output_map_topic, 10);
  if (g_publish_markers)
    g_marker_pub =
        pnh.advertise<visualization_msgs::MarkerArray>(marker_topic, 10);

  g_tf_broadcaster = new tf::TransformBroadcaster();

  ros::Subscriber obj_sub =
      pnh.subscribe<object_msgs::DynamicObjectArray>(input_topic, 10,
                                                     vehicleObjectsCallback);
  ros::Subscriber gps_sub =
      pnh.subscribe<gpscom::Gpscom>(gps_topic, 50, gpsCallback);

  ros::Timer watchdog;
  if (g_input_timeout > 0.0) {
    watchdog = pnh.createTimer(ros::Duration(0.1), inputWatchdogCallback);
  }

  ROS_INFO("[global_track] input=%s gps=%s output=%s confirm=%d max_miss=%d "
           "type_decay=%.2f assoc=%s input_timeout=%.2fs markers=%s",
           input_topic.c_str(), gps_topic.c_str(), output_topic.c_str(),
           cfg.confirm_frames, cfg.max_miss_frames, cfg.type_decay,
           cfg.use_hungarian ? "hungarian" : "pda", g_input_timeout,
           g_publish_markers ? "on" : "off");

  ros::spin();
  return 0;
}
