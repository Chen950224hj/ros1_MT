#ifndef MAP_VEHICLE_STATE_BROADCASTER_H
#define MAP_VEHICLE_STATE_BROADCASTER_H

/**
 * @file vehicle_state_broadcaster.h
 * @brief 本车 / 挖机 / 从车 TF 与 RViz 文字标签广播。
 *
 * 订阅：
 *   /gps_data              本车 GPS（e,n,Heading）
 *   /digger1_pos           750 挖机
 *   /digger2_pos           550 挖机
 *   /planning_mqtt_info    从车位姿与未走完轨迹
 *
 * 发布 TF：
 *   map -> truck_N/base_footprint   （N 来自车辆 ID；本车按 equipmentID.ini 的 client 解析）
 *   map -> digger750pro / digger550
 *
 * 发布 Marker：
 *   TEXT_VIEW_FACING       本车文字标签
 *   TEXT_VIEW_FACING_1..3  从车标签（与 ini 的 truck_1/2/3 槽位对应）
 *   TEXT_VIEW_FACING_4/5   挖机标签
 *
 * 从车路径：
 *   other_path_1..3        与 ini 的 truck_1/2/3 槽位固定绑定（与现有 mqtt/gui 对齐）
 *
 * 多车闪跳修复要点：
 *   1) 本车 TF 用自身 truck_N（GUI 相机跟同一 frame）
 *   2) MQTT 中的本车条目丢弃，只信 /gps_data
 *   3) 从车按 ini 槽位发布；离线不发 (-1000) TF
 */

#include <map>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <tf/transform_broadcaster.h>
#include <visualization_msgs/Marker.h>
#include <nav_msgs/Path.h>
#include <gpscom/Gpscom.h>
#include <mqtt/GPSData.h>
#include <common/Mqtt2Planning.h>

#include "types.h"

namespace map_pkg {

/**
 * 车辆状态广播器。
 * run() 为 20 Hz 阻塞循环，内部 spinOnce() 同时驱动本节点其他模块的回调
 * （如 WaypointLogger）。
 */
class VehicleStateBroadcaster {
public:
    explicit VehicleStateBroadcaster(ros::NodeHandle& nh);

    /** 阻塞主循环：20 Hz 发布 TF / 标签 / 从车路径 */
    void run();

    /** 本车 TF 子坐标系，例如 truck_2/base_footprint */
    const std::string& ownFrameId() const { return own_frame_id_; }

    /** 本车业务 ID，例如 miningtruck-02（来自 ini client） */
    const std::string& ownVehicleId() const { return own_vehicle_id_; }

private:
    // ============ 身份 / ID 解析 ============

    /**
     * 从车辆 ID 解析 1..20 的编号；失败返回 0。
     * 优先取最后一个 '-' 后的数字，例如 miningtruck-02 → 2
     */
    static int parseTruckIndex(const std::string& truck_id);

    /** 生成 truck_N/base_footprint；失败回退 own_frame_id_ 或 truck_1 */
    std::string makeTruckFrameId(int truck_index) const;

    /** 去掉 mqtt_ 前缀并转小写，便于 ID 比较 */
    static std::string normalizeVehicleId(const std::string& id);

    /** 是否为本车（过滤 MQTT 回灌，避免与 GPS 抢 TF） */
    bool isOwnVehicle(const std::string& vehicle_id) const;

    /**
     * 从车 GUI 槽位下标（0..2 → other_path_1..3）。
     * 按 equipmentID.ini 的 truck_1/2/3 匹配；找不到返回 -1。
     */
    int peerSlotIndex(const std::string& vehicle_id) const;

    /**
     * 只读 mqtt 同款配置（不用 ROS 参数）：
     *   src/mqtt/config/equipmentID.ini
     *     client     → 本车
     *     truck_1/2/3 → 从车槽位（与现有 mqtt/gui 三路从车一致）
     */
    void loadVehicleIdentity();

    // ============ 回调函数 ============

    void digger750Callback(const mqtt::GPSData& msg);
    void digger550Callback(const mqtt::GPSData& msg);
    void truckGPSCallback(const gpscom::Gpscom& gps_data);
    void truckMqttCallback(const common::Mqtt2Planning& msgs);

    // ============ 发布辅助 ============

    void publishTF(const std::string& parent, const std::string& child,
                   double x, double y, double z,
                   double roll, double pitch, double yaw);

    /** 创建从车槽位 1..3 的标签 / 路径发布器 */
    void ensurePeerPublishers();

    /** 按固定槽位发布从车；超时 3s 则清标签/路径（不发隐藏 TF） */
    void publishPeerVehicles(const ros::Time& current_time);

    // ============ ROS ============

    ros::NodeHandle& nh_;
    ros::Subscriber sub_gps_;    ///< /gps_data
    ros::Subscriber sub_750_;    ///< /digger1_pos
    ros::Subscriber sub_550_;    ///< /digger2_pos
    ros::Subscriber sub_mqtt_;   ///< /planning_mqtt_info

    ros::Publisher truck_own_pub_;       ///< TEXT_VIEW_FACING
    ros::Publisher digger750_label_pub_; ///< TEXT_VIEW_FACING_4
    ros::Publisher digger550_label_pub_; ///< TEXT_VIEW_FACING_5
    std::vector<ros::Publisher> truck_label_pubs_;  ///< TEXT_VIEW_FACING_1..3
    std::vector<ros::Publisher> path_pubs_;         ///< other_path_1..3

    visualization_msgs::Marker truck_own_marker_;
    visualization_msgs::Marker digger750_marker_;
    visualization_msgs::Marker digger550_marker_;

    std::string own_vehicle_id_;
    std::string own_frame_id_;
    int own_truck_index_ = 1;

    /** peer_vehicle_ids_[0..] ← ini truck_1/2/3 */
    std::vector<std::string> peer_vehicle_ids_;

    std::vector<TruckInfo> truck_infos_;
    std::map<std::string, TruckInfo> truck_info_by_id_;

    OdomCalculateData digger750_data_;
    OdomCalculateData digger550_data_;

    double truck_own_position_x_ = 0;
    double truck_own_position_y_ = 0;
    double truck_own_position_z_ = 0;
    double truck_own_pose_y_ = 0;  ///< rad
};

}  // namespace map_pkg

#endif  // MAP_VEHICLE_STATE_BROADCASTER_H
