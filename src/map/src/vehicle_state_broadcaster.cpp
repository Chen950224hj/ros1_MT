/**
 * @file vehicle_state_broadcaster.cpp
 * @brief 本车 / 挖机 / 从车 TF 与 RViz 标签广播实现。
 *
 * 多车闪跳修复（与现有 mqtt/gui 三路从车对齐）：
 * 1) 本车 TF 使用自身编号 truck_N（GUI 相机按同一 ini client 跟随本车）
 * 2) /planning_mqtt_info 中的本车条目丢弃，避免与 /gps_data 抢 TF
 * 3) 从车路径/标签按 equipmentID.ini 的 truck_1/2/3 槽位绑定
 * 4) 从车离线只清标签/路径，不发 (-1000) TF
 *
 * 主循环：20 Hz。
 */

#include "vehicle_state_broadcaster.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <stdexcept>

#include <geometry_msgs/PoseStamped.h>
#include <tf/transform_datatypes.h>

namespace map_pkg {
namespace {

visualization_msgs::Marker makeTextMarker(const std::string& frame_id,
                                          int id,
                                          const std::string& text,
                                          double scale)
{
    visualization_msgs::Marker marker;
    marker.header.frame_id = frame_id;
    marker.ns = "basic_shapes";
    marker.action = visualization_msgs::Marker::ADD;
    marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    marker.pose.orientation.w = 1.0;
    marker.pose.position.z = 10.0;
    marker.id = id;
    marker.scale.x = scale;
    marker.scale.y = scale;
    marker.scale.z = scale;
    marker.color.r = 0.0f;
    marker.color.g = 1.0f;
    marker.color.b = 0.0f;
    marker.color.a = 1.0f;
    marker.text = text;
    return marker;
}

std::string trimCopy(const std::string& s)
{
    size_t b = 0;
    while (b < s.size() && std::isspace(static_cast<unsigned char>(s[b]))) {
        ++b;
    }
    size_t e = s.size();
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) {
        --e;
    }
    return s.substr(b, e - b);
}

}  // namespace

// ============================================================================
VehicleStateBroadcaster::VehicleStateBroadcaster(ros::NodeHandle& nh) : nh_(nh)
{
    loadVehicleIdentity();
    ensurePeerPublishers();

    sub_gps_ = nh_.subscribe("/gps_data", 1000, &VehicleStateBroadcaster::truckGPSCallback, this);
    sub_750_ = nh_.subscribe("/digger1_pos", 10, &VehicleStateBroadcaster::digger750Callback, this);
    sub_550_ = nh_.subscribe("/digger2_pos", 10, &VehicleStateBroadcaster::digger550Callback, this);
    sub_mqtt_ = nh_.subscribe("/planning_mqtt_info", 1000,
                              &VehicleStateBroadcaster::truckMqttCallback, this);

    truck_own_pub_ = nh_.advertise<visualization_msgs::Marker>("TEXT_VIEW_FACING", 10);
    digger750_label_pub_ = nh_.advertise<visualization_msgs::Marker>("TEXT_VIEW_FACING_4", 10);
    digger550_label_pub_ = nh_.advertise<visualization_msgs::Marker>("TEXT_VIEW_FACING_5", 10);

    // 本车 frame 用自身 truck_N（例：client=miningtruck-03 → truck_3）
    truck_own_marker_ = makeTextMarker(own_frame_id_, 1, "Truck-own", 9.0);
    digger750_marker_ = makeTextMarker("digger750pro/base_footprint", 3, "Excavator-750", 6.0);
    digger550_marker_ = makeTextMarker("digger550/base_footprint", 3, "Excavator-550", 6.0);

    ROS_INFO("VehicleStateBroadcaster identity: id=%s index=%d frame=%s peers=[%s, %s, %s]",
             own_vehicle_id_.c_str(), own_truck_index_, own_frame_id_.c_str(),
             peer_vehicle_ids_.size() > 0 ? peer_vehicle_ids_[0].c_str() : "",
             peer_vehicle_ids_.size() > 1 ? peer_vehicle_ids_[1].c_str() : "",
             peer_vehicle_ids_.size() > 2 ? peer_vehicle_ids_[2].c_str() : "");
}

// ============================================================================
// 身份：只读 equipmentID.ini（与 mqtt 同源）
// ============================================================================
void VehicleStateBroadcaster::loadVehicleIdentity()
{
    const std::string ini_path = "src/mqtt/config/equipmentID.ini";

    // 与现有 mqtt/gui 对齐：固定 3 个从车槽位
    peer_vehicle_ids_.assign(3, "");
    own_vehicle_id_.clear();

    std::ifstream ini(ini_path);
    if (ini.is_open()) {
        std::string line;
        while (std::getline(ini, line)) {
            line = trimCopy(line);
            if (line.empty() || line[0] == '#' || line[0] == '[') {
                continue;
            }
            const size_t eq = line.find('=');
            if (eq == std::string::npos) {
                continue;
            }
            const std::string key = trimCopy(line.substr(0, eq));
            const std::string value = trimCopy(line.substr(eq + 1));
            if (key == "client") {
                own_vehicle_id_ = value;
            } else if (key == "truck_1") {
                peer_vehicle_ids_[0] = value;
            } else if (key == "truck_2") {
                peer_vehicle_ids_[1] = value;
            } else if (key == "truck_3") {
                peer_vehicle_ids_[2] = value;
            }
        }
    } else {
        ROS_WARN("Cannot open %s", ini_path.c_str());
    }

    if (own_vehicle_id_.empty()) {
        ROS_WARN("equipmentID.ini missing client=, fallback truck_1 frame");
        own_truck_index_ = 1;
        own_frame_id_ = makeTruckFrameId(1);
        return;
    }

    own_truck_index_ = parseTruckIndex(own_vehicle_id_);
    if (own_truck_index_ <= 0) {
        own_truck_index_ = 1;
        ROS_WARN("Failed to parse truck index from '%s', fallback to 1", own_vehicle_id_.c_str());
    }
    own_frame_id_ = makeTruckFrameId(own_truck_index_);

    // 本车若误写在 truck_K 里，该槽置空，避免自己跟自己抢 TF
    for (size_t i = 0; i < peer_vehicle_ids_.size(); ++i) {
        if (!peer_vehicle_ids_[i].empty() && isOwnVehicle(peer_vehicle_ids_[i])) {
            ROS_WARN("peer truck_%zu=%s is own vehicle, clear this slot",
                     i + 1, peer_vehicle_ids_[i].c_str());
            peer_vehicle_ids_[i].clear();
        }
    }
}

int VehicleStateBroadcaster::parseTruckIndex(const std::string& truck_id)
{
    if (truck_id.empty()) {
        return 0;
    }

    const size_t dash = truck_id.find_last_of('-');
    std::string number_str;
    if (dash != std::string::npos && dash + 1 < truck_id.size()) {
        for (size_t i = dash + 1; i < truck_id.size(); ++i) {
            const unsigned char c = static_cast<unsigned char>(truck_id[i]);
            if (std::isdigit(c)) {
                number_str.push_back(static_cast<char>(c));
            } else if (!number_str.empty()) {
                break;
            }
        }
    }
    if (number_str.empty()) {
        for (auto it = truck_id.rbegin(); it != truck_id.rend(); ++it) {
            const unsigned char c = static_cast<unsigned char>(*it);
            if (std::isdigit(c)) {
                number_str.insert(number_str.begin(), static_cast<char>(c));
            } else if (!number_str.empty()) {
                break;
            }
        }
    }
    if (number_str.empty()) {
        return 0;
    }
    try {
        const int n = std::stoi(number_str);
        if (n >= 1 && n <= 20) {
            return n;
        }
    } catch (const std::exception&) {
        return 0;
    }
    return 0;
}

std::string VehicleStateBroadcaster::makeTruckFrameId(int truck_index) const
{
    if (truck_index >= 1 && truck_index <= 20) {
        return "truck_" + std::to_string(truck_index) + "/base_footprint";
    }
    if (!own_frame_id_.empty()) {
        return own_frame_id_;
    }
    return "truck_1/base_footprint";
}

std::string VehicleStateBroadcaster::normalizeVehicleId(const std::string& id)
{
    std::string out = id;
    const std::string prefix = "mqtt_";
    if (out.compare(0, prefix.size(), prefix) == 0) {
        out = out.substr(prefix.size());
    }
    std::transform(out.begin(), out.end(), out.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return out;
}

bool VehicleStateBroadcaster::isOwnVehicle(const std::string& vehicle_id) const
{
    const std::string a = normalizeVehicleId(vehicle_id);
    const std::string b = normalizeVehicleId(own_vehicle_id_);
    if (!a.empty() && a == b) {
        return true;
    }
    const int idx = parseTruckIndex(vehicle_id);
    return idx > 0 && idx == own_truck_index_;
}

int VehicleStateBroadcaster::peerSlotIndex(const std::string& vehicle_id) const
{
    const std::string norm = normalizeVehicleId(vehicle_id);
    for (size_t i = 0; i < peer_vehicle_ids_.size(); ++i) {
        if (!peer_vehicle_ids_[i].empty() &&
            normalizeVehicleId(peer_vehicle_ids_[i]) == norm) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

// ============================================================================
// 回调
// ============================================================================
void VehicleStateBroadcaster::digger750Callback(const mqtt::GPSData& msg)
{
    digger750_data_.position_x = msg.position[0];
    digger750_data_.position_y = msg.position[1];
    digger750_data_.position_z = 1.0;
    digger750_data_.orientation_z = msg.position[3] * M_PI / 180.0;
}

void VehicleStateBroadcaster::digger550Callback(const mqtt::GPSData& msg)
{
    digger550_data_.position_x = msg.position[0];
    digger550_data_.position_y = msg.position[1];
    digger550_data_.position_z = 1.0;
    digger550_data_.orientation_z = msg.position[3] * M_PI / 180.0;
}

void VehicleStateBroadcaster::truckGPSCallback(const gpscom::Gpscom& gps_data)
{
    truck_own_position_x_ = gps_data.e;
    truck_own_position_y_ = gps_data.n;
    truck_own_position_z_ = 1.0;
    truck_own_pose_y_ = gps_data.Heading * M_PI / 180.0;
}

void VehicleStateBroadcaster::truckMqttCallback(const common::Mqtt2Planning& msgs)
{
    const ros::Time current_time = ros::Time::now();
    truck_infos_.clear();
    truck_info_by_id_.clear();

    size_t kept = 0;
    size_t skipped_own = 0;

    for (size_t i = 0; i < msgs.sub_vehicle.size(); ++i) {
        const auto& v = msgs.sub_vehicle[i];
        // 丢掉本车：只信 /gps_data
        if (isOwnVehicle(v.frame_id)) {
            ++skipped_own;
            continue;
        }

        TruckInfo info;
        info.id = v.frame_id;
        info.position_x = v.vehicle_pose.position_x;
        info.position_y = v.vehicle_pose.position_y;
        info.position_z = 1.0;
        info.pose_r = 0.0;
        info.pose_p = 0.0;
        info.pose_y = v.vehicle_pose.heading * M_PI / 180.0;
        info.last_update_time = current_time;

        if (!v.unreached_trajectory.empty()) {
            info.unreach_path.header.frame_id = "map";
            info.unreach_path.header.stamp = current_time;
            for (const auto& pose : v.unreached_trajectory) {
                geometry_msgs::PoseStamped ps;
                ps.header.frame_id = "map";
                ps.header.stamp = current_time;
                ps.pose.position.x = pose.x;
                ps.pose.position.y = pose.y;
                ps.pose.position.z = 0.0;
                ps.pose.orientation = tf::createQuaternionMsgFromYaw(pose.yaw);
                info.unreach_path.poses.push_back(ps);
            }
        }

        truck_infos_.push_back(info);
        truck_info_by_id_[normalizeVehicleId(info.id)] = info;
        ++kept;
    }

    ROS_INFO_THROTTLE(2.0, "MQTT peers: raw=%zu kept=%zu skipped_own=%zu",
                      msgs.sub_vehicle.size(), kept, skipped_own);
}

// ============================================================================
// 发布
// ============================================================================
void VehicleStateBroadcaster::publishTF(const std::string& parent,
                                        const std::string& child,
                                        double x, double y, double z,
                                        double roll, double pitch, double yaw)
{
    static tf::TransformBroadcaster br;
    geometry_msgs::TransformStamped t;
    t.header.stamp = ros::Time::now();
    t.header.frame_id = parent;
    t.child_frame_id = child;
    t.transform.translation.x = x;
    t.transform.translation.y = y;
    t.transform.translation.z = z;
    t.transform.rotation = tf::createQuaternionMsgFromRollPitchYaw(roll, pitch, yaw);
    try {
        br.sendTransform(t);
    } catch (const std::exception& e) {
        ROS_ERROR("Failed to send transform for %s: %s", child.c_str(), e.what());
    }
}

void VehicleStateBroadcaster::ensurePeerPublishers()
{
    // 扩展从车时要改truck_label_pubs_.size() < N
    while (truck_label_pubs_.size() < 3) {
        const std::string topic = "TEXT_VIEW_FACING_" + std::to_string(truck_label_pubs_.size() + 1);
        truck_label_pubs_.push_back(nh_.advertise<visualization_msgs::Marker>(topic, 10));
    }
    while (path_pubs_.size() < 3) {
        const std::string topic = "other_path_" + std::to_string(path_pubs_.size() + 1);
        path_pubs_.push_back(nh_.advertise<nav_msgs::Path>(topic, 1, true /* latched */));
    }
}

void VehicleStateBroadcaster::publishPeerVehicles(const ros::Time& current_time)
{
    for (size_t slot = 0; slot < 3; ++slot) {
        const std::string& configured_id = peer_vehicle_ids_[slot];
        if (configured_id.empty()) {
            nav_msgs::Path empty;
            empty.header.frame_id = "map";
            empty.header.stamp = current_time;
            path_pubs_[slot].publish(empty);
            continue;
        }

        const std::string norm = normalizeVehicleId(configured_id);
        auto it = truck_info_by_id_.find(norm);
        if (it == truck_info_by_id_.end()) {
            for (const auto& kv : truck_info_by_id_) {
                if (peerSlotIndex(kv.second.id) == static_cast<int>(slot)) {
                    it = truck_info_by_id_.find(kv.first);
                    break;
                }
            }
        }

        const int truck_index = parseTruckIndex(
            (it != truck_info_by_id_.end()) ? it->second.id : configured_id);
        const std::string frame_id = makeTruckFrameId(
            truck_index > 0 ? truck_index : static_cast<int>(slot + 1));

        if (truck_index > 0 && truck_index == own_truck_index_) {
            nav_msgs::Path empty;
            empty.header.frame_id = "map";
            empty.header.stamp = current_time;
            path_pubs_[slot].publish(empty);
            continue;
        }

        const bool valid = (it != truck_info_by_id_.end()) &&
                           ((current_time - it->second.last_update_time).toSec() < 3.0);

        if (valid) {
            const TruckInfo& info = it->second;

            // === 从车 TF ===
            publishTF("map", frame_id,
                      info.position_x, info.position_y, info.position_z,
                      info.pose_r, info.pose_p, info.pose_y);

            // === 从车标签 ===
            visualization_msgs::Marker truck_marker;
            truck_marker.header.frame_id = frame_id;
            truck_marker.header.stamp = current_time;
            truck_marker.ns = "basic_shapes";
            truck_marker.id = static_cast<int>(slot + 1);
            truck_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
            truck_marker.action = visualization_msgs::Marker::ADD;
            truck_marker.pose.position.z = 10.0;
            truck_marker.pose.orientation.w = 1.0;
            truck_marker.scale.x = 3.0;
            truck_marker.scale.y = 3.0;
            truck_marker.scale.z = 3.0;
            truck_marker.color.g = 1.0f;
            truck_marker.color.a = 1.0f;
            truck_marker.text = info.id;
            truck_label_pubs_[slot].publish(truck_marker);

            // === 从车路径 ===
            if (!info.unreach_path.poses.empty()) {
                nav_msgs::Path path = info.unreach_path;
                path.header.stamp = current_time;
                path.header.frame_id = "map";
                path_pubs_[slot].publish(path);
            } else {
                nav_msgs::Path empty;
                empty.header.frame_id = "map";
                empty.header.stamp = current_time;
                path_pubs_[slot].publish(empty);
            }
        } else {
            // 离线：只清标签/路径，不发 (-1000) TF（避免污染本车/镜头用的 frame）
            visualization_msgs::Marker del;
            del.header.frame_id = frame_id;
            del.header.stamp = current_time;
            del.ns = "basic_shapes";
            del.id = static_cast<int>(slot + 1);
            del.action = visualization_msgs::Marker::DELETE;
            truck_label_pubs_[slot].publish(del);

            nav_msgs::Path empty;
            empty.header.frame_id = "map";
            empty.header.stamp = current_time;
            path_pubs_[slot].publish(empty);
        }
    }
}

// ============================================================================
void VehicleStateBroadcaster::run()
{
    ros::Rate loop_rate(20.0);
    ROS_INFO("VehicleStateBroadcaster loop started (20 Hz), own_frame=%s", own_frame_id_.c_str());

    while (ros::ok()) {
        try {
            ros::spinOnce();
        } catch (const std::exception& e) {
            ROS_ERROR("VehicleStateBroadcaster spinOnce error: %s", e.what());
        }

        const ros::Time current_time = ros::Time::now();

        // === 2. 本车 TF / 标签（只用本地 GPS） ===
        publishTF("map", own_frame_id_,
                  truck_own_position_x_, truck_own_position_y_, 1.0,
                  0.0, 0.0, truck_own_pose_y_);
        truck_own_marker_.header.frame_id = own_frame_id_;
        truck_own_marker_.header.stamp = current_time;
        truck_own_pub_.publish(truck_own_marker_);

        // === 3. 挖机 ===
        publishTF("map", "digger750pro/base_footprint",
                  digger750_data_.position_x, digger750_data_.position_y, 0.0,
                  0.0, 0.0, digger750_data_.orientation_z);
        digger750_marker_.header.stamp = current_time;
        digger750_label_pub_.publish(digger750_marker_);

        publishTF("map", "digger550/base_footprint",
                  digger550_data_.position_x, digger550_data_.position_y, 0.0,
                  0.0, 0.0, digger550_data_.orientation_z);
        digger550_marker_.header.stamp = current_time;
        digger550_label_pub_.publish(digger550_marker_);

        // === 4/5. 从车（固定 3 槽） ===
        publishPeerVehicles(current_time);

        loop_rate.sleep();
    }
    ROS_INFO("VehicleStateBroadcaster loop finished");
}

}  // namespace map_pkg
