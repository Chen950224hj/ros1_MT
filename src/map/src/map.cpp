#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <tf/transform_broadcaster.h>
#include <visualization_msgs/Marker.h>
#include "nav_msgs/Odometry.h"
#include "std_msgs/Float32.h"
#include <geometry_msgs/PointStamped.h>
#include <chrono>
#include <fstream>
#include <vector>
#include <string>
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <sensor_msgs/PointCloud2.h>
#include <tf/transform_listener.h>
#include <gpscom/Gpscom.h>
#include <decision/msg_UI2Decision.h>
#include "common/VehicleType.h"
#include <mqtt/GPSData.h>
#include <common/Mqtt2Planning.h>
#include <cmath>
#include <boost/bind.hpp>

using namespace std;

static const char *version = "\n---------------------\nZL-DQ-KK-ZT160HEV-OOO-map-1.3.1\n---------------------\n\n";

class MapUpdater
{
public:
    MapUpdater(ros::NodeHandle &nh)
    {
        path_pub = nh.advertise<nav_msgs::Path>("/planTrack", 1, true);
        path_pub_2 = nh.advertise<nav_msgs::Path>("/planTrack_2", 1, true);
        path_pub_4 = nh.advertise<nav_msgs::Path>("/planTrack_4", 1, true);
        path_pub_1 = nh.advertise<nav_msgs::Path>("/planTrack_1", 1, true);
        path_pub_3 = nh.advertise<nav_msgs::Path>("/planTrack_3", 1, true);
        path_pub_5 = nh.advertise<nav_msgs::Path>("/planTrack_5", 1, true);

        readConfig("src/map/config/path_config.txt");
    }

    void PubPath()
    {
        path.header.frame_id = "map";
        path_pub.publish(path);
        path_1.header.frame_id = "map";
        path_pub_1.publish(path_1);
        path_2.header.frame_id = "map";
        path_pub_2.publish(path_2);
        path_3.header.frame_id = "map";
        path_pub_3.publish(path_3);
        path_4.header.frame_id = "map";
        path_pub_4.publish(path_4);
        path_5.header.frame_id = "map";
        path_pub_5.publish(path_5);
    }

    void readPath(nav_msgs::Path &path, const vector<string> &filepaths)
    {
        geometry_msgs::PoseStamped pose;
        pose.header.frame_id = "map";
        pose.pose.position.z = 2;

        for (const string &filepath : filepaths)
        {
            ifstream file(filepath);
            string line;

            if (!file.is_open())
            {
                ROS_ERROR("Unable to open file: %s", filepath.c_str());
                continue;
            }

            while (getline(file, line))
            {
                vector<string> v;
                string::size_type pos1 = 0, pos2;
                while ((pos2 = line.find(",", pos1)) != string::npos)
                {
                    v.push_back(line.substr(pos1, pos2 - pos1));
                    pos1 = pos2 + 1;
                }
                if (pos1 != line.length())
                {
                    v.push_back(line.substr(pos1));
                }
                if (v.size() >= 2)
                {
                    pose.pose.position.x = atof(v[0].c_str());
                    pose.pose.position.y = atof(v[1].c_str());
                    path.poses.push_back(pose);
                }
            }
            file.close();
        }
    }

    void readConfig(const string &config_path)
    {
        ifstream config_file(config_path);
        string line;
        vector<string> filepaths;

        if (!config_file.is_open())
        {
            ROS_ERROR("Unable to open config file: %s", config_path.c_str());
            return;
        }

        while (getline(config_file, line))
        {
            size_t delimiter_pos = line.find(":");
            if (delimiter_pos != string::npos)
            {
                string key = line.substr(0, delimiter_pos);
                string value = line.substr(delimiter_pos + 1);
                // 去除可能的空格
                key.erase(remove(key.begin(), key.end(), ' '), key.end());
                value.erase(remove(value.begin(), value.end(), ' '), value.end());

                if (key == "path")
                {
                    // 分割value为多个文件路径
                    string::size_type start = 0, end;
                    while ((end = value.find(";", start)) != string::npos)
                    {
                        filepaths.push_back(value.substr(start, end - start));
                        start = end + 1;
                    }
                    if (start < value.length())
                    {
                        filepaths.push_back(value.substr(start));
                    }
                    readPath(path, filepaths);
                    filepaths.clear();
                }
                else if (key == "path_1")
                {
                    // 分割value为多个文件路径
                    string::size_type start = 0, end;
                    while ((end = value.find(";", start)) != string::npos)
                    {
                        filepaths.push_back(value.substr(start, end - start));
                        start = end + 1;
                    }
                    if (start < value.length())
                    {
                        filepaths.push_back(value.substr(start));
                    }
                    readPath(path_1, filepaths);
                    filepaths.clear();
                }
                else if (key == "path_2")
                {
                    // 分割value为多个文件路径
                    string::size_type start = 0, end;
                    while ((end = value.find(";", start)) != string::npos)
                    {
                        filepaths.push_back(value.substr(start, end - start));
                        start = end + 1;
                    }
                    if (start < value.length())
                    {
                        filepaths.push_back(value.substr(start));
                    }
                    readPath(path_2, filepaths);
                    filepaths.clear();
                }
                else if (key == "path_3")
                {
                    // 分割value为多个文件路径
                    string::size_type start = 0, end;
                    while ((end = value.find(";", start)) != string::npos)
                    {
                        filepaths.push_back(value.substr(start, end - start));
                        start = end + 1;
                    }
                    if (start < value.length())
                    {
                        filepaths.push_back(value.substr(start));
                    }
                    readPath(path_3, filepaths);
                    filepaths.clear();
                }
                else if (key == "path_4")
                {
                    // 分割value为多个文件路径
                    string::size_type start = 0, end;
                    while ((end = value.find(";", start)) != string::npos)
                    {
                        filepaths.push_back(value.substr(start, end - start));
                        start = end + 1;
                    }
                    if (start < value.length())
                    {
                        filepaths.push_back(value.substr(start));
                    }
                    readPath(path_4, filepaths);
                    filepaths.clear();
                }
                else if (key == "path_5")
                {
                    // 分割value为多个文件路径
                    string::size_type start = 0, end;
                    while ((end = value.find(";", start)) != string::npos)
                    {
                        filepaths.push_back(value.substr(start, end - start));
                        start = end + 1;
                    }
                    if (start < value.length())
                    {
                        filepaths.push_back(value.substr(start));
                    }
                    readPath(path_5, filepaths);
                    filepaths.clear();
                }
            }
        }
        config_file.close();
    }

private:
    nav_msgs::Path path;
    nav_msgs::Path path_1;
    nav_msgs::Path path_2;
    nav_msgs::Path path_3;
    nav_msgs::Path path_4;
    nav_msgs::Path path_5;

    ros::Publisher path_pub_5;
    ros::Publisher path_pub_4;
    ros::Publisher path_pub_3;
    ros::Publisher path_pub_2;
    ros::Publisher path_pub_1;
    ros::Publisher path_pub;
};

struct OdomCaculateData
{
    // motor params
    double speed_ratio = 0.000176;      // unit: m/encode
    double wheel_distance = 1.75;       // unit: m
    double encode_sampling_time = 0.04; // unit: s
    // odom result
    double position_x = 0.0; // unit: m
    double position_y = 0.0; // unit: m
    double position_z = 0.0;
    double oriention_x = 0.0;      // unit: rad
    double oriention_y = 0.0;      // unit: rad
    double oriention_z = 0.0;      // unit: rad
    double velocity_linear = 0.0;  // unit: m/s
    double velocity_angular = 0.0; // unit: rad/s
};

struct TruckInfo
{
    std::string id;
    double position_x = 0.0; // unit: m
    double position_y = 0.0; // unit: m
    double position_z = 0.0;
    double pose_r = 0.0; // unit: rad
    double pose_p = 0.0; // unit: rad
    double pose_y = 0.0; // unit: rad
    nav_msgs::Path unreach_path;
    ros::Time last_update_time; // 最后更新时间
};
class VehicleStateBroadcaster
{
public:
    explicit VehicleStateBroadcaster(ros::NodeHandle &nh) : nh_(nh)
    {
        sub_gps_ = nh.subscribe("/gps_data", 1000, &VehicleStateBroadcaster::truckGPSCallback, this);
        sub_750_ = nh.subscribe("/digger1_pos", 10, &VehicleStateBroadcaster::digger750Callback, this);
        sub_550_ = nh.subscribe("/digger2_pos", 10, &VehicleStateBroadcaster::digger550Callback, this);
        sub_mqtt_ = nh.subscribe("/planning_mqtt_info", 1000, &VehicleStateBroadcaster::TruckMqttCallback, this);

        truck_own_pub = nh.advertise<visualization_msgs::Marker>("TEXT_VIEW_FACING", 10);
        digger750_label_pub = nh.advertise<visualization_msgs::Marker>("TEXT_VIEW_FACING_4", 10);
        digger550_label_pub = nh.advertise<visualization_msgs::Marker>("TEXT_VIEW_FACING_5", 10);

        // 初始化标记
        // truck1
        truck_own_marker.header.frame_id = "truck_1/base_footprint";
        truck_own_marker.ns = "basic_shapes";
        truck_own_marker.action = visualization_msgs::Marker::ADD;
        truck_own_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
        truck_own_marker.pose.orientation.w = 1.0;
        truck_own_marker.pose.position.z = 10;
        truck_own_marker.id = 1;
        truck_own_marker.scale.x = 9;
        truck_own_marker.scale.y = 9;
        truck_own_marker.scale.z = 9;
        truck_own_marker.color.r = 0;
        truck_own_marker.color.g = 1.0f;
        truck_own_marker.color.b = 0;
        truck_own_marker.color.a = 1;
        truck_own_marker.text = "Truck-own";

        digger750_marker.header.frame_id = "digger750pro/base_footprint";
        digger750_marker.header.stamp = ros::Time::now();
        digger750_marker.ns = "basic_shapes";
        digger750_marker.action = visualization_msgs::Marker::ADD;
        digger750_marker.pose.orientation.w = 1.0;
        digger750_marker.pose.position.z = 10;
        digger750_marker.id = 3;
        digger750_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
        digger750_marker.scale.x = 6;
        digger750_marker.scale.y = 6;
        digger750_marker.scale.z = 6;
        digger750_marker.color.b = 0;
        digger750_marker.color.g = 1.0f;
        digger750_marker.color.r = 0;
        digger750_marker.color.a = 1;
        digger750_marker.text = "Excavator-750";

        digger550_marker.header.frame_id = "digger550/base_footprint";
        digger550_marker.header.stamp = ros::Time::now();
        digger550_marker.ns = "basic_shapes";
        digger550_marker.action = visualization_msgs::Marker::ADD;
        digger550_marker.pose.orientation.w = 1.0;
        digger550_marker.pose.position.z = 10;
        digger550_marker.id = 3;
        digger550_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
        digger550_marker.scale.x = 6;
        digger550_marker.scale.y = 6;
        digger550_marker.scale.z = 6;
        digger550_marker.color.b = 0;
        digger550_marker.color.g = 1.0f;
        digger550_marker.color.r = 0;
        digger550_marker.color.a = 1;
        digger550_marker.text = "Excavator-550";
    }

    std::string getTruckFrameId(const std::string &truck_id)
    {
        std::string number_str;
        for (char c : truck_id)
            if (std::isdigit(c))
                number_str += c;
        if (!number_str.empty())
        {
            int n = std::stoi(number_str);
            if (n >= 1 && n <= 20)
                return "truck_" + std::to_string(n) + "/base_footprint";
        }
        // return "truck_1/base_footprint"; // fallback
    }

    // ============ 回调函数 ============
    void digger750Callback(const mqtt::GPSData &msg)
    {
        digger750_data.position_x = msg.position[0];
        digger750_data.position_y = msg.position[1];
        digger750_data.position_z = 1;
        digger750_data.oriention_z = msg.position[3] * M_PI / 180.0;
    }

    void digger550Callback(const mqtt::GPSData &msg)
    {
        digger550_data.position_x = msg.position[0];
        digger550_data.position_y = msg.position[1];
        digger550_data.position_z = 1;
        digger550_data.oriention_z = msg.position[3] * M_PI / 180.0;
    }

    void truckGPSCallback(const gpscom::Gpscom &Gps_data)
    {
        truck_own_position_x = Gps_data.e;
        truck_own_position_y = Gps_data.n;
        truck_own_position_z = 1;
        truck_own_pose_y = Gps_data.Heading * M_PI / 180.0;
    }

    void TruckMqttCallback(const common::Mqtt2Planning &msgs)
    {
        mqtt_data = msgs;
        vehicle_num = mqtt_data.sub_vehicle.size();
        ROS_INFO("Received MQTT data: %zu vehicles", vehicle_num);

        truck_infos.clear();
        ros::Time current_time = ros::Time::now();

        for (size_t i = 0; i < vehicle_num; ++i)
        {
            TruckInfo info;
            info.id = mqtt_data.sub_vehicle[i].frame_id;
            info.position_x = mqtt_data.sub_vehicle[i].vehicle_pose.position_x;
            info.position_y = mqtt_data.sub_vehicle[i].vehicle_pose.position_y;
            info.position_z = 1;
            info.pose_r = 0;
            info.pose_p = 0;
            info.pose_y = mqtt_data.sub_vehicle[i].vehicle_pose.heading * M_PI / 180.0;
            info.last_update_time = current_time;
            std::cout << "dian数量：" << mqtt_data.sub_vehicle[i].unreached_trajectory.size() << std::endl;

            if (!mqtt_data.sub_vehicle[i].unreached_trajectory.empty())
            {
                info.unreach_path.header.frame_id = "map";
                info.unreach_path.header.stamp = current_time;
                for (const auto &pose : mqtt_data.sub_vehicle[i].unreached_trajectory)
                {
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
            truck_infos.push_back(info);
        }
    }

        void publishTF(const std::string &parent, const std::string &child,
                   double x, double y, double z, double roll, double pitch, double yaw)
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
        try
        {
            br.sendTransform(t);
        }
        catch (const std::exception &e)
        {
            ROS_ERROR("Failed to send transform for %s: %s", child.c_str(), e.what());
        }
    }

    void run()
    {
        ros::Rate loop_rate(20.0);
        while (ros::ok())
        {
            ros::spinOnce();
            ros::Time current_time = ros::Time::now();

            // odom_quat_own = tf::createQuaternionMsgFromRollPitchYaw(truck_own_pose_r, truck_own_pose_p, truck_own_pose_y);
            // odom_quat750 = tf::createQuaternionMsgFromRollPitchYaw(0, 0, digger750_data.oriention_z);
            // odom_quat550 = tf::createQuaternionMsgFromRollPitchYaw(0, 0, digger550_data.oriention_z);
            // ROS_INFO("odom_quat_own: %d ", odom_quat_own);
            // odom_trans_own.header.stamp = current_time;
            // odom_trans_own.header.frame_id = "map";
            // odom_trans_own.child_frame_id = "truck_1/base_footprint";
            // odom_trans_own.transform.translation.x = truck_own_position_x;
            // odom_trans_own.transform.translation.y = truck_own_position_y;
            // odom_trans_own.transform.translation.z = 0.0;
            // odom_trans_own.transform.rotation = odom_quat_own;
            // odom_broadcaster_own.sendTransform(odom_trans_own);

            // odom_trans750.header.stamp = current_time;
            // odom_trans750.header.frame_id = "map";
            // odom_trans750.child_frame_id = "digger750pro/base_footprint";
            // odom_trans750.transform.translation.x = digger750_data.position_x;
            // odom_trans750.transform.translation.y = digger750_data.position_y;
            // odom_trans750.transform.rotation = odom_quat750;
            // odom_trans750.transform.translation.z = digger750_data.position_z;
            // odom_broadcaster750.sendTransform(odom_trans750);

            // odom_trans550.header.stamp = current_time;
            // odom_trans550.header.frame_id = "map";
            // odom_trans550.child_frame_id = "digger550/base_footprint";
            // odom_trans550.transform.translation.x = digger550_data.position_x;
            // odom_trans550.transform.translation.y = digger550_data.position_y;
            // odom_trans550.transform.rotation = odom_quat550;
            // odom_trans550.transform.translation.z = digger550_data.position_z;
            // odom_broadcaster550.sendTransform(odom_trans550);
            // // === 2. 发布主车 TF 和标签 ===
            // // publishTF("map", "truck_1/base_footprint", truck_own_position_x, truck_own_position_y, 1, 0, 0, truck_own_pose_y);
            // truck_own_marker.header.frame_id = "truck_1/base_footprint";
            // truck_own_marker.header.stamp = current_time;
            // truck_own_marker.pose.position.x = 0;
            // truck_own_marker.pose.position.y = 0;
            // truck_own_pub.publish(truck_own_marker);

            // digger750_marker.header.frame_id = "digger750pro/base_footprint";
            // digger750_marker.header.stamp = current_time;
            // digger750_marker.pose.position.x = 0;
            // digger750_marker.pose.position.y = 0;
            // digger750_marker.header.stamp = current_time;
            // digger750_label_pub.publish(digger750_marker);

            // digger550_marker.header.frame_id = "digger550/base_footprint";
            // digger550_marker.header.stamp = current_time;
            // digger550_marker.pose.position.x = 0;
            // digger550_marker.pose.position.y = 0;
            // // publishTF("map", "digger550/base_footprint", digger550_data.position_x, digger550_data.position_y, 0, 0, 0, digger550_data.oriention_z);
            // digger550_marker.header.stamp = current_time;
            // digger550_label_pub.publish(digger550_marker);
            // === 2. 发布主车 TF 和标签 ===
            publishTF("map", "truck_1/base_footprint", truck_own_position_x, truck_own_position_y, 1, 0, 0, truck_own_pose_y);

            truck_own_marker.header.stamp = current_time;
            truck_own_pub.publish(truck_own_marker);

            // === 3. 发布挖机 TF 和标签 ===
            publishTF("map", "digger750pro/base_footprint", digger750_data.position_x, digger750_data.position_y, 0, 0, 0, digger750_data.oriention_z);
            digger750_marker.header.stamp = current_time;
            digger750_label_pub.publish(digger750_marker);

            publishTF("map", "digger550/base_footprint", digger550_data.position_x, digger550_data.position_y, 0, 0, 0, digger550_data.oriention_z);
            digger550_marker.header.stamp = current_time;
            digger550_label_pub.publish(digger550_marker);
            // === 3. 发布挖机 TF 和标签 ===
            // publishTF("map", "digger750pro/base_footprint", digger750_data.position_x, digger750_data.position_y, 0, 0, 0, digger750_data.oriention_z);
            // === 4. 动态管理从车数量 ===
            if (vehicle_num != last_vehicle_num)
            {
                ROS_INFO("Updating vehicle count: %zu -> %zu", last_vehicle_num, vehicle_num);
                truck_broadcasters.resize(vehicle_num);
                // 扩展 truck_label_pubs
                if (truck_label_pubs.size() < vehicle_num)
                {
                    for (size_t i = truck_label_pubs.size(); i < vehicle_num; ++i)
                    {
                        std::string topic_name = "TEXT_VIEW_FACING_" + std::to_string(i + 1);
                        truck_label_pubs.push_back(nh_.advertise<visualization_msgs::Marker>(topic_name, 10));
                    }
                }

                // 扩展 path_pubs
                if (path_pubs.size() < vehicle_num)
                {
                    for (size_t i = path_pubs.size(); i < vehicle_num; ++i)
                    {
                        std::string topic_name = "other_path_" + std::to_string(i + 1);
                        path_pubs.push_back(nh_.advertise<nav_msgs::Path>(topic_name, 1));
                    }
                }
                last_vehicle_num = vehicle_num;
            }

            // === 5. 发布从车 TF、标签、路径 ===
            for (size_t i = 0; i < vehicle_num; ++i)
            {
                bool valid = (current_time - truck_infos[i].last_update_time).toSec() < 3.0;
                std::string truck_id = getTruckFrameId(truck_infos[i].id);
                std::cout << "truck_id:" << truck_id << std::endl;
                // std::cout << "i:" << i << std::endl;
                std::cout << "data_is_valid:" << valid << std::endl;
                if (valid)
                {
                    publishTF("map", truck_id,
                              truck_infos[i].position_x, truck_infos[i].position_y, truck_infos[i].position_z,
                              truck_infos[i].pose_r, truck_infos[i].pose_p, truck_infos[i].pose_y);
                    // truck_quat = tf::createQuaternionMsgFromRollPitchYaw(truck_infos[i].pose_r, truck_infos[i].pose_p, truck_infos[i].pose_y);
                    // // 设置TF变换
                    // geometry_msgs::TransformStamped truck_trans;
                    // truck_trans.header.stamp = current_time;
                    // truck_trans.header.frame_id = "map";
                    // truck_trans.child_frame_id = truck_id;
                    // truck_trans.transform.translation.x = truck_infos[i].position_x;
                    // truck_trans.transform.translation.y = truck_infos[i].position_y;
                    // truck_trans.transform.translation.z = truck_infos[i].position_z;
                    // truck_trans.transform.rotation = truck_quat;

                    // try {
                    //     truck_broadcasters[i].sendTransform(truck_trans);
                    // } catch (const std::exception& e) {
                    //     ROS_ERROR("Failed to send transform for %s: %s", truck_id.c_str(), e.what());
                    // }

                    visualization_msgs::Marker truck_other_markers;
                    truck_other_markers.header.frame_id = truck_id;
                    truck_other_markers.header.stamp = current_time;
                    truck_other_markers.ns = "basic_shapes";
                    truck_other_markers.id = i;
                    truck_other_markers.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
                    truck_other_markers.action = visualization_msgs::Marker::ADD;
                    truck_other_markers.pose.position.z = 10;
                    truck_other_markers.pose.orientation.w = 1.0;
                    truck_other_markers.scale.x = 3;
                    truck_other_markers.scale.y = 3;
                    truck_other_markers.scale.z = 3;
                    truck_other_markers.color.g = 1.0f;
                    truck_other_markers.color.a = 1;
                    truck_other_markers.text = truck_infos[i].id;
                    truck_label_pubs[i].publish(truck_other_markers);
                    std::cout << "truck_other_markers.text:" << truck_other_markers.text << std::endl;

                    if (!truck_infos[i].unreach_path.poses.empty())
                    {
                        truck_infos[i].unreach_path.header.stamp = current_time;
                        path_pubs[i].publish(truck_infos[i].unreach_path);
                    }
                }
                else
                {
                    // 隐藏无效车辆
                    publishTF("map", truck_id, -1000, -1000, -1000, 0, 0, 0);
                    visualization_msgs::Marker del;
                    del.action = visualization_msgs::Marker::DELETE;
                    del.id = i;
                    truck_label_pubs[i].publish(del);
                    nav_msgs::Path empty;
                    empty.header.frame_id = "map";
                    empty.header.stamp = current_time;
                    path_pubs[i].publish(empty);
                    // geometry_msgs::TransformStamped hidden_trans;
                    // hidden_trans.header.stamp = current_time;
                    // hidden_trans.header.frame_id = "map";
                    // hidden_trans.child_frame_id = truck_id;
                    // hidden_trans.transform.translation.x = -1000.0;  // 远离视野的位置
                    // hidden_trans.transform.translation.y = -1000.0;
                    // hidden_trans.transform.translation.z = -1000.0;
                    // hidden_trans.transform.rotation.w = 1.0;  // 单位四元数

                    // if (i < truck_broadcasters.size()) {
                    //     truck_broadcasters[i].sendTransform(hidden_trans);
                    // }
                    //     // 数据无效，发布删除标记
                    // visualization_msgs::Marker delete_marker;
                    // delete_marker.header.frame_id = "map";
                    // delete_marker.header.stamp = current_time;
                    // delete_marker.ns = "basic_shapes";
                    // delete_marker.id = i;
                    // delete_marker.action = visualization_msgs::Marker::DELETE;

                    // nav_msgs::Path empty_path;
                    // empty_path.header.frame_id = "map";
                    // empty_path.header.stamp = current_time;
                    // truck_label_pubs[i].publish(delete_marker);
                    // path_pubs[i].publish(empty_path);
                }
            }
            loop_rate.sleep();
        }
    }

private:
    ros::NodeHandle &nh_;
    ros::Subscriber sub_gps_, sub_750_, sub_550_, sub_mqtt_;

    // 发布器
    ros::Publisher truck_own_pub, digger750_label_pub, digger550_label_pub;
    std::vector<ros::Publisher> truck_label_pubs;
    std::vector<ros::Publisher> path_pubs;

    // 标记
    visualization_msgs::Marker truck_own_marker, digger750_marker, digger550_marker;

    // 车辆数量
    size_t vehicle_num = 0;
    size_t last_vehicle_num = 0;

    // 全局变量
    common::Mqtt2Planning mqtt_data;

    OdomCaculateData digger750_data, digger550_data;
    std::vector<TruckInfo> truck_infos;
    // 自车状态
    double truck_own_position_x = 0, truck_own_position_y = 0, truck_own_position_z = 0;
    double truck_own_pose_r = 0, truck_own_pose_p = 0, truck_own_pose_y = 0;

    geometry_msgs::TransformStamped odom_trans750;
    geometry_msgs::TransformStamped odom_trans550;
    geometry_msgs::TransformStamped odom_trans_own;
    geometry_msgs::TransformStamped truck_trans;

    geometry_msgs::Quaternion odom_quat_own;
    geometry_msgs::Quaternion odom_quat750;
    geometry_msgs::Quaternion odom_quat550;
    geometry_msgs::Quaternion truck_quat;
    // tf::TransformBroadcaster odom_broadcaster_own, odom_broadcaster750,odom_broadcaster550;
    std::vector<tf::TransformBroadcaster> truck_broadcasters;
};

class WaypointLogger
{
public:
    WaypointLogger(ros::NodeHandle &nh);

    void cmdCallback(const decision::msg_UI2DecisionConstPtr &msg);
    void gpsCallback(const gpscom::GpscomConstPtr &msg);

private:
    void saveToFile();

    ros::NodeHandle nh_; // <<< 必须添加这个成员！

    bool is_logging_;
    double min_distance_;
    std::string output_dir_;
    std::string current_file_path_;

    std::vector<std::vector<double>> waypoints_;
    double last_x_, last_y_;

    ros::Subscriber truck_gps_sub;
    ros::Subscriber collect_traj_cmd;
};
WaypointLogger::WaypointLogger(ros::NodeHandle &nh)
    : nh_("~"), is_logging_(false), last_x_(0), last_y_(0)
{
    ROS_INFO("WaypointLogger constructor called");

    // 获取参数
    nh_.param("min_distance", min_distance_, 0.3);
    std::string save_dir = "traj_files/";
    nh_.param("output_directory", output_dir_, save_dir);

    // 创建目录
    system(("mkdir -p " + output_dir_).c_str());

    // 订阅话题
    collect_traj_cmd = nh_.subscribe("/msg_UI2decision", 10, &WaypointLogger::cmdCallback, this);
    truck_gps_sub = nh_.subscribe("/gps_data", 1000, &WaypointLogger::gpsCallback, this);

    ROS_INFO("Waypoint logger started. Using gpscom (n,e,Heading). Waiting for command...");
}
void WaypointLogger::cmdCallback(const decision::msg_UI2DecisionConstPtr &msg)
{
    std::string filename = msg->collect_traj_name;
    if (msg->collect_traj_cmd)
    {

        // if (filename.empty()) {
        //     ROS_WARN("collect_traj_name is empty! Using default name.");
        //     filename = "default_route";
        // }
        // if (filename.substr(filename.size() - 4) != ".txt") {
        //     filename += ".txt";
        // }
        filename += ".txt";
        current_file_path_ = output_dir_ + filename;

        if (!is_logging_)
        {
            is_logging_ = true;
            waypoints_.clear();
            last_x_ = last_y_ = 0;
            ROS_INFO(" Start collecting to: %s", current_file_path_.c_str());
        }
    }
    else
    {
        if (is_logging_)
        {
            is_logging_ = false;
            saveToFile();
            ROS_INFO(" Logging stopped.");
        }
    }
    std::cout << "is_logging_: " << is_logging_ << std::endl;
}

void WaypointLogger::gpsCallback(const gpscom::GpscomConstPtr &msg)
{
    // std::cout << "is_logging_: " << is_logging_ << std::endl;
    if (!is_logging_)
        return;

    double x = msg->e; // 东向 -> x
    double y = msg->n; // 北向 -> y
    double heading_deg = msg->Heading;
    double heading_rad = heading_deg * M_PI / 180.0; // 度 → 弧度
    // std::cout << "heading_rad: " << heading_rad << std::endl;
    // waypoints_.push_back({x, y, heading_rad});
    // 第一个点无条件记录
    if (last_x_ == 0 && last_y_ == 0 && waypoints_.empty())
    {
        last_x_ = x;
        last_y_ = y;
        waypoints_.push_back({x, y, heading_rad});
        // ROS_INFO("Intialized at: (x=%.3f, y=%.3f)", x, y);
        return;
    }

    // 计算与上一点的距离
    double dist = sqrt(pow(x - last_x_, 2) + pow(y - last_y_, 2));

    if (dist >= min_distance_)
    {
        waypoints_.push_back({x, y, heading_rad});
        // ROS_INFO("WP Added: (%.3f, %.3f), head=%.3f rad, dist=%.2f m", x, y, heading_rad, dist);
        last_x_ = x;
        last_y_ = y;
    }
    std::cout << "waypoints_.size(): " << waypoints_.size() << std::endl;
}

void WaypointLogger::saveToFile()
{
    if (waypoints_.empty())
    {
        ROS_WARN("No waypoints to save.");
        return;
    }

    std::ofstream file(current_file_path_);
    if (!file.is_open())
    {
        ROS_ERROR("Failed to open file: %s", current_file_path_.c_str());
        return;
    }

    for (const auto &wp : waypoints_)
    {
        file << std::fixed << std::setprecision(6)
             << wp[0] << ", "
             << wp[1] << ", "
             << wp[2] << ", "
             << "0, 0\n";
    }
    file.close();

    ROS_INFO("Saved %zu waypoints to: %s", waypoints_.size(), current_file_path_.c_str());
}

int main(int argc, char **argv)
{
    printf("%s", version);
    ros::init(argc, argv, "bring_updater");
    ros::NodeHandle nh;
    MapUpdater mapupdater(nh);
    mapupdater.PubPath();
    WaypointLogger logger(nh);
    VehicleStateBroadcaster updater(nh);
    updater.run();

    // mapupdater.readConfig("src/map/config/path_config.txt");

    ros::AsyncSpinner spinner(3); // 使用 2 个线程
    spinner.start();
    ros::waitForShutdown(); // 替代 ros::spin()

    return 0;
}
