#include <ros/ros.h>
#include <http/httplib.h>
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>

#include <nlohmann/json.hpp>
#include <global_plan/grid_plan.h>
#include <mqtt/Comm.h>
//#include <mqtt/GridData.h>
//#include <mqtt/GridClear.h>
#include <model_predictive_control/tracking_control.h>
#include <obstacle_msg/mapping_status.h>
#include <mqtt/UploadData.h>

#include "mqtt/mqtt_client.h"

#include <spdlog/spdlog.h>
#include <spdlog/sinks/basic_file_sink.h>

#include <common/Mqtt2Planning.h>
#include <common/Planning2Mqtt.h>
#include <common/VehicleType.h>
#include <common/VehiclePose.h>
#include <common/TrajectoryPoint.h>
#include <common/Planning2Decision.h>
//#include <>

#include <nav_msgs/Path.h>


using json = nlohmann::json;
using namespace std;

std::shared_ptr<spdlog::logger> http_logger;

ros::Subscriber grid_plan_sub;
ros::Subscriber grid_plan_clear_sub;
//ros::Subscriber tif_upload_sub;
ros::Subscriber unreached_traj_sub;
ros::Subscriber upload_sub;
ros::Subscriber waypoints_vis_sub;

ros::Publisher http_comm_pub;
ros::Publisher unreached_traj_pub;
//ros::Publisher grid_plan_pub;
//ros::Publisher grid_clear_pub;

//httplib::Client cli("169.169.3.100", 8090);
//httplib::Client cli("10.43.27.244", 9090);//九华仿真环境
httplib::Client cli("10.43.29.3", 8090);//九华现场环境
httplib::Headers headers = {{"content-type","application/json"}};

//const string truck_id = cfgID.CLIENT_ID;
//const string truck_id = "miningtruck-03";
//const string truck_1 = "miningtruck-01";
//const string truck_2 = "miningtruck-02";
const string truck_id = "miningtruck-04";

const char* version = "\n---------------------\nZL-DQ-KK-ZT160HEV-000-http-1.0\n---------------------\n\n";
//V1.4新增上传三维重建txt文件功能
//V1.5新增下载调度地图功能
//V1.6新增log功能

int heart_beat = 0;
int temp = 0;
bool plan_detour_flag;

void TruckGridPlanCallBack(const nav_msgs::Path::ConstPtr &msg)
{
    
    
        vector<vector<double> > grid_plan_group;
        vector<double> point;

        //    cout << "Truck Grid Plan Call Back!" << endl;

        for(int i = 0; i < msg->poses.size(); i++)
        {
            point.clear();
            point.push_back(msg->poses[i].pose.position.x);
            point.push_back(msg->poses[i].pose.position.y);
            grid_plan_group.push_back(point);
        }

        json msg_;
        msg_["machineCode"] = truck_id;
        msg_["result"] = grid_plan_group;

        string msg_s = msg_.dump();
        temp += 1;
        //cout << temp << endl;
        if(auto res = cli.Post("/grid/updateGridPlanResult", headers, msg_s, "application/json"))
        {
            if(res->status == 200)
            {
                cout << res->body << endl;
                cout << "HTTP Post Grid Plan Update!" << endl;
                http_logger->info("HTTP,Post,Grid Plan Update");
            }
        }
        else
        {
            auto err = res.error();
            cout << err << endl;
            http_logger->error("HTTP,Post,Grid Plan Update Failed");

        }
}

void TruckUnreachedTrajCallBack(const common::Planning2Mqtt::ConstPtr &msg)
{
    json msg_;
    msg_["header"]["seq"] = msg->header.seq;
    //double current_time = ros::Time::now().toSec();
    //string stamp = to_string(current_time);
    //msg_["header"]["stamp"] = stamp;
    msg_["header"]["stamp"] = std::to_string(msg->header.stamp.toSec());
    msg_["header"]["frame_id"] = std::string("mqtt_miningtruck-04");
    msg_["vehicle_info"]["header"]["seq"]   = msg->vehicle_info.header.seq;
    msg_["vehicle_info"]["header"]["stamp"] = std::to_string(msg->vehicle_info.header.stamp.toSec());
    msg_["vehicle_info"]["header"]["frame_id"] = std::string("mqtt_miningtruck-04");
    msg_["vehicle_info"]["frame_id"] = std::string("mqtt_miningtruck-04");
    msg_["vehicle_info"]["vehicle_pose"]["position_x"] = msg->vehicle_info.vehicle_pose.position_x;
    msg_["vehicle_info"]["vehicle_pose"]["position_y"] = msg->vehicle_info.vehicle_pose.position_y;
    msg_["vehicle_info"]["vehicle_pose"]["heading"] = msg->vehicle_info.vehicle_pose.heading;
    msg_["vehicle_info"]["vel"] = msg->vehicle_info.vel;
    msg_["vehicle_info"]["acc"] = msg->vehicle_info.acc;
    msg_["vehicle_info"]["angle"] = msg->vehicle_info.angle;

    msg_["vehicle_info"]["unreached_trajectory"] = json::array();//先给数组留空，避免缺失key
    for (const auto& tp : msg->vehicle_info.unreached_trajectory) {
        msg_["vehicle_info"]["unreached_trajectory"].push_back({
                                                                   {"x",  tp.x},
                                                                   {"y",  tp.y},
                                                                   {"z",  tp.z},
                                                                   {"yaw", tp.yaw},
                                                                   {"kappa", tp.kappa},
                                                                   {"s", tp.s},
                                                                   {"dkappa", tp.dkappa},
                                                                   {"ddkappa", tp.ddkappa},
                                                                   {"x_derivative", tp.x_derivative},
                                                                   {"y_derivative", tp.y_derivative},
                                                                   {"speed", tp.speed},
                                                                   {"a", tp.a},
                                                                   {"relative_time", tp.relative_time},
                                                                   {"da", tp.da},
                                                                   {"angle", tp.angle},
                                                                   {"d", tp.d},
                                                                   {"type", tp.type},
                                                                   {"direction", tp.direction}
                                                               });
    }

    string msg_s = msg_.dump();

    //哪种方案进行车辆区分？

    if(auto res = cli.Post("/grid/updateUnreachedTrajectory", headers, msg_s, "application/json"))
    {
        if(res->status == 200)
        {
            cout << res->body << endl;
            cout << "HTTP Post Unreached Trajectory Update!" << endl;
            http_logger->info("HTTP,Post,Unreached Trajectory Update");
        }
    }
    else
    {
        auto err = res.error();
        cout << err << endl;
        http_logger->error("HTTP,Post,Unreached Trajectory Update Failed");

    }

}

void TruckGridClearCallBack(const common::Planning2Decision::ConstPtr &msg)
{
    plan_detour_flag = msg->plan_status.detour_flag;
    if(msg->task_status == 3)
    {
        json msg_;
        msg_["machineCode"] = truck_id;

        string msg_s = msg_.dump();
        temp += 1;
        //cout << temp << endl;

        if(auto res = cli.Post("/grid/clearGridPlanResult", headers, msg_s, "application/json"))
        {
            if(res->status == 200)
            {
                cout << res->body << endl;
                cout << "HTTP Post Grid Plan Clear!" << endl;
                http_logger->info("HTTP,Post,Grid Plan Clear");

            }
        }
        else
        {
            auto err = res.error();
            cout << err << endl;
            http_logger->error("HTTP,Post,Grid Plan Clear Failed");
        }
    }
}

void TruckPngUploadCallBack(const mqtt::UploadData::ConstPtr &msg)
{
    string file_path;
    file_path = msg->path;

    if(auto res = cli.Get(file_path))
    {
        if(res->status == 200)
        {
            std::ofstream out("../test.png", std::ios::binary);
            out << res->body;
            out.close();

            cout << "HTTP Get PNG File Download!\n" << endl;
            http_logger->info("HTTP,Get,PNG File Download");

        }
        else
        {
            auto err = res.error();
            cout << err << endl;
            http_logger->error("HTTP,Get,PNG File Download Failed");
        }
    }
}
//绕障路径显示
void TruckWaypointsVisCallBack(const nav_msgs::Path::ConstPtr &msg)
{
    if(plan_detour_flag == true ){

        vector<vector<double> > waypoints_vis_group;
        vector<double> vis_point;
        //    cout << "Truck Grid Plan Call Back!" << endl;
        for(int i = 0; i < msg->poses.size(); i++)
        {
            vis_point.clear();
            vis_point.push_back(msg->poses[i].pose.position.x);
            vis_point.push_back(msg->poses[i].pose.position.y);
            waypoints_vis_group.push_back(vis_point);
        }

        json msg_;
        msg_["machineCode"] = truck_id;
        msg_["result"] = waypoints_vis_group;

        string msg_s = msg_.dump();
        temp += 1;
        //cout << temp << endl;
        if(auto res = cli.Post("/grid/updateCrossObstacleGridPlanResult", headers, msg_s, "application/json"))
        {
            if(res->status == 200)
            {
                cout << res->body << endl;
                cout << "HTTP Post Cross Obstacle Plan Update!" << endl;
                http_logger->info("HTTP,Post,Cross Obstacle Plan Update");
            }
        }
        else
        {
            auto err = res.error();
            cout << err << endl;
            http_logger->error("HTTP,Post,Cross Obstacle Plan Update Failed");

        }
    }
    else{      //新增局部规划路径，20260811
        vector<vector<double> > waypoints_vis_group;
        vector<double> vis_point;
        //    cout << "Truck Grid Plan Call Back!" << endl;
        for(int i = 0; i < msg->poses.size(); i++)
        {
            vis_point.clear();
            vis_point.push_back(msg->poses[i].pose.position.x);
            vis_point.push_back(msg->poses[i].pose.position.y);
            waypoints_vis_group.push_back(vis_point);
        }

        json msg_;
        msg_["machineCode"] = truck_id;
        msg_["result"] = waypoints_vis_group;

        string msg_s = msg_.dump();
        temp += 1;
        //cout << temp << endl;

        if(auto res = cli.Post("/grid/localWaypointGridPlanResult", headers, msg_s, "application/json"))
        {
            if(res->status == 200)
            {
                cout << res->body << endl;
                cout << "HTTP Post Local Waypoint Grid Plan Clear!" << endl;
                http_logger->info("HTTP,Post,Local Waypoint Grid Plan Clear");

            }
        }
        else
        {
            auto err = res.error();
            cout << err << endl;
            http_logger->error("HTTP,Post,Local Waypoint Grid Plan Plan Clear Failed");
        }
    }
}



void ROSPubComm()
{
    try{
        mqtt::Comm  CommMsg;
        CommMsg.heart_beat = heart_beat;
        //CommMsg.connection = connect_success;

        http_comm_pub.publish(CommMsg);

    }
    catch(const std::invalid_argument& e){
        ROS_INFO("ROS PUBLISH Comm Msg ERROR...\n");
        //cout<<"ROS PUBLISH ERROR..."<<e.what()<<endl;
    }
}

void loop()
{
    while(ros::ok())
    {
        heart_beat += 1;
        ROSPubComm();
        usleep(100000);
    }
}

void ROSPubUnreachedTraj()
{
    if(auto res = cli.Get("/grid/updateUnreachedTrajectory", headers))
    {
        if(res->status == 200)
        {
            http_logger->info("HTTP,Get,Unreached Trajectory Update");

            json msg_j = json::parse(res->body);
            try{
                // 创建Planning2Mqtt消息
                common::Planning2Mqtt planning_msg;

                // 填充header
                std_msgs::Header header;
                header.stamp = ros::Time::now();
                //header.frame_id = "world";
                planning_msg.header = header;

                // 填充vehicle_info
                common::VehicleType vehicle_info;
                vehicle_info.header = header;
                vehicle_info.frame_id = msg_j["vehicle_info"]["frame_id"].get<std::string>();
                vehicle_info.vehicle_pose.position_x = msg_j["vehicle_info"]["vehicle_pose"]["position_x"].get<double>();
                vehicle_info.vehicle_pose.position_y = msg_j["vehicle_info"]["vehicle_pose"]["position_y"].get<double>();
                vehicle_info.vehicle_pose.heading = msg_j["vehicle_info"]["vehicle_pose"]["heading"].get<double>();
                vehicle_info.vel = msg_j["vehicle_info"]["vel"].get<double>();
                vehicle_info.acc = msg_j["vehicle_info"]["acc"].get<double>();
                vehicle_info.angle = msg_j["vehicle_info"]["angle"].get<double>();

                // 填充unreached_trajectory
                for (const auto& point : msg_j["vehicle_info"]["unreached_trajectory"])
                {
                    common::TrajectoryPoint traj_point;
                    traj_point.x = point["x"].get<double>();
                    traj_point.y = point["y"].get<double>();
                    traj_point.z = point["z"].get<double>();
                    traj_point.yaw = point["yaw"].get<double>();
                    traj_point.kappa = point["kappa"].get<double>();
                    traj_point.s = point["s"].get<double>();
                    traj_point.dkappa = point["dkappa"].get<double>();
                    traj_point.ddkappa = point["ddkappa"].get<double>();
                    traj_point.x_derivative = point["x_derivative"].get<double>();
                    traj_point.y_derivative = point["y_derivative"].get<double>();
                    traj_point.speed = point["speed"].get<double>();
                    traj_point.a = point["a"].get<double>();
                    traj_point.relative_time = point["relative_time"].get<double>();
                    traj_point.da = point["da"].get<double>();
                    traj_point.angle = point["angle"].get<double>();
                    traj_point.d = point["d"].get<double>();
                    traj_point.type = point["type"].get<int32_t>();
                    traj_point.direction = point["direction"].get<int32_t>();
                    vehicle_info.unreached_trajectory.push_back(traj_point);
                }
                planning_msg.vehicle_info = vehicle_info;

                unreached_traj_pub.publish(planning_msg);
                ROS_INFO("ROS Publish Unreached Trajectory.\n");
                http_logger->info("ROS,Publish,Unreached Trajectory");

            }catch(const json::exception& exc){
                ROS_INFO("JSON ERROR...\n");
                http_logger->error("ROS,Publish,Unreached Trajectory JSON Error");
            }
        }
    }
    else
    {
        auto err = res.error();
        cout << "HTTP error: " << httplib::to_string(err) << endl;
        http_logger->error("HTTP,Get,Unreached Trajectory Error");
    }
}


int main(int argc, char **argv)
{
    ros::init(argc, argv, "http");
    ros::NodeHandle nh;

    printf("%s", version);
    //    httplib::Client cli("localhost", 1234);
    //    httplib::Headers headers = {{"content-type","application/json"}};

    std::time_t now = std::time(nullptr);
    std::tm* ptm = std::localtime(&now);

    // 创建一个包含日期和时间的文件名
    std::stringstream ss;
    ss << std::put_time(ptm, "%Y-%m-%d_%H-%M-%S");
    std::string filename = std::string(get_current_dir_name()) + "/logs/mqtt/" + "http_" + ss.str() + ".csv";

    spdlog::set_level(spdlog::level::info);
    spdlog::flush_every(std::chrono::seconds(30));
    // 创建一个spdlog的logger，输出到CSV文件
    http_logger = spdlog::basic_logger_mt("http_logger", filename);

    // 设置日志格式，使其符合CSV格式
    http_logger->set_pattern("%Y-%m-%d %H:%M:%S,%L,%v");

    std::ofstream logFile(filename);
    if(logFile.is_open())
    {
        logFile << "Time,Level,Client,Action,Content" << std::endl;
        logFile.close();
    }


    grid_plan_sub = nh.subscribe<nav_msgs::Path>("/xsj/planning/hybridastar/op_traj", 1, TruckGridPlanCallBack);
    grid_plan_clear_sub = nh.subscribe<common::Planning2Decision>("/des_status_info", 1, TruckGridClearCallBack);
    waypoints_vis_sub = nh.subscribe<nav_msgs::Path>("/xsj/planning/dynamic_waypoints_vis", 1, TruckWaypointsVisCallBack);//绕障路径及局部规划路径
    //tif_upload_sub = nh.subscribe<obstacle_msg::mapping_status>("/mapping_status", 1, TruckTifUploadCallBack);
    unreached_traj_sub = nh.subscribe<common::Planning2Mqtt>("/mqtt_status_info", 1, TruckUnreachedTrajCallBack);
    upload_sub = nh.subscribe<mqtt::UploadData>("/png_upload", 1, TruckPngUploadCallBack);

    http_comm_pub = nh.advertise<mqtt::Comm>("http_comm", 1000);
    unreached_traj_pub = nh.advertise<common::Planning2Mqtt>("/unreached_trajectory", 1000);

    //    grid_plan_pub = nh.advertise<mqtt::GridData>("http_grid_data", 1000);
    //    grid_clear_pub = nh.advertise<mqtt::GridClear>("http_grid_clear", 1000);


    ros::Rate r(100);

    std::thread pthread(loop);

    while(ros::ok())
    {
        //GetGridPlan();
        //GetGridClear();
        ROSPubUnreachedTraj();

        ros::spinOnce();
        r.sleep();
    }

    pthread.join();

    return 0;
}
