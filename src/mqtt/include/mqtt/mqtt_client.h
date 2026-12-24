#ifndef MQTT_CLIENT_H
#define MQTT_CLIENT_H

#include <QObject>
#include <QVector>
#include <nlohmann/json.hpp>
#include <iostream>
#include <cstdlib>
#include <string>
#include <cstring>
#include <cctype>
#include <thread>
#include <chrono>
#include <atomic>
#include <mutex>
#include "mqtt/async_client.h"
#include <QMetaType>
#include <time.h>
#include <vector>
#include <ros/console.h>

#include "data_list.h"
#include "config_header/inicpp.h"
#include "log/easylogging++.h"

#include <spdlog/spdlog.h>
#include <spdlog/sinks/basic_file_sink.h>

#include <unordered_map>

//std::unordered_map<std::string, PlanningData> g_vehicles;//key 就是车辆 ID，例如 "miningtruck-01"

using namespace std;
using namespace std::chrono;
using json = nlohmann::json;

namespace util {
inline int optInt(const nlohmann::json& j, const std::string& key, int def = 0) {
    if (!j.contains(key) || j[key].is_null() || !j[key].is_number_integer()) return def;
    return j[key].get<int>();
}
inline float optFloat(const nlohmann::json& j, const std::string& key, float def = 0.0f) {
    if (!j.contains(key) || j[key].is_null() || !j[key].is_number()) return def;
    return j[key].get<float>();
}
}

extern int reconnect_flag;
extern int connect_success;

extern struct configData cfgID;
extern struct topicData  cfgTopic;

struct actionData
{
    int id;
    int type;
    int region_id;
    int sub_state_type;
    float velocity_limit;
    float start_position_x;
    float start_position_y;
    float start_position_heading;
    float target_position_x;
    float target_position_y;
    float target_position_heading;
    int target_position_type;
    string target_area_name;
    int road_number;
    vector<string> road_code;
    vector<string> road_code_return;
    vector<float> road_vel_limit;
    vector<float> road_back_vel_limit;
    vector<int> road_type;
    string road_code_str;
    float road_code_position_x;
    float road_code_position_y;
    float road_code_position_heading;
    string traj_file;
    struct ExtraOperate {
        std::vector<int> commands;
        struct UnloadSpace {
            float x;
            float y;
        };
        std::vector<UnloadSpace> unloadSpaces;
    } extra_operate;
};

struct VehiclePose
{
    double position_x,position_y,heading;
};

struct TrajectoryPoint
{
    double x,y,z,yaw,kappa,s,dkappa,ddkappa;
    double x_derivative,y_derivative,speed,a,relative_time,da,angle,d;
    int32_t type,direction;
};

struct VehicleInfo {
    uint32_t     seq;
    std::string  stamp;
    std::string  frame_id;
    VehiclePose  pose;
    double       vel, acc, angle;
    std::vector<TrajectoryPoint> trajectory;
};

struct PlanningData {
    uint32_t    seq;
    std::string stamp;
    std::string frame_id;
    VehicleInfo vehicle;
};
// ===== 追加：3 台矿卡的 PlanningData 全局变量 =====
extern PlanningData g_truck1;   // truck_01
extern PlanningData g_truck2;   // truck_02
extern PlanningData g_truck3;   // truck_03
extern PlanningData g_truck4;   // truck_04
extern PlanningData g_truck5;   // truck_05
extern PlanningData g_truck6;   // truck_06
extern PlanningData g_truck7;   // truck_07
extern PlanningData g_truck8;   // truck_08
extern PlanningData g_truck9;   // truck_09
//std::shared_ptr<spdlog::logger> logger_ = spdlog::get("csv_logger");


// --- 新增障碍物数据结构 ---
struct PaintObstaclePoint {
    float x;
    float y;
};
struct PaintObstacle {
    std::string id;
    std::vector<PaintObstaclePoint> points;
};
//

class mqtt_client;

/////////////////////////////////////////////////////////////////////////////
class action_listener : public virtual mqtt::iaction_listener
{
    std::string name_;
protected:
    void on_failure(const mqtt::token& tok) override {
        std::cout << name_ << " failure";
        if (tok.get_message_id() != 0)
            std::cout << " for token: [" << tok.get_message_id() << "]" << std::endl;
        std::cout << std::endl;
    }
    //如果连接成功，打印所订阅的那些主题名。
    void on_success(const mqtt::token& tok) override {
        std::cout << name_ << " success";
        if (tok.get_message_id() != 0)
            std::cout << " for token: [" << tok.get_message_id() << "]" << std::endl;
        auto top = tok.get_topics();
        if (top && !top->empty())
            std::cout << "\ttoken topic: '" << (*top)[0] << "', ..." << std::endl;
        std::cout << std::endl;
    }

public:
    action_listener(const std::string& name) : name_(name) {}
};
/////////////////////////////////////////////////////////////////////////////
/**
 * Local callback & listener class for use with the client connection.
 * This is primarily intended to receive messages, but it will also monitor
 * the connection to the broker. If the connection is lost, it will attempt
 * to restore the connection and re-subscribe to the topic.
 */  //用于处理 MQTT 客户端的回调事件，如连接丢失、消息到达等。
class callback : public QObject,public virtual mqtt::callback,
        public virtual mqtt::iaction_listener
{
    Q_OBJECT
    // Counter for the number of connection retries
    int nretry_;
    // The MQTT client
    mqtt::async_client& cli_;
    // Options to use if we need to reconnect
    //mqtt::connect_options& connOpts_;
    //修改20250901
    mqtt::connect_options connOpts_;
    // An action listener to display the result of actions.
    action_listener subListener_;

    std::shared_ptr<spdlog::logger> logger_ = spdlog::get("csv_logger");

signals:
    void sendMsgToClient(mqtt::const_message_ptr msg);
    //void reSub();
    void reConn();
private:
    // This deomonstrates manually reconnecting to the broker by calling
    // connect() again. This is a possibility for an application that keeps
    // a copy of it's original connect_options, or if the app wants to
    // reconnect with different options.
    // Another way this can be done manually, if using the same options, is
    // to just call the async_client::reconnect() method.
    // void reconnect() {
    //     std::this_thread::sleep_for(std::chrono::milliseconds(2500));

    //     try {
    //         //std::cerr << "Error: reconnect-1" << cli_.get_client_id() << std::endl;
    //         cli_.connect(connOpts_, nullptr, *this);
    //         reconnect_flag = 1;
    //     }
    //     catch (const mqtt::exception& exc) {
    //         std::cerr << "Error: " << exc.what() << std::endl;
    //         //exit(1);
    //     }
    // }
    //修改20250901
    void reconnect() {
        std::this_thread::sleep_for(std::chrono::milliseconds(2500));

        try {
            mqtt::connect_options opts = connOpts_;//每次都重新构造
            cli_.connect(opts, nullptr, *this);
            reconnect_flag = 1;
        }
        catch (const mqtt::exception& exc) {
            std::cerr << "Error: " << exc.what() << std::endl;
            //exit(1);
        }
    }

    // Re-connection failure
    void on_failure(const mqtt::token& tok) override {
        std::cout << "Connection attempt failed" << std::endl;
        logger_->warn("MQTT,Connect Attempt,Failed");
        if (++nretry_ > 5000)
            exit(1);
        reconnect();
    }

    // (Re)connection success
    // Either this or connected() can be used for callbacks.
    void on_success(const mqtt::token& tok) override {}

    // (Re)connection success
    void connected(const std::string& cause) override {
        std::cout << "\nConnection success\n" << std::endl;
        logger_->info("MQTT,Connect,Successfully");
        connect_success = 1;
        restore_subscriptions();
        //emit reSub();
    }

    // Callback for when the connection is lost.
    // This will initiate the attempt to manually reconnect.
    void connection_lost(const std::string& cause) override {
        std::cout << "\nConnection lost" << std::endl;
        logger_->warn("MQTT,Connect,Lost");
        connect_success = 0;
        if (!cause.empty())
            std::cout << "\tcause: " << cause << std::endl;

        std::cout << "Reconnecting..." << std::endl;
        logger_->info("MQTT,Reconnect, ");
        nretry_ = 0;
        reconnect();
    }

    //public:
    // Callback for when a message arrives.
    void message_arrived(mqtt::const_message_ptr msg) override {
        //std::cout << "Message arrived\n" << std::endl;
        //std::cout << "\ttopic: '" << msg->get_topic() << "'" << std::endl;
        //std::cout << "\tpayload: '" << msg->to_string() << "'\n" << std::endl;
        //todo 判断传过来的字符串是否符合json格式

        //cout<< msg_j <<endl<<endl;
        try {
            json msg_j = json::parse(msg->to_string());

            if(msg->get_topic().find("task/miningtruck/" + cfgID.CLIENT_ID)!=string::npos)
            {
                task_token = msg_j.contains("token")&&msg_j["token"].is_string()&&!msg_j["token"].is_null()?static_cast<string>(msg_j["token"]):"";
                task_id = msg_j.contains("taskID")&&msg_j["taskID"].is_string()&&!msg_j["taskID"].is_null()?static_cast<string>(msg_j["taskID"]):"";
                msg_id = msg_j.contains("msgID")&&msg_j["msgID"].is_string()&&!msg_j["msgID"].is_null()?static_cast<string>(msg_j["msgID"]):"";
                state_type = msg_j.contains("stateType")&&msg_j["stateType"].is_number_integer()&&!msg_j["stateType"].is_null()?static_cast<int>(msg_j["stateType"]):0;
                load_status = msg_j.contains("loadStatus")&&msg_j["loadStatus"].is_number_integer()&&!msg_j["loadStatus"].is_null()?static_cast<int>(msg_j["loadStatus"]):0;
                auto_diving_detour_switch = msg_j.contains("autoDivingDetourSwitch")&&msg_j["autoDivingDetourSwitch"].is_number_integer()&&!msg_j["autoDivingDetourSwitch"].is_null()?static_cast<int>(msg_j["autoDivingDetourSwitch"]):0;
                auto_parking_detourswitch = msg_j.contains("autoParkingDetourSwitch")&&msg_j["autoParkingDetourSwitch"].is_number_integer()&&!msg_j["autoParkingDetourSwitch"].is_null()?static_cast<int>(msg_j["autoParkingDetourSwitch"]):0;
                per_switch = msg_j.contains("perSwitch")&&msg_j["perSwitch"].is_number_integer()&&!msg_j["perSwitch"].is_null()?static_cast<int>(msg_j["perSwitch"]):0;

                action_number = msg_j.contains("actionNum")&&msg_j["actionNum"].is_number_integer()&&!msg_j["actionNum"].is_null()?static_cast<int>(msg_j["actionNum"]):0;

                json action_list = msg_j.contains("action")&&msg_j["action"].is_array()&&!msg_j["action"].is_null()?msg_j["action"]:json();
                if(action_list.size()>=1)
                {
                    action_data.clear();
                    for(int i = 0; i < action_list.size(); i++)
                    {
                        actionData action;
                        action.id = action_list[i].contains("ID")&&action_list[i]["ID"].is_number_integer()&&!action_list[i]["ID"].is_null()?static_cast<int>(action_list[i]["ID"]):0;
                        action.type = action_list[i].contains("type")&&action_list[i]["type"].is_number_integer()&&!action_list[i]["type"].is_null()?static_cast<int>(action_list[i]["type"]):0;
                        action.sub_state_type = action_list[i].contains("subStateType")&&action_list[i]["subStateType"].is_number_integer()&&!action_list[i]["subStateType"].is_null()?static_cast<int>(action_list[i]["subStateType"]):0;
                        action.region_id = action_list[i].contains("regionID")&&action_list[i]["regionID"].is_number_integer()&&!action_list[i]["regionID"].is_null()?static_cast<int>(action_list[i]["regionID"]):0;
                        action.velocity_limit = action_list[i].contains("gripVelLimit")&&action_list[i]["gripVelLimit"].is_number()&&!action_list[i]["gripVelLimit"].is_null()?static_cast<float>(action_list[i]["gripVelLimit"]):0.0;

                        json statrt_position = action_list[i].contains("startPosition")&&action_list[i]["startPosition"].is_object()&&!action_list[i]["startPosition"].is_null()?action_list[i]["startPosition"]:json();
                        action.start_position_x = statrt_position.contains("x")&&statrt_position["x"].is_number()&&!statrt_position["x"].is_null()?static_cast<float>(statrt_position["x"]):0.0;
                        action.start_position_y = statrt_position.contains("y")&&statrt_position["y"].is_number()&&!statrt_position["y"].is_null()?static_cast<float>(statrt_position["y"]):0.0;
                        action.start_position_heading = statrt_position.contains("heading")&&statrt_position["heading"].is_number()&&!statrt_position["heading"].is_null()?static_cast<float>(statrt_position["heading"]):0.0;

                        json target_position = action_list[i].contains("targetPosition")&&action_list[i]["targetPosition"].is_object()&&!action_list[i]["targetPosition"].is_null()?action_list[i]["targetPosition"]:json();
                        action.target_position_x = target_position.contains("x")&&target_position["x"].is_number()&&!target_position["x"].is_null()?static_cast<float>(target_position["x"]):0.0;
                        action.target_position_y = target_position.contains("y")&&target_position["y"].is_number()&&!target_position["y"].is_null()?static_cast<float>(target_position["y"]):0.0;
                        action.target_position_heading = target_position.contains("heading")&&target_position["heading"].is_number()&&!target_position["heading"].is_null()?static_cast<float>(target_position["heading"]):0.0;
                        action.target_position_type = target_position.contains("type")&&target_position["type"].is_number_integer()&&!target_position["type"].is_null()?static_cast<int>(target_position["type"]):0;
                        action.target_area_name = target_position.contains("areaName")&&target_position["areaName"].is_string()&&!target_position["areaName"].is_null()?static_cast<string>(target_position["areaName"]):"";
                        action.road_number = action_list[i].contains("roadNum")&&action_list[i]["roadNum"].is_number_integer()&&!action_list[i]["roadNum"].is_null()?static_cast<int>(action_list[i]["roadNum"]):0;

                        json road_code = action_list[i].contains("roadCode")&&action_list[i]["roadCode"].is_array()&&!action_list[i]["roadCode"].is_null()?action_list[i]["roadCode"]:json();
                        if(road_code.size() >= 1)
                        {
                            action.road_code.clear();
                            for(int j = 0; j < road_code.size(); j++)
                            {
                                action.road_code.push_back(road_code[j].is_string()&&!road_code[j].is_null()?static_cast<string>(road_code[j]):"");
                            }
                        }

                        json road_code_return = action_list[i].contains("roadCodeReturn")&&action_list[i]["roadCodeReturn"].is_array()&&!action_list[i]["roadCodeReturn"].is_null()?action_list[i]["roadCodeReturn"]:json();
                        if(road_code_return.size() >= 1)
                        {
                            action.road_code_return.clear();
                            for(int j = 0; j < road_code_return.size(); j++)
                            {
                                action.road_code_return.push_back(road_code_return[j].is_string()&&!road_code_return[j].is_null()?static_cast<string>(road_code_return[j]):"");
                            }
                        }

                        json road_vel_limit = action_list[i].contains("roadVelLimit")&&action_list[i]["roadVelLimit"].is_array()&&!action_list[i]["roadVelLimit"].is_null()?action_list[i]["roadVelLimit"]:json();
                        if(road_vel_limit.size() >= 1)
                        {
                            action.road_vel_limit.clear();
                            for(int j = 0; j < road_vel_limit.size(); j++)
                            {
                                action.road_vel_limit.push_back(road_vel_limit[j].is_number()&&!road_vel_limit[j].is_null()?static_cast<float>(road_vel_limit[j]):0.0);
                            }
                        }

                        json road_back_vel_limit = action_list[i].contains("roadBackVelLimit")&&action_list[i]["roadBackVelLimit"].is_array()&&!action_list[i]["roadBackVelLimit"].is_null()?action_list[i]["roadBackVelLimit"]:json();
                        if(road_back_vel_limit.size() >= 1)
                        {
                            action.road_back_vel_limit.clear();
                            for(int j = 0; j < road_back_vel_limit.size(); j++)
                            {
                                action.road_back_vel_limit.push_back(road_back_vel_limit[j].is_number()&&!road_back_vel_limit[j].is_null()?static_cast<float>(road_back_vel_limit[j]):0.0);
                            }
                        }

                        json road_type = action_list[i].contains("roadType")&&action_list[i]["roadType"].is_array()&&!action_list[i]["roadType"].is_null()?action_list[i]["roadType"]:json();
                        if(road_type.size() >= 1)
                        {
                            action.road_type.clear();
                            for(int j = 0; j < road_type.size(); j++)
                            {
                                action.road_type.push_back(road_type[j].is_number_integer()&&!road_type[j].is_null()?static_cast<int>(road_type[j]):0);
                            }
                        }

                        json road_terminate_point = action_list[i].contains("roadTerminatePoint")&&action_list[i]["roadTerminatePoint"].is_object()&&!action_list[i]["roadTerminatePoint"].is_null()?action_list[i]["roadTerminatePoint"]:json();
                        action.road_code_str = road_terminate_point.contains("roadCodeStr")&&road_terminate_point["roadCodeStr"].is_string()&&!road_terminate_point["roadCodeStr"].is_null()?static_cast<string>(road_terminate_point["roadCodeStr"]):"";
                        action.road_code_position_x = road_terminate_point.contains("x")&&road_terminate_point["x"].is_number()&&!road_terminate_point["x"].is_null()?static_cast<float>(road_terminate_point["x"]):0.0;
                        action.road_code_position_y = road_terminate_point.contains("y")&&road_terminate_point["y"].is_number()&&!road_terminate_point["y"].is_null()?static_cast<float>(road_terminate_point["y"]):0.0;
                        action.road_code_position_heading = road_terminate_point.contains("heading")&&road_terminate_point["heading"].is_number()&&!road_terminate_point["heading"].is_null()?static_cast<float>(road_terminate_point["heading"]):0.0;

                        action.traj_file = action_list[i].contains("trajFile")&&action_list[i]["trajFile"].is_string()&&!action_list[i]["trajFile"].is_null()?static_cast<string>(action_list[i]["trajFile"]):"";

                        // 解析 extraOperate（对象）
                        if (action_list[i].contains("extraOperate") && action_list[i]["extraOperate"].is_object()) {
                            const auto& eo = action_list[i]["extraOperate"];

                            // 清空旧数据（如果需要）
                            action.extra_operate.commands.clear();
                            action.extra_operate.unloadSpaces.clear();

                            // 解析 commands 数组
                            if (eo.contains("commands") && eo["commands"].is_array()) {
                                for (const auto& cmd : eo["commands"]) {
                                    if (cmd.is_number_integer())
                                        action.extra_operate.commands.push_back(cmd.get<int>());
                                }
                            }

                            // 解析 data 对象
                            if (eo.contains("data") && eo["data"].is_object()) {
                                const auto& data = eo["data"];
                                if (data.contains("unloadSpace") && data["unloadSpace"].is_array()) {
                                    for (const auto& us : data["unloadSpace"]) {
                                        if (us.is_object()) {
                                            actionData::ExtraOperate::UnloadSpace usp;
                                            usp.x = us.contains("x") && us["x"].is_number() ? us["x"].get<float>() : 0.0f;
                                            usp.y = us.contains("y") && us["y"].is_number() ? us["y"].get<float>() : 0.0f;
                                            action.extra_operate.unloadSpaces.push_back(usp);
                                        }
                                    }
                                }
                            }
                        }

                        action_data.push_back(action);
                    }
                }
                task_flag = 1;
                ROS_INFO("MQTT Receive Task.\n");
                logger_->info("MQTT,Receive,Task");
            }

            if(msg->get_topic().find("command/miningtruck/" + cfgID.CLIENT_ID) != string::npos)
            {
                command_action = msg_j.contains("action")&&msg_j["action"].is_number_integer()&&!msg_j["action"].is_null()?static_cast<int>(msg_j["action"]):0;
                command_msgid = msg_j.contains("msgID")&&msg_j["msgID"].is_string()&&!msg_j["msgID"].is_null()?static_cast<string>(msg_j["msgID"]):"";

                command_flag = 1;

                ROS_INFO("MQTT Receive Command.\n");
                logger_->info("MQTT,Receive,Command");
            }

            if(msg->get_topic().find("switch/miningtruck/" + cfgID.CLIENT_ID) != string::npos)
            {
                switch_action = msg_j.contains("action")&&msg_j["action"].is_number_integer()&&!msg_j["action"].is_null()?static_cast<int>(msg_j["action"]):0;

                switch_flag = 1;

                ROS_INFO("MQTT Receive Switch.\n");
                logger_->info("MQTT,Receive,Switch");
            }

            if(msg->get_topic().find("detour/miningtruck/" + cfgID.CLIENT_ID) != string::npos)
            {
                detour_action = msg_j.contains("action")&&msg_j["action"].is_number_integer()&&!msg_j["action"].is_null()?static_cast<int>(msg_j["action"]):0;
                detour_serial = msg_j.contains("serialNum")&&msg_j["serialNum"].is_number_integer()&&!msg_j["serialNum"].is_null()?static_cast<int>(msg_j["serialNum"]):0;
                detour_taskID = msg_j.contains("taskID")&&msg_j["taskID"].is_string()&&!msg_j["taskID"].is_null()?static_cast<string>(msg_j["taskID"]):"";
                detour_msgid = msg_j.contains("msgID")&&msg_j["msgID"].is_string()&&!msg_j["msgID"].is_null()?static_cast<string>(msg_j["msgID"]):"";
                detour_timestamp = msg_j.contains("timeStamp")&&msg_j["timeStamp"].is_number_integer()&&!msg_j["timeStamp"].is_null()?static_cast<int>(msg_j["timeStamp"]):0;

                detour_flag = 1;

                ROS_INFO("MQTT Receive Detour.\n");
                logger_->info("MQTT,Receive,Detour");

            }
            //20260914新增
//            if(msg->get_topic().find("loadTask/miningtruck/" + cfgID.CLIENT_ID) != string::npos)
//            {
//                loadtask_action = msg_j.contains("action")&&msg_j["action"].is_number_integer()&&!msg_j["action"].is_null()?static_cast<int>(msg_j["action"]):0;
//                loadtask_taskid = msg_j.contains("taskID")&&msg_j["taskID"].is_string()&&!msg_j["taskID"].is_null()?static_cast<string>(msg_j["taskID"]):"";
//                loadtask_msgid = msg_j.contains("msgID")&&msg_j["msgID"].is_string()&&!msg_j["msgID"].is_null()?static_cast<string>(msg_j["msgID"]):"";
//                loadtask_timestamp = msg_j.contains("timeStamp")&&msg_j["timeStamp"].is_number_integer()&&!msg_j["timeStamp"].is_null()?static_cast<int>(msg_j["timeStamp"]):0;

//                loadtask_flag = 1;

//                ROS_INFO("MQTT Receive Load Task.\n");
//                logger_->info("MQTT,Receive,Load,Task");

//            }

            //        if(msg->get_topic().find("unload/miningtruck/" + cfgID.CLIENT_ID) != string::npos)
            //        {
            //          unload_action = msg_j.contains("action")&&msg_j["action"].is_number_integer()&&!msg_j["action"].is_null()?static_cast<int>(msg_j["action"]):0;

            //          unload_flag = 1;

            //          ROS_INFO("MQTT Receive Unload.\n");

            //        }

            if(msg->get_topic().find("tempVel/miningtruck/" + cfgID.CLIENT_ID) != string::npos)
            {
                tempVel_id = msg_j.contains("ID")&&msg_j["ID"].is_string()&&!msg_j["ID"].is_null()?static_cast<string>(msg_j["ID"]):"";
                tempVel_taskId = msg_j.contains("taskID")&&msg_j["taskID"].is_string()&&!msg_j["taskID"].is_null()?static_cast<string>(msg_j["taskID"]):"";
                tempVel_msgID = msg_j.contains("msgID")&&msg_j["msgID"].is_string()&&!msg_j["msgID"].is_null()?static_cast<string>(msg_j["msgID"]):"";
                tempVel_isEnabled = msg_j.contains("isLimitVel")&&msg_j["isLimitVel"].is_number_integer()&&!msg_j["isLimitVel"].is_null()?static_cast<int>(msg_j["isLimitVel"]):0;
                tempVel_limit = msg_j.contains("tempVelLimit")&&msg_j["tempVelLimit"].is_number_integer()&&!msg_j["tempVelLimit"].is_null()?static_cast<int>(msg_j["tempVelLimit"]):0;

                tempVel_flag = 1;

                ROS_INFO("MQTT Receive tempVel.\n");
                logger_->info("MQTT,Receive,TempVel");

            }

            if(msg->get_topic().find("light/miningtruck/" + cfgID.CLIENT_ID) != string::npos)
            {
                light_id = msg_j.contains("ID")&&msg_j["ID"].is_string()&&!msg_j["ID"].is_null()?static_cast<string>(msg_j["ID"]):"";
                light_taskId = msg_j.contains("taskID")&&msg_j["taskID"].is_string()&&!msg_j["taskID"].is_null()?static_cast<string>(msg_j["taskID"]):"";
                light_msgID = msg_j.contains("msgID")&&msg_j["msgID"].is_string()&&!msg_j["msgID"].is_null()?static_cast<string>(msg_j["msgID"]):"";
                light_ctrl = msg_j.contains("lightCtrl")&&msg_j["lightCtrl"].is_number_integer()&&!msg_j["lightCtrl"].is_null()?static_cast<int>(msg_j["lightCtrl"]):0;

                light_flag = 1;

                ROS_INFO("MQTT Receive light.\n");
                logger_->info("MQTT,Receive,Light");

            }

            if(msg->get_topic().find("horn/miningtruck/" + cfgID.CLIENT_ID) != string::npos)
            {
                horn_isEnabled = msg_j.contains("isEnabled")&&msg_j["isEnabled"].is_number_integer()&&!msg_j["isEnabled"].is_null()?static_cast<int>(msg_j["isEnabled"]):0;
                horn_taskId = msg_j.contains("taskID")&&msg_j["taskID"].is_string()&&!msg_j["taskID"].is_null()?static_cast<string>(msg_j["taskID"]):"";
                horn_msgID = msg_j.contains("msgID")&&msg_j["msgID"].is_string()&&!msg_j["msgID"].is_null()?static_cast<string>(msg_j["msgID"]):"";

                horn_flag = 1;

                ROS_INFO("MQTT Receive horn.\n");
                logger_->info("MQTT,Receive,Horn");

            }

            //            if(msg->get_topic().find("status/miningtruck/" + cfgID.TRUCK_ID_1) != string::npos){
            //                truck1_pos[0] = msg_j["GPS"]["x"];
            //                truck1_pos[1] = msg_j["GPS"]["y"];
            //                truck1_pos[2] = msg_j["GPS"]["z"];
            //                truck1_pos[3] = msg_j["heading"];
            //                truck1_acc[0] = msg_j["Acc"]["x"];
            //                truck1_acc[1] = msg_j["Acc"]["y"];
            //                truck1_acc[2] = msg_j["Acc"]["z"];
            //                truck1_vel = msg_j["velocity"];
            //                truck1_cur = msg_j["curvature"];
            //                truck1_flag = 1;
            //            }
            if(msg->get_topic().find("status/miningtruck/" + cfgID.TRUCK_ID_1) != string::npos){
                const auto& gps = msg_j.value("GPS", json::object());
                truck1_pos[0] = util::optFloat(gps, "x");
                truck1_pos[1] = util::optFloat(gps, "y");
                truck1_pos[2] = util::optFloat(gps, "z");
                truck1_pos[3] = util::optFloat(msg_j, "heading");
                const auto& acc = msg_j.value("Acc", json::object());
                truck1_acc[0] = util::optFloat(acc, "x");
                truck1_acc[1] = util::optFloat(acc, "y");
                truck1_acc[2] = util::optFloat(acc, "z");
                truck1_vel    = util::optFloat(msg_j, "velocity");
                truck1_cur    = util::optFloat(msg_j, "curvature");
                truck1_flag   = 1;
            }
            /*
        if(msg->get_topic().find("status/miningtruck/" + cfgID.TRUCK_ID_1) != string::npos)
        {
            // 提取 GPS 位置信息
            truck1_pos[0] = msg_j.contains("GPS") && msg_j["GPS"].contains("x") && msg_j["GPS"]["x"].is_number() ? msg_j["GPS"]["x"].get<double>() : 0.0;
            truck1_pos[1] = msg_j.contains("GPS") && msg_j["GPS"].contains("y") && msg_j["GPS"]["y"].is_number() ? msg_j["GPS"]["y"].get<double>() : 0.0;
            truck1_pos[2] = msg_j.contains("GPS") && msg_j["GPS"].contains("z") && msg_j["GPS"]["z"].is_number() ? msg_j["GPS"]["z"].get<double>() : 0.0;

            // 提取航向信息
            truck1_pos[3] = msg_j.contains("heading") && msg_j["heading"].is_number() ? msg_j["heading"].get<double>() : 0.0;

            // 提取加速度信息
            truck1_acc[0] = msg_j.contains("Acc") && msg_j["Acc"].contains("x") && msg_j["Acc"]["x"].is_number() ? msg_j["Acc"]["x"].get<double>() : 0.0;
            truck1_acc[1] = msg_j.contains("Acc") && msg_j["Acc"].contains("y") && msg_j["Acc"]["y"].is_number() ? msg_j["Acc"]["y"].get<double>() : 0.0;
            truck1_acc[2] = msg_j.contains("Acc") && msg_j["Acc"].contains("z") && msg_j["Acc"]["z"].is_number() ? msg_j["Acc"]["z"].get<double>() : 0.0;

            // 提取速度信息
            truck1_vel = msg_j.contains("velocity") && msg_j["velocity"].is_number() ? msg_j["velocity"].get<double>() : 0.0;

            // 提取曲率信息
            truck1_cur = msg_j.contains("curvature") && msg_j["curvature"].is_number() ? msg_j["curvature"].get<double>() : 0.0;

            // 设置标志位
            truck1_flag = 1;

            // 记录日志
            ROS_INFO("MQTT Receive status for truck1.\n");
            logger_->info("MQTT,Receive,Truck1Status");
        }
        */

            if(msg->get_topic().find("status/miningtruck/" + cfgID.TRUCK_ID_2) != string::npos){
                const auto& gps = msg_j.value("GPS", json::object());
                truck2_pos[0] = util::optFloat(gps, "x");
                truck2_pos[1] = util::optFloat(gps, "y");
                truck2_pos[2] = util::optFloat(gps, "z");
                truck2_pos[3] = util::optFloat(msg_j, "heading");
                const auto& acc = msg_j.value("Acc", json::object());
                truck2_acc[0] = util::optFloat(acc, "x");
                truck2_acc[1] = util::optFloat(acc, "y");
                truck2_acc[2] = util::optFloat(acc, "z");
                truck2_vel    = util::optFloat(msg_j, "velocity");
                truck2_cur    = util::optFloat(msg_j, "curvature");
                truck2_flag   = 1;
            }

            if(msg->get_topic().find("status/miningtruck/" + cfgID.TRUCK_ID_3) != string::npos){
                const auto& gps = msg_j.value("GPS", json::object());
                truck3_pos[0] = util::optFloat(gps, "x");
                truck3_pos[1] = util::optFloat(gps, "y");
                truck3_pos[2] = util::optFloat(gps, "z");
                truck3_pos[3] = util::optFloat(msg_j, "heading");
                const auto& acc = msg_j.value("Acc", json::object());
                truck3_acc[0] = util::optFloat(acc, "x");
                truck3_acc[1] = util::optFloat(acc, "y");
                truck3_acc[2] = util::optFloat(acc, "z");
                truck3_vel    = util::optFloat(msg_j, "velocity");
                truck3_cur    = util::optFloat(msg_j, "curvature");
                truck3_flag   = 1;
            }

            if(msg->get_topic().find("status/miningtruck/" + cfgID.TRUCK_ID_4) != string::npos){
                const auto& gps = msg_j.value("GPS", json::object());
                truck4_pos[0] = util::optFloat(gps, "x");
                truck4_pos[1] = util::optFloat(gps, "y");
                truck4_pos[2] = util::optFloat(gps, "z");
                truck4_pos[3] = util::optFloat(msg_j, "heading");
                const auto& acc = msg_j.value("Acc", json::object());
                truck4_acc[0] = util::optFloat(acc, "x");
                truck4_acc[1] = util::optFloat(acc, "y");
                truck4_acc[2] = util::optFloat(acc, "z");
                truck4_vel    = util::optFloat(msg_j, "velocity");
                truck4_cur    = util::optFloat(msg_j, "curvature");
                truck4_flag   = 1;
            }

            if(msg->get_topic().find("status/miningtruck/" + cfgID.TRUCK_ID_5) != string::npos){
                const auto& gps = msg_j.value("GPS", json::object());
                truck5_pos[0] = util::optFloat(gps, "x");
                truck5_pos[1] = util::optFloat(gps, "y");
                truck5_pos[2] = util::optFloat(gps, "z");
                truck5_pos[3] = util::optFloat(msg_j, "heading");
                const auto& acc = msg_j.value("Acc", json::object());
                truck5_acc[0] = util::optFloat(acc, "x");
                truck5_acc[1] = util::optFloat(acc, "y");
                truck5_acc[2] = util::optFloat(acc, "z");
                truck5_vel    = util::optFloat(msg_j, "velocity");
                truck5_cur    = util::optFloat(msg_j, "curvature");
                truck5_flag   = 1;
            }

            if(msg->get_topic().find("status/miningtruck/" + cfgID.TRUCK_ID_6) != string::npos){
                const auto& gps = msg_j.value("GPS", json::object());
                truck6_pos[0] = util::optFloat(gps, "x");
                truck6_pos[1] = util::optFloat(gps, "y");
                truck6_pos[2] = util::optFloat(gps, "z");
                truck6_pos[3] = util::optFloat(msg_j, "heading");
                const auto& acc = msg_j.value("Acc", json::object());
                truck6_acc[0] = util::optFloat(acc, "x");
                truck6_acc[1] = util::optFloat(acc, "y");
                truck6_acc[2] = util::optFloat(acc, "z");
                truck6_vel    = util::optFloat(msg_j, "velocity");
                truck6_cur    = util::optFloat(msg_j, "curvature");
                truck6_flag   = 1;
            }

            if(msg->get_topic().find("status/miningtruck/" + cfgID.TRUCK_ID_7) != string::npos){
                const auto& gps = msg_j.value("GPS", json::object());
                truck7_pos[0] = util::optFloat(gps, "x");
                truck7_pos[1] = util::optFloat(gps, "y");
                truck7_pos[2] = util::optFloat(gps, "z");
                truck7_pos[3] = util::optFloat(msg_j, "heading");
                const auto& acc = msg_j.value("Acc", json::object());
                truck7_acc[0] = util::optFloat(acc, "x");
                truck7_acc[1] = util::optFloat(acc, "y");
                truck7_acc[2] = util::optFloat(acc, "z");
                truck7_vel    = util::optFloat(msg_j, "velocity");
                truck7_cur    = util::optFloat(msg_j, "curvature");
                truck7_flag   = 1;
            }

            if(msg->get_topic().find("status/miningtruck/" + cfgID.TRUCK_ID_8) != string::npos){
                const auto& gps = msg_j.value("GPS", json::object());
                truck8_pos[0] = util::optFloat(gps, "x");
                truck8_pos[1] = util::optFloat(gps, "y");
                truck8_pos[2] = util::optFloat(gps, "z");
                truck8_pos[3] = util::optFloat(msg_j, "heading");
                const auto& acc = msg_j.value("Acc", json::object());
                truck8_acc[0] = util::optFloat(acc, "x");
                truck8_acc[1] = util::optFloat(acc, "y");
                truck8_acc[2] = util::optFloat(acc, "z");
                truck8_vel    = util::optFloat(msg_j, "velocity");
                truck8_cur    = util::optFloat(msg_j, "curvature");
                truck8_flag   = 1;
            }

            if(msg->get_topic().find("status/miningtruck/" + cfgID.TRUCK_ID_9) != string::npos){
                const auto& gps = msg_j.value("GPS", json::object());
                truck9_pos[0] = util::optFloat(gps, "x");
                truck9_pos[1] = util::optFloat(gps, "y");
                truck9_pos[2] = util::optFloat(gps, "z");
                truck9_pos[3] = util::optFloat(msg_j, "heading");
                const auto& acc = msg_j.value("Acc", json::object());
                truck9_acc[0] = util::optFloat(acc, "x");
                truck9_acc[1] = util::optFloat(acc, "y");
                truck9_acc[2] = util::optFloat(acc, "z");
                truck9_vel    = util::optFloat(msg_j, "velocity");
                truck9_cur    = util::optFloat(msg_j, "curvature");
                truck9_flag   = 1;
            }

            if(msg->get_topic().find("status/excavator/" + cfgID.DIGGER_ID_1) != string::npos){
                const auto& gpsposition = msg_j.value("GPSposition", json::object());
                digger1_pos[0] = util::optFloat(gpsposition, "x");
                digger1_pos[1] = util::optFloat(gpsposition, "y");
                digger1_pos[2] = util::optFloat(gpsposition, "z");
                digger1_pos[3] = util::optFloat(gpsposition, "w");
                digger1_flag = 1;
            }

            if(msg->get_topic().find("status/excavator/" + cfgID.DIGGER_ID_2) != string::npos){
                digger2_pos[0] = msg_j["GPSposition"]["x"];
                digger2_pos[1] = msg_j["GPSposition"]["y"];
                digger2_pos[2] = msg_j["GPSposition"]["z"];
                digger2_pos[3] = msg_j["GPSposition"]["w"];
                digger2_flag = 1;
            }

            //新增接收建图车gps定位数据
            if(msg->get_topic().find("status/visionvehicle/visionvehicle-01") != string::npos)
            {
                vision_pos[0] = msg_j["GPS"]["x"];
                vision_pos[1] = msg_j["GPS"]["y"];
                vision_pos[2] = msg_j["GPS"]["z"];
                vision_pos[3] = msg_j["heading"];
                vision_acc[0] = msg_j["Acc"]["x"];
                vision_acc[1] = msg_j["Acc"]["y"];
                vision_acc[2] = msg_j["Acc"]["z"];
                vision_vel = msg_j["velocity"];
                vision_pitch = msg_j["pitch"];
                vision_roll = msg_j["roll"];
                vision_gps_status = msg_j["gpsStatus"];
                visionvehicle_flag = 1;
            }
            //20250818基于最新的common模块定义消息文件进行更改。
            if (msg->get_topic().find("traj/miningtruck/") != std::string::npos) {
                std::string id;
                if(msg->get_topic().find(cfgID.TRUCK_ID_1) != std::string::npos) {
                    id = "mqtt_miningtruck-01";
                }
                else if (msg->get_topic().find(cfgID.TRUCK_ID_2) != std::string::npos) {
                    id = "mqtt_miningtruck-02";
                }
                else if (msg->get_topic().find(cfgID.TRUCK_ID_3) != std::string::npos) {
                    id = "mqtt_miningtruck-03";
                }
                else if (msg->get_topic().find(cfgID.TRUCK_ID_4) != std::string::npos) {
                    id = "mqtt_miningtruck-04";
                }
                else if (msg->get_topic().find(cfgID.TRUCK_ID_5) != std::string::npos) {
                    id = "mqtt_miningtruck-05";
                }
                else if (msg->get_topic().find(cfgID.TRUCK_ID_6) != std::string::npos) {
                    id = "mqtt_miningtruck-06";
                }
                else if (msg->get_topic().find(cfgID.TRUCK_ID_7) != std::string::npos) {
                    id = "mqtt_miningtruck-07";
                }
                else if (msg->get_topic().find(cfgID.TRUCK_ID_8) != std::string::npos) {
                    id = "mqtt_miningtruck-08";
                }
                else if (msg->get_topic().find(cfgID.TRUCK_ID_9) != std::string::npos) {
                    id = "mqtt_miningtruck-09";
                }
                else return;   // 不是我们要的9台车

                PlanningData* pd = nullptr;
                if (id == "mqtt_miningtruck-01") {
                    pd = &g_truck1;
                    last_traj_time[0] = ros::Time::now();
                    traj1_flag = 1;
                }
                else if (id == "mqtt_miningtruck-02") {
                    pd = &g_truck2;
                    last_traj_time[1] = ros::Time::now();
                    traj2_flag = 1;
                }
                else if (id == "mqtt_miningtruck-03") {
                    pd = &g_truck3;
                    last_traj_time[2] = ros::Time::now();
                    traj3_flag = 1;
                }
                else if (id == "mqtt_miningtruck-04") {
                    pd = &g_truck4;
                    last_traj_time[3] = ros::Time::now();
                    traj4_flag = 1;
                }
                else if (id == "mqtt_miningtruck-05") {
                    pd = &g_truck5;
                    last_traj_time[4] = ros::Time::now();
                    traj5_flag = 1;
                }
                else if (id == "mqtt_miningtruck-06") {
                    pd = &g_truck6;
                    last_traj_time[5] = ros::Time::now();
                    traj6_flag = 1;
                }
                else if (id == "mqtt_miningtruck-07") {
                    pd = &g_truck7;
                    last_traj_time[6] = ros::Time::now();
                    traj7_flag = 1;
                }
                else if (id == "mqtt_miningtruck-08") {
                    pd = &g_truck8;
                    last_traj_time[7] = ros::Time::now();
                    traj8_flag = 1;
                }
                else if (id == "mqtt_miningtruck-09") {
                    pd = &g_truck9;
                    last_traj_time[8] = ros::Time::now();
                    traj9_flag = 1;
                }
                else return;

                const json& j = msg_j;

                /* 顶层 header */
                pd->seq      = j["header"]["seq"];
                pd->stamp    = j["header"]["stamp"];
                pd->frame_id = j["header"]["frame_id"];

                /* vehicle_info */
                VehicleInfo& v = pd->vehicle;
                v.seq      = j["vehicle_info"]["header"]["seq"];
                v.stamp    = j["vehicle_info"]["header"]["stamp"];
                v.frame_id = j["vehicle_info"]["frame_id"];

                v.pose.position_x = j["vehicle_info"]["vehicle_pose"]["position_x"];
                v.pose.position_y = j["vehicle_info"]["vehicle_pose"]["position_y"];
                v.pose.heading    = j["vehicle_info"]["vehicle_pose"]["heading"];

                v.vel  = j["vehicle_info"]["vel"];
                v.acc  = j["vehicle_info"]["acc"];
                v.angle = j["vehicle_info"]["angle"];

                /* 轨迹 */
                v.trajectory.clear();
                for (const auto& pt : j["vehicle_info"]["unreached_trajectory"]) {
                    TrajectoryPoint tp;
                    tp.x = pt["x"];
                    tp.y = pt["y"];
                    tp.z = pt["z"];
                    tp.yaw = pt["yaw"];
                    tp.kappa = pt["kappa"];
                    tp.s = pt["s"];
                    tp.dkappa = pt["dkappa"];
                    tp.ddkappa = pt["ddkappa"];
                    tp.x_derivative = pt["x_derivative"];
                    tp.y_derivative = pt["y_derivative"];
                    tp.speed = pt["speed"];
                    tp.a = pt["a"];
                    tp.relative_time = pt["relative_time"];
                    tp.da = pt["da"];
                    tp.angle = pt["angle"];
                    tp.d = pt["d"];
                    tp.type = pt["type"];
                    tp.direction = pt["direction"];
                    v.trajectory.emplace_back(tp);
                }
                // traj1_flag = 0;
                // traj2_flag = 0;
                // traj3_flag = 0;
                logger_->info("MQTT,Receive,Trajectory,{}", id);
            }
            //        if(msg->get_topic().find("traj/miningtruck/" + cfgID.TRUCK_ID_1) != string::npos){
            //        }
            //        if(msg->get_topic().find("traj/miningtruck/" + cfgID.TRUCK_ID_2) != string::npos){
            //        }
            //        if(msg->get_topic().find("traj/miningtruck/" + cfgID.TRUCK_ID_3) != string::npos){
            //        }



            if(msg->get_topic().find("behavior/miningtruck/" + cfgID.TRUCK_ID_1) != string::npos){
                behavior_id1 = msg_j["truck_id"];
                behavior_lane1 = msg_j["lane_id"];
                behavior_vel1 = msg_j["velocity"];
                behavior_direction1 = msg_j["plan_direction"];
                behavior_lane_pos1 = msg_j["lane_pos"];
                behavior_narrow1 = msg_j["narrow"];
                behavior_flag1 = 1;
            }

            if(msg->get_topic().find("behavior/miningtruck/" + cfgID.TRUCK_ID_2) != string::npos){
                behavior_id2 = msg_j["truck_id"];
                behavior_lane2 = msg_j["lane_id"];
                behavior_vel2 = msg_j["velocity"];
                behavior_direction2 = msg_j["plan_direction"];
                behavior_lane_pos2 = msg_j["lane_pos"];
                behavior_narrow2 = msg_j["narrow"];
                behavior_flag2 = 1;
            }

            if(msg->get_topic().find("behavior/miningtruck/" + cfgID.TRUCK_ID_3) != string::npos){
                behavior_id3 = msg_j["truck_id"];
                behavior_lane3 = msg_j["lane_id"];
                behavior_vel3 = msg_j["velocity"];
                behavior_direction3 = msg_j["plan_direction"];
                behavior_lane_pos3 = msg_j["lane_pos"];
                behavior_narrow3 = msg_j["narrow"];
                behavior_flag3 = 1;
            }

            if(msg->get_topic().find("behavior/miningtruck/" + cfgID.TRUCK_ID_4) != string::npos){
                behavior_id4 = msg_j["truck_id"];
                behavior_lane4 = msg_j["lane_id"];
                behavior_vel4 = msg_j["velocity"];
                behavior_direction4 = msg_j["plan_direction"];
                behavior_lane_pos4 = msg_j["lane_pos"];
                behavior_narrow4 = msg_j["narrow"];
                behavior_flag4 = 1;
            }

            if(msg->get_topic().find("behavior/miningtruck/" + cfgID.TRUCK_ID_5) != string::npos){
                behavior_id5 = msg_j["truck_id"];
                behavior_lane5 = msg_j["lane_id"];
                behavior_vel5 = msg_j["velocity"];
                behavior_direction5 = msg_j["plan_direction"];
                behavior_lane_pos5 = msg_j["lane_pos"];
                behavior_narrow5 = msg_j["narrow"];
                behavior_flag5 = 1;
            }

            if(msg->get_topic().find("behavior/miningtruck/" + cfgID.TRUCK_ID_6) != string::npos){
                behavior_id6 = msg_j["truck_id"];
                behavior_lane6 = msg_j["lane_id"];
                behavior_vel6 = msg_j["velocity"];
                behavior_direction6 = msg_j["plan_direction"];
                behavior_lane_pos6 = msg_j["lane_pos"];
                behavior_narrow6 = msg_j["narrow"];
                behavior_flag6 = 1;
            }

            if(msg->get_topic().find("behavior/miningtruck/" + cfgID.TRUCK_ID_7) != string::npos){
                behavior_id7 = msg_j["truck_id"];
                behavior_lane7 = msg_j["lane_id"];
                behavior_vel7 = msg_j["velocity"];
                behavior_direction7 = msg_j["plan_direction"];
                behavior_lane_pos7 = msg_j["lane_pos"];
                behavior_narrow7 = msg_j["narrow"];
                behavior_flag7 = 1;
            }

            if(msg->get_topic().find("behavior/miningtruck/" + cfgID.TRUCK_ID_8) != string::npos){
                behavior_id8 = msg_j["truck_id"];
                behavior_lane8 = msg_j["lane_id"];
                behavior_vel8 = msg_j["velocity"];
                behavior_direction8 = msg_j["plan_direction"];
                behavior_lane_pos8 = msg_j["lane_pos"];
                behavior_narrow8 = msg_j["narrow"];
                behavior_flag8 = 1;
            }

            if(msg->get_topic().find("behavior/miningtruck/" + cfgID.TRUCK_ID_9) != string::npos){
                behavior_id9 = msg_j["truck_id"];
                behavior_lane9 = msg_j["lane_id"];
                behavior_vel9 = msg_j["velocity"];
                behavior_direction9 = msg_j["plan_direction"];
                behavior_lane_pos9 = msg_j["lane_pos"];
                behavior_narrow9 = msg_j["narrow"];
                behavior_flag9 = 1;
            }

            if(msg->get_topic().find("pngFile/upload") != string::npos)
            {
                upload_path = msg_j["path"];
                upload_flag = 1;

                ROS_INFO("MQTT Receive upload.\n");
                logger_->info("MQTT,Receive,Upload");
            }

            if(msg->get_topic().find("backendreply/miningtruck/" + cfgID.CLIENT_ID) != string::npos)
            {
                backend_type = msg_j["type"];
                backend_msgID = msg_j.contains("msgID")&&msg_j["msgID"].is_string()&&!msg_j["msgID"].is_null()?static_cast<string>(msg_j["msgID"]):"";

                ROS_INFO("MQTT Receive Backend Reply.\n");
                logger_->info("MQTT,Receive,Backend Reply");
                //logger_->info("MQTT Receive Backend Reply.Type is {0}, msgID is {1}.",backend_type, backend_msgID);
            }

            //新增20250725 接收调度系统上传的路网文件
            if(msg->get_topic().find("upload/roadFile") != string::npos)
            {
                std::lock_guard<std::mutex> lk(map_key_mutex);
                road_key = msg_j.contains("key")&&msg_j["key"].is_string()&&!msg_j["key"].is_null()?static_cast<string>(msg_j["key"]):"";

                ROS_INFO("MQTT Receive map roadnet key file. road_key: [%s]", road_key.c_str());
                ROS_INFO("MQTT Receive map roadnet key file.\n");
                logger_->info("MQTT,Receive,Map Roadnet Key File");
                if (!road_key.empty()) road_key_flag = 1;
            }

            //新增20250725 接收调度系统上传的栅格文件
            if(msg->get_topic().find("upload/gridBoundaryFile") != string::npos)
            {
                std::lock_guard<std::mutex> lk(map_key_mutex);
                grid_key = msg_j.contains("key")&&msg_j["key"].is_string()&&!msg_j["key"].is_null()?static_cast<string>(msg_j["key"]):"";

                ROS_INFO("MQTT Receive map grid key file. grid_key: [%s]", grid_key.c_str());
                ROS_INFO("MQTT Receive map grid key file.\n");
                logger_->info("MQTT,Receive,Map Grid Key File");

                if (!grid_key.empty()) grid_key_flag = 1;
            }

            //新增20250820 故障停车并故障消失后，继续行驶
            if(msg->get_topic().find("continueDrive/miningtruck/" + cfgID.CLIENT_ID) != string::npos)
            {
                is_continue = msg_j["isContinue"];
                continue_taskID = msg_j.contains("taskID")&&msg_j["taskID"].is_string()&&!msg_j["taskID"].is_null()?static_cast<string>(msg_j["taskID"]):"";
                continue_msgID = msg_j.contains("msgID")&&msg_j["msgID"].is_string()&&!msg_j["msgID"].is_null()?static_cast<string>(msg_j["msgID"]):"";

                ROS_INFO("MQTT Receive is_continue.\n");
                logger_->info("MQTT,Receive,is Continue");

                is_continue_flag = 1;
            }

            //新增20250820 停车点停车
            if(msg->get_topic().find("parkPotpark/miningtruck/" + cfgID.CLIENT_ID) != string::npos)
            {
                park_taskID = msg_j.contains("taskID")&&msg_j["taskID"].is_string()&&!msg_j["taskID"].is_null()?static_cast<string>(msg_j["taskID"]):"";
                park_msgID = msg_j.contains("msgID")&&msg_j["msgID"].is_string()&&!msg_j["msgID"].is_null()?static_cast<string>(msg_j["msgID"]):"";
                /* ===== 新增：解析停车点坐标 ===== */
                if (msg_j.contains("parkPosition") && msg_j["parkPosition"].is_object())
                {
                    const auto& pos = msg_j["parkPosition"];
                    park_pos_x  = pos.contains("x")&&pos["x"].is_number()?pos["x"].get<double>():0.0;
                    park_pos_y  = pos.contains("y")&& pos["y"].is_number()?pos["y"].get<double>():0.0;
                    park_pos_heading = pos.contains("heading") && pos["heading"].is_number()?pos["heading"].get<double>():0.0;
                }
                ROS_INFO("MQTT Receive parkPotpark.\n");
                //logger_->info("MQTT,Receive,parkPotpark");
                logger_->info("MQTT,Receive,parkPotpark,taskID:{},msgID:{},"
                              "x:{},y:{},heading:{}",
                              park_taskID, park_msgID,
                              park_pos_x, park_pos_y, park_pos_heading);

                is_parkpotpark_flag = 1;
            }


            //新增20250820 发送实时跟车距离
            if(msg->get_topic().find("distance/miningtruck/" + cfgID.CLIENT_ID) != string::npos)
            {
                diatance_ID = msg_j.contains("ID")&&msg_j["ID"].is_string()&&!msg_j["ID"].is_null()?static_cast<string>(msg_j["ID"]):"";
                diatance_taskID = msg_j.contains("taskID")&&msg_j["taskID"].is_string()&&!msg_j["taskID"].is_null()?static_cast<string>(msg_j["taskID"]):"";
                distance_msgID = msg_j.contains("msgID")&&msg_j["msgID"].is_string()&&!msg_j["msgID"].is_null()?static_cast<string>(msg_j["msgID"]):"";
                //follow_distance = msg_j.contains("followDistance")&&msg_j["followDistance"].is_number_integer()&&!msg_j["followDistance"].is_null()?static_cast<int>(msg_j["followDistance"]):0;
                follow_distance = msg_j.contains("followDistance")&&msg_j["followDistance"].is_number()&&!msg_j["followDistance"].is_null()?static_cast<float>(msg_j["followDistance"]):0.0;

                ROS_INFO("MQTT Receive Follow Distance.\n");
                logger_->info("MQTT,Receive, Follow Distance");

                is_distance_flag = 1;
            }


            //新增20260820 发送是否强行超车信息
            if(msg->get_topic().find("overTaking/miningtruck/" + cfgID.CLIENT_ID) != string::npos)
            {
                overTaking_action = msg_j.contains("action")&&msg_j["action"].is_number_integer()&&!msg_j["action"].is_null()?static_cast<int>(msg_j["action"]):0;
                overTaking_serialNum = msg_j.contains("serialNum")&&msg_j["serialNum"].is_number_integer()&&!msg_j["serialNum"].is_null()?static_cast<int>(msg_j["serialNum"]):0;
                overTaking_taskID = msg_j.contains("taskID")&&msg_j["taskID"].is_string()&&!msg_j["taskID"].is_null()?static_cast<string>(msg_j["taskID"]):"";
                overTaking_msgID = msg_j.contains("msgID")&&msg_j["msgID"].is_string()&&!msg_j["msgID"].is_null()?static_cast<string>(msg_j["msgID"]):"";
                overTaking_timeStamp = msg_j.contains("timeStamp")&&msg_j["timeStamp"].is_number_integer()&&!msg_j["timeStamp"].is_null()?static_cast<int>(msg_j["timeStamp"]):0;

                ROS_INFO("MQTT Receive OverTaking.\n");
                logger_->info("MQTT,Receive,over Taking");

                is_overTaking_flag = 1;
            }

            //新增调度地图中指定障碍物
            if (msg->get_topic().find("paintobstacle/miningtruck/" + cfgID.CLIENT_ID) != string::npos) {
                 paint_obstacles.clear();
                 if (msg_j.contains("crossObstacle") && msg_j["crossObstacle"].is_array()) {
                     for (const auto& item : msg_j["crossObstacle"]) {
                         PaintObstacle obs;
                         obs.id = item.value("obstacleID", "");
                         if (item.contains("points") && item["points"].is_array()) {
                             for (const auto& pt : item["points"]) {
                                 PaintObstaclePoint p;
                                 p.x = pt.value("x", 0.0f);
                                 p.y = pt.value("y", 0.0f);
                                 obs.points.push_back(p);
                             }
                         }
                         paint_obstacles.push_back(obs);
                     }
                 }
                 is_paint_obstacle_flag = 1;
                 ROS_INFO("MQTT Receive Paint Obstacle.\n");
                 logger_->info("MQTT,Receive,Paint Obstacle");
             }




        } catch (const json::exception& exc) {
            ROS_INFO("JSON ERROR...\n");
            const std::string& topic = msg->get_topic();
            const std::string payload = msg->get_payload_str();
            ROS_ERROR("JSON ERROR on topic [%s]: %s", topic.c_str(), exc.what());
            ROS_ERROR("Raw payload: %s", payload.c_str());
            logger_->error("MQTT,Receive,Json Error");
            //cout<<"JSON error..."<<exc.what()<<endl;
        }
        //emit sendMsgToClient(msg);
    }

    bool restore_subscriptions() {
        try {
            cli_.subscribe(cfgTopic.TOPIC1, 2, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC2, 2, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC3, 2, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC4, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC5, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC6, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC7, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC8, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC9, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC10, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC11, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC12, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC13, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC14, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC15, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC16, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC17, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC18, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC19, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC20, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC21, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC22, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC23, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC24, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC25, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC26, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC27, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC28, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC29, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC30, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC31, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC32, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC33, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC34, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC35, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC36, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC37, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC38, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC39, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC40, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC41, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC42, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC43, 0, nullptr, subListener_);
            cli_.subscribe(cfgTopic.TOPIC44, 0, nullptr, subListener_);
        } catch (const std::bad_alloc& e) {
            std::cerr << "Memory allocation failed: " << e.what() << std::endl;
            return false;
        }
        return true;
    }

    void delivery_complete(mqtt::delivery_token_ptr token) override {
        std::cout << "Delivery is complete for token: " << token << std::endl;
    }

public:
    // 保护地图 key 及其标志位（MQTT 回调线程写、ROS 主线程读）
    std::mutex map_key_mutex;

    // callback(mqtt::async_client& cli, mqtt::connect_options& connOpts)
    //     : nretry_(0), cli_(cli), connOpts_(connOpts), subListener_("Subscription") {}
    //修改20250901
    callback(mqtt::async_client& cli, const mqtt::connect_options& connOpts)
        : nretry_(0), cli_(cli), connOpts_(connOpts), subListener_("Subscription") {}
    void add_subTopic(const std::string& TOPIC, int QOS){
        cli_.subscribe(TOPIC, QOS, nullptr, subListener_);
        //cout << "Subscribe TOPIC " << TOPIC <<endl;
    }

public:
    string task_token;

    // time_t task_time;
    string task_id;
    string msg_id;
    int state_type;
    int load_status;
    int auto_diving_detour_switch;
    int auto_parking_detourswitch;
    int per_switch;
    int action_number;
    vector<actionData> action_data;

    int command_action;
    string command_msgid;

    int switch_action;
    int detour_action;
    string detour_taskID;
    int detour_serial;
    string detour_msgid;
    int detour_timestamp;
    //    int unload_action;

//    int loadtask_action;
//    string loadtask_msgid;
//    string loadtask_taskid;
//    int loadtask_timestamp;
//    int loadtask_flag;

    string tempVel_id;
    string tempVel_taskId;
    string tempVel_msgID;
    int tempVel_isEnabled;
    int tempVel_limit;

    string light_id;
    string light_taskId;
    string light_msgID;
    int light_ctrl;

    int horn_isEnabled;
    string horn_msgID;
    string horn_taskId;

    int task_flag = 0;
    int command_flag = 0;
    int switch_flag = 0;
    int detour_flag = 0;
    //    int unload_flag = 0;
    int tempVel_flag = 0;
    int light_flag = 0;
    int horn_flag = 0;
    int grid_key_flag = 0;
    int road_key_flag = 0;

    int is_continue_flag = 0;
    int is_parkpotpark_flag = 0;

    string diatance_ID;
    string diatance_taskID;
    string distance_msgID;
    float follow_distance;
    int is_distance_flag = 0;

    int overTaking_action;//发送是否强行超车信息
    int overTaking_serialNum;
    string overTaking_taskID;
    string overTaking_msgID;
    int overTaking_timeStamp;
    int is_overTaking_flag = 0;

    int is_paint_obstacle_flag = 0;//调度系统指定障碍物
    std::vector<PaintObstacle> paint_obstacles;

    float truck1_pos[4];
    float truck1_acc[3];
    float truck1_vel;
    float truck1_cur;
    int truck1_flag = 0;
    int truck1_direction = 0;
    int truck1_serial = 0;

    float truck2_pos[4];
    float truck2_acc[3];
    float truck2_vel;
    float truck2_cur;
    int truck2_flag = 0;
    int truck2_direction = 0;
    int truck2_serial = 0;

    float truck3_pos[4];
    float truck3_acc[3];
    float truck3_vel;
    float truck3_cur;
    int truck3_flag = 0;
    int truck3_direction = 0;
    int truck3_serial = 0;

    float truck4_pos[4];
    float truck4_acc[3];
    float truck4_vel;
    float truck4_cur;
    int truck4_flag = 0;
    int truck4_direction = 0;
    int truck4_serial = 0;

    float truck5_pos[4];
    float truck5_acc[3];
    float truck5_vel;
    float truck5_cur;
    int truck5_flag = 0;
    int truck5_direction = 0;
    int truck5_serial = 0;

    float truck6_pos[4];
    float truck6_acc[3];
    float truck6_vel;
    float truck6_cur;
    int truck6_flag = 0;
    int truck6_direction = 0;
    int truck6_serial = 0;

    float truck7_pos[4];
    float truck7_acc[3];
    float truck7_vel;
    float truck7_cur;
    int truck7_flag = 0;
    int truck7_direction = 0;
    int truck7_serial = 0;

    float truck8_pos[4];
    float truck8_acc[3];
    float truck8_vel;
    float truck8_cur;
    int truck8_flag = 0;
    int truck8_direction = 0;
    int truck8_serial = 0;

    float truck9_pos[4];
    float truck9_acc[3];
    float truck9_vel;
    float truck9_cur;
    int truck9_flag = 0;
    int truck9_direction = 0;
    int truck9_serial = 0;

    float digger1_pos[4];
    int digger1_flag = 0;

    float digger2_pos[4];
    int digger2_flag = 0;
    //定义接收建图车GPS数据的变量
    float vision_pos[4];
    float vision_acc[3];
    float vision_vel;
    float vision_pitch;
    float vision_roll;
    int vision_gps_status;
    int visionvehicle_flag = 0;

    int traj1_flag = 0;
    int traj2_flag = 0;
    int traj3_flag = 0;
    int traj4_flag = 0;
    int traj5_flag = 0;
    int traj6_flag = 0;
    int traj7_flag = 0;
    int traj8_flag = 0;
    int traj9_flag = 0;
    int traj_sync_flags = 0;//侦同步变量， 位标记：bit0=truck1, bit1=truck2, bit2=truck3
    ros::Time last_traj_time[9];  // 0: truck1, 1: truck2, 2: truck3

    string upload_path;
    int upload_flag = 0;

    string behavior_id1;
    string behavior_lane1;
    float behavior_vel1 = 0.0;
    int behavior_direction1 = 0;
    float behavior_lane_pos1 = 0.0;
    int behavior_narrow1 = 0;
    int behavior_flag1 = 0;

    string behavior_id2;
    string behavior_lane2;
    float behavior_vel2 = 0.0;
    int behavior_direction2 = 0;
    float behavior_lane_pos2 = 0.0;
    int behavior_narrow2 = 0;
    int behavior_flag2 = 0;

    string behavior_id3;
    string behavior_lane3;
    float behavior_vel3 = 0.0;
    int behavior_direction3 = 0;
    float behavior_lane_pos3 = 0.0;
    int behavior_narrow3 = 0;
    int behavior_flag3 = 0;

    string behavior_id4;
    string behavior_lane4;
    float behavior_vel4 = 0.0;
    int behavior_direction4 = 0;
    float behavior_lane_pos4 = 0.0;
    int behavior_narrow4 = 0;
    int behavior_flag4 = 0;

    string behavior_id5;
    string behavior_lane5;
    float behavior_vel5 = 0.0;
    int behavior_direction5 = 0;
    float behavior_lane_pos5 = 0.0;
    int behavior_narrow5 = 0;
    int behavior_flag5 = 0;

    string behavior_id6;
    string behavior_lane6;
    float behavior_vel6 = 0.0;
    int behavior_direction6 = 0;
    float behavior_lane_pos6 = 0.0;
    int behavior_narrow6 = 0;
    int behavior_flag6 = 0;

    string behavior_id7;
    string behavior_lane7;
    float behavior_vel7 = 0.0;
    int behavior_direction7 = 0;
    float behavior_lane_pos7 = 0.0;
    int behavior_narrow7 = 0;
    int behavior_flag7 = 0;

    string behavior_id8;
    string behavior_lane8;
    float behavior_vel8 = 0.0;
    int behavior_direction8 = 0;
    float behavior_lane_pos8 = 0.0;
    int behavior_narrow8 = 0;
    int behavior_flag8 = 0;

    string behavior_id9;
    string behavior_lane9;
    float behavior_vel9 = 0.0;
    int behavior_direction9 = 0;
    float behavior_lane_pos9 = 0.0;
    int behavior_narrow9 = 0;
    int behavior_flag9 = 0;

    int backend_type = 0;
    string backend_msgID = "";

    string road_key;
    string grid_key;

    int is_continue;
    string continue_taskID;
    string continue_msgID;

    string park_taskID;
    string park_msgID;
    double park_pos_x = 0.0;
    double park_pos_y = 0.0;
    double park_pos_heading = 0.0;


};


//////////////////////////////////////////////////////
///  The mqtt_client class////////////////////////////
//////////////////////////////////////////////////////
///    用于管理 MQTT 客户端的连接、发布消息和断开连接。
class mqtt_client: public QObject
{
    Q_OBJECT
public:
    //mqtt_client(string address);
    mqtt_client();
    void mqtt_connect(string address);
    void mqtt_pub();
    void mqtt_pub(const std::string& TOPIC, int QOS, const std::string& PAYLOAD);
    void mqtt_disconnect();
    mqtt::async_client* client;
private:
    //mqtt::async_client* client;
    //mqtt::connect_options* connOpts;
    //  static configData cfgID;
    //  static topicData  cfgTopic;
public:
    callback* cb;
    static void LoadConfig();

    map<string, int> subTopicMap;   //订阅topic，std::map容器的实例，存储了需要订阅的主题及其对应的QoS级别。

    std::shared_ptr<spdlog::logger> my_logger = spdlog::get("csv_logger");

public slots:
    void resolvePubData(mqtt::const_message_ptr msg);

    void mqtt_sub();

signals:
    void mqtt_senddata(mqtt::const_message_ptr msg);



};

#endif // MQTT_CLIENT_H
