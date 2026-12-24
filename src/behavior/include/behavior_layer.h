#ifndef BEHAVIOR_LAYER_H
#define BEHAVIOR_LAYER_H

#include <ros/ros.h>
#include <vector>
#include <mutex>

#include "struct_list.h"
#include <behavior/BehaviorInfo.h>
#include <behavior/Comm.h>
#include <behavior/ObjectInfo.h>
#include <vehicle_plan/Plan_2_mqtt.h>

#include <spdlog/spdlog.h>
#include <spdlog/sinks/basic_file_sink.h>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <fstream>

class BehaviorLayer
{
    BehaviorLayer();
    ~BehaviorLayer();
    BehaviorLayer(const BehaviorLayer &rBehaviorLayer) = delete;
    BehaviorLayer &operator=(const BehaviorLayer &rBehaviorLayer) = delete;
public:

    static BehaviorLayer *GetInstance();
    void Action();
    void AliveComm(int number);

private:
    void UpdateBehavior();
    void UpdateDistance();
    void UpdateDirection();
    void UpdateCommand();
    void RosInit();
    void LogInit();
    void LogRecord();

    void EgoInfoCallBack(const vehicle_plan::Plan_2_mqtt::ConstPtr &msg);

    void Object1InfoCallBack(const behavior::ObjectInfo::ConstPtr &msg);
    void Object2InfoCallBack(const behavior::ObjectInfo::ConstPtr &msg);
    void Object3InfoCallBack(const behavior::ObjectInfo::ConstPtr &msg);

    bool isDirection(const std::string& str);
    static bool ComparePositiveDistance(const ObjectInfo& a, const ObjectInfo& b);
    static bool CompareNegativeDistance(const ObjectInfo& a, const ObjectInfo& b);
    int GetID(const std::string& str);
    int GetLane(const std::string& str);

    int isNarrowRoad(const std::vector<NarrowRoad>& narrows, const int lane_id, const float lane_pos);
    bool isNarrowOccupied();
    float CalculatePosition(const int direction, const float distance, const string lane);
    void CalculateDistance();
    void UpdateNarrowOccupancy();
    bool isOrdinaryMeet();
    bool isNarrowMeet();
private:
    static BehaviorLayer *m_pInstance;
    static std::mutex mtx;

    ros::NodeHandle nh;

    //订阅自车的信息
    ros::Subscriber ego_info_sub;

    //订阅其余3车的目标信息
    ros::Subscriber object1_info_sub;
    ros::Subscriber object2_info_sub;
    ros::Subscriber object3_info_sub;

    ros::Publisher command_pub;
    ros::Publisher alive_comm_pub;

    ObjectInfo object1{};
    ObjectInfo object2{};
    ObjectInfo object3{};

    EgoInfo ego{};

//    std::vector<ObjectInfo> objects = {object1, object2, object3};
    std::vector<ObjectInfo> objects{};
    std::vector<ObjectInfo> direction0{};     //栅格
    std::vector<ObjectInfo> direction1{};     //方向上坡+距离正
    std::vector<ObjectInfo> direction2{};     //方向上坡+距离负
    std::vector<ObjectInfo> direction3{};     //方向下坡+距离正
    std::vector<ObjectInfo> direction4{};     //方向下坡+距离负

//    std::vector<ObjectInfo> positiveDistance{};     //距离为正
//    std::vector<ObjectInfo> negativeDistance{};     //距离为负

    const std::vector<NarrowRoad> up_narrows = {
        {1,4,{163.366,332.533}},
        {2,6,{764.540,892.419}},
        {3,2,{2122.044,2284.946}},
        {4,5,{1422.329,1677.248}},
        {5,5,{1878.938,2044.578}},
    };

    const std::vector<NarrowRoad> down_narrows = {

        {1,4,{3011.193,3174.370}},
        {2,6,{2454.514,2578.720}},
        {3,2,{1054.466,1235.240}},
        {4,5,{1677.370,1928.597}},
        {5,5,{1312.324,1477.238}},
    };

    const std::vector<LaneInterval> lane_intervals = {
        {0,0.0,3174.82},
        {1,2287.46,0.0},
        {2,2121.17,1053.12},
        {3,333.20,2579.22},
        {4,163.11,3010.56},
        {5,892.89,1235.91},
        {6,764.31,2454.08},
        {7,3346.18,0.0},
    };

    Scenario behavior = Scenario::CRUISE;
    bool egoDriveNarrow = false;    //自车在窄路行驶标志位 true-在窄路行驶，false-未在窄路行驶

    const int distanceFollow = 50;
    const int distanceStop = 30;
    const int distanceMeet = 50;
    const int distancePass = -10;

    const float totalDistance = 3346.18;
    //const float interval = 0.2;

    behavior::BehaviorInfo behaviorMsg;
    behavior::Comm  CommMsg;

    int frontTruckID = 0;
    float frontTruckVel = 0.0;

    std::shared_ptr<spdlog::logger> logger;
};




#endif // BEHAVIOR_LAYER_H
