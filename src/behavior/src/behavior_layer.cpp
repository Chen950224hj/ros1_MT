#include "behavior_layer.h"

BehaviorLayer *BehaviorLayer::m_pInstance = nullptr;
std::mutex BehaviorLayer::mtx;

BehaviorLayer::BehaviorLayer()
{
    RosInit();
    LogInit();
}

BehaviorLayer::~BehaviorLayer()
{

}

BehaviorLayer *BehaviorLayer::GetInstance()
{
    if (nullptr == m_pInstance)
    {
        std::lock_guard<std::mutex> lock(mtx);
        if (nullptr == m_pInstance)
        {
            m_pInstance = new BehaviorLayer();
        }
    }
    return m_pInstance;
}

void BehaviorLayer::Action()
{
    //std::cout << "Action\n" << std::endl;
    //UpdateDirection();
    CalculateDistance();
    UpdateDistance();
    UpdateNarrowOccupancy();
    UpdateBehavior();
    UpdateCommand();
    LogRecord();
}

void BehaviorLayer::RosInit()
{
    //获取自车信息
    ego_info_sub = nh.subscribe<vehicle_plan::Plan_2_mqtt>("/plan_info_mqtt", 1000, &BehaviorLayer::EgoInfoCallBack, this);

    //获取其余3车的目标信息
    object1_info_sub = nh.subscribe<behavior::ObjectInfo>("object1_info", 1000, &BehaviorLayer::Object1InfoCallBack, this);
    object2_info_sub = nh.subscribe<behavior::ObjectInfo>("object2_info", 1000, &BehaviorLayer::Object2InfoCallBack, this);
    object3_info_sub = nh.subscribe<behavior::ObjectInfo>("object3_info", 1000, &BehaviorLayer::Object3InfoCallBack, this);

    command_pub = nh.advertise<behavior::BehaviorInfo>("behavior_info", 1);
    alive_comm_pub = nh.advertise<behavior::Comm>("behavior_comm", 1);
}

void BehaviorLayer::UpdateBehavior()
{
    if(isNarrowMeet())
    {
        behavior == Scenario::STOP;
    }

    if(behavior == Scenario::CRUISE)
    {
        if(ego.direction == 1)      //方向上坡
        {
            if(direction1.size() > 0 && direction1[0].distance < distanceFollow && direction1[0].distance >= distanceStop)
            {
                behavior = Scenario::LANE_FOLLOW;
            }
            else if(direction1.size() > 0 && direction1[0].distance < distanceStop)
            {
                behavior = Scenario::STOP;
            }
//                    else if(direction3.size() > 0 && direction3[0].distance < distanceMeet && direction3[0].distance > distancePass)
//                    {
//                        behavior = Scenario::MEET;
//                    }
            else
            {
                behavior = Scenario::CRUISE;
            }
        }
        else if(ego.direction == 2)     //方向下坡
        {
            if(direction4.size() > 0 && -(direction4[0].distance) < distanceFollow && -(direction4[0].distance) >= distanceStop)
            {
                behavior = Scenario::LANE_FOLLOW;
            }
            else if(direction4.size() > 0 && -(direction4[0].distance) < distanceStop)
            {
                behavior = Scenario::STOP;
            }
//                    else if(direction1.size() > 0 && direction1[0].distance < distanceMeet && direction1[0].distance > distancePass)
//                    {
//                        behavior = Scenario::MEET;
//                    }
            else
            {
                behavior = Scenario::CRUISE;
            }
        }
        else
        {
            behavior = Scenario::CRUISE;
        }
    }
    else if(behavior == Scenario::LANE_FOLLOW)
    {
        if(ego.direction == 1)
        {
            if(direction1.size() > 0 && direction1[0].distance < distanceFollow && direction1[0].distance >= distanceStop)
            {
                behavior = Scenario::LANE_FOLLOW;
            }
            else if(direction1.size() > 0 && direction1[0].distance < distanceStop)
            {
                behavior = Scenario::STOP;
            }
            else
            {
                behavior = Scenario::CRUISE;
            }
        }
        else if(ego.direction == 2)
        {
            if(direction4.size() > 0 && -(direction4[0].distance) < distanceFollow && -(direction4[0].distance) >= distanceStop)
            {
                behavior = Scenario::LANE_FOLLOW;
            }
            else if(direction4.size() > 0 && -(direction4[0].distance) < distanceStop)
            {
                behavior = Scenario::STOP;
            }
            else
            {
                behavior = Scenario::CRUISE;
            }
        }
        else
        {
            behavior = Scenario::CRUISE;
        }
    }
//            else if(behavior == Scenario::MEET)
//            {

//            }
    else if(behavior == Scenario::OVERTAKE)
    {

    }
    else if(behavior == Scenario::DETOUR)
    {

    }
    else if(behavior == Scenario::STOP)
    {
        if(ego.direction == 1)      //方向上坡
        {
            if(direction1.size() > 0 && direction1[0].distance < distanceFollow && direction1[0].distance > distanceStop)
            {
                behavior = Scenario::LANE_FOLLOW;
            }
            else if(direction1.size() > 0 && direction1[0].distance < distanceStop)
            {
                behavior = Scenario::STOP;
            }
            else
            {
                behavior = Scenario::CRUISE;
            }
        }
        else if(ego.direction == 2)
        {
            if(direction4.size() > 0 && -(direction4[0].distance) < distanceFollow && -(direction4[0].distance) > distanceStop)
            {
                behavior = Scenario::LANE_FOLLOW;
            }
            else if(direction4.size() > 0 && -(direction4[0].distance) < distanceStop)
            {
                behavior = Scenario::STOP;
            }
            else
            {
                behavior = Scenario::CRUISE;
            }
        }
        else
        {
            behavior = Scenario::CRUISE;
        }
    }
}

void BehaviorLayer::UpdateDistance()
{
    objects.clear();
//    positiveDistance.clear();
//    negativeDistance.clear();

    direction0.clear();
    direction1.clear();
    direction2.clear();
    direction3.clear();
    direction4.clear();

    objects.push_back(object1);
    objects.push_back(object2);
    objects.push_back(object3);

//    for(const auto& object : objects)
//    {
//        if(object.distance >= 0) positiveDistance.push_back(object);
//        else if(object.distance < 0) negativeDistance.push_back(object);
//    }

//    std::sort(positiveDistance.begin(), positiveDistance.end(), CompareDistance);
//    std::sort(negativeDistance.begin(), negativeDistance.end(), CompareDistance);

    for(const auto& object : objects)
    {
        if(object.direction == 0) direction0.push_back(object);
        else if(object.direction == 1 && object.distance > 0) direction1.push_back(object);
        else if(object.direction == 1 && object.distance < 0) direction2.push_back(object);
        else if(object.direction == 2 && object.distance > 0) direction3.push_back(object);
        else if(object.direction == 2 && object.distance < 0) direction4.push_back(object);
    }

    //更新上坡且距离为正车辆数组
    std::sort(direction1.begin(), direction1.end(), ComparePositiveDistance);
    //更新上坡且距离为负车辆数组
    std::sort(direction1.begin(), direction1.end(), CompareNegativeDistance);
    //更新下坡且距离为正车辆数组
    std::sort(direction3.begin(), direction3.end(), CompareNegativeDistance);
    //更新下坡且距离为负车辆数组
    std::sort(direction4.begin(), direction4.end(), CompareNegativeDistance);

    if(ego.direction == 1)
    {
        if(direction1.size() == 0)
        {
            frontTruckID = 0;
        }
        else
        {
            frontTruckID = GetID(direction1[0].objectID);
//            frontTruckVel = direction1[0].velocity;
        }
    }
    else if(ego.direction == 2)
    {
        if(direction4.size() == 0)
        {
            frontTruckID = 0;
        }
        else
        {
            frontTruckID = GetID(direction4[0].objectID);
//            frontTruckVel = direction3[0].velocity;
        }
    }

}

void BehaviorLayer::UpdateDirection()
{
    if(ego.planMode == 0)   //路网规划
    {
        if(isDirection(ego.laneID))
        {
            ego.direction = 1;
        }
        else
        {
            ego.direction = 2;
        }

        if(isDirection(object1.laneID))
        {
            object1.direction = 1;
        }
        else
        {
            object1.direction = 2;
        }

        if(isDirection(object2.laneID))
        {
            object2.direction = 1;
        }
        else
        {
            object2.direction = 2;
        }

        if(isDirection(object3.laneID))
        {
            object3.direction = 1;
        }
        else
        {
            object3.direction = 2;
        }
    }
    else
    {
        ego.direction = 0;
        object1.direction = 0;
        object2.direction = 0;
        object3.direction = 0;
    }
}

void BehaviorLayer::UpdateCommand()
{
    if(behavior == Scenario::CRUISE)
    {
        behaviorMsg.behavior = 0;
        if(isOrdinaryMeet())
        {
//            behaviorMsg.acc_limit = 10*0.5;
            behaviorMsg.behavior = 2;
            behaviorMsg.vel_limit = 30*0.7;

        }
        else
        {
//            behaviorMsg.acc_limit = 10;
            behaviorMsg.vel_limit = 30;
        }

    }
    else if(behavior == Scenario::LANE_FOLLOW)
    {
        behaviorMsg.behavior = 1;
        if(isOrdinaryMeet())
        {
//            behaviorMsg.acc_limit = objects[frontTruckID - 1].acceleration * 0.5;
            behaviorMsg.vel_limit = objects[frontTruckID - 1].velocity * 3.6 * 0.5;
        }
        else
        {
//            behaviorMsg.acc_limit = objects[frontTruckID - 1].acceleration;
            behaviorMsg.vel_limit = objects[frontTruckID - 1].velocity * 3.6;
        }

//        if(behaviorMsg.vel_limit - 0.1 < 0)
//        {
//            behaviorMsg.vel_limit = 0;
//        }

    }
//            else if(behavior == 2)
//            {

//            }
    else if(behavior == Scenario::OVERTAKE)
    {
        behaviorMsg.behavior = 3;
    }
    else if(behavior == Scenario::DETOUR)
    {
        behaviorMsg.behavior = 4;
    }
    else if(behavior == Scenario::STOP)
    {
        behaviorMsg.behavior = 5;
//        behaviorMsg.acc_limit = 0;
        behaviorMsg.vel_limit = 0;
    }
    behaviorMsg.narrow = ego.narrow;
    command_pub.publish(behaviorMsg);
}

bool BehaviorLayer::isDirection(const std::string& str)
{
   //判断路段方向，true为上坡
    if(str == "")
    {
        //std::cout << "The Direction is empty." << std::endl;
        return 0;
    }
    else
    {
        size_t underscorePos = str.find('_');
    //           if(dashPos == std::string::npos || dashPos == str.length() - 1)
    //           {
    //               return false;
    //           }
       char nextChar = str[underscorePos + 1];
       return nextChar == '-';
    }
}

bool BehaviorLayer::ComparePositiveDistance(const ObjectInfo &a, const ObjectInfo &b)
{
    //a小于b，返回true
    return a.distance - b.distance < 0;
}

bool BehaviorLayer::CompareNegativeDistance(const ObjectInfo &a, const ObjectInfo &b)
{
    //a大于b,返回true
    return a.distance - b.distance > 0;
}


int BehaviorLayer::GetID(const std::string &str)
{
    if(str == "")
    {
        //std::cout << "The ID is empty." << std::endl;
        return 0;
    }
    else
    {
        size_t zeroPos = str.find('0');
        if(zeroPos != string::npos)
        {
            string numberStr = str.substr(zeroPos + 1);
            try {
                int number = std::stoi(numberStr);
                return number;
            } catch (const std::invalid_argument& e) {
                std::cout << "Invalid argument: " << e.what() << std::endl;
                return 0;
            } catch (const std::out_of_range& e) {
                std::cout << "Out of range: " << e.what() << std::endl;
                return 0;
            }
        } else {
            std::cout << "The string does not contain '0'." << std::endl;
            return 0;
        }
    }

}

int BehaviorLayer::isNarrowRoad(const std::vector<NarrowRoad> &narrows, const int lane_id, const float lane_pos )
{
    for(const auto& narrow : narrows){
        if(lane_id == narrow.lane_id)
        {
            if(lane_pos >= narrow.range.first && lane_pos <= narrow.range.second)
            {
                return narrow.sn;
            }
        }
    }
    return 0;
}

bool BehaviorLayer::isNarrowOccupied()  //自车当前窄路是否占用
{
    if(ego.narrow == 0)
    {
        return false;
    }
    else
    {
        if(ego.direction == 1)
        {
            for(const auto& object : objects)
            {
                if(object.direction == 2 && object.narrow == ego.narrow)
                {
                    return true;
                }
            }
        }
        else if(ego.direction == 2)
        {
            for(const auto& object : objects)
            {
                if(object.direction == 1 && object.narrow == ego.narrow)
                {
                    return true;
                }
            }
        }
        return false;
    }
}

float BehaviorLayer::CalculatePosition(const int direction, const float distance, const string lane)
{
    float position = 0.0;
    int lane_id = GetLane(lane);
    LaneInterval interval = {};

    if(lane_id >= 0 && lane_id < lane_intervals.size())
    {
        interval = lane_intervals[lane_id];
    }
    else
    {
        return -100.0;
    }

    if(direction == 0)
    {
        return 0.0;
    }
    else if(direction == 3)     //卸载区
    {
        return totalDistance;
    }
    else if(direction == 1)     //上坡
    {   
        position = distance + interval.lengthUp;
        return position;
    }
    else if(direction == 2)     //下坡
    {
        position = totalDistance - (distance + interval.lengthDown);
        return position;
    }

    return -100.0;
}

void BehaviorLayer::CalculateDistance()
{
    ego.pos = CalculatePosition(ego.direction, ego.lanePos, ego.laneID);
    object1.pos = CalculatePosition(object1.direction, object1.lanePos, object1.laneID);
    object2.pos = CalculatePosition(object2.direction, object2.lanePos, object2.laneID);
    object3.pos = CalculatePosition(object3.direction, object3.lanePos, object3.laneID);

    object1.distance = object1.pos - ego.pos;
    object2.distance = object2.pos - ego.pos;
    object3.distance = object3.pos - ego.pos;
}

void BehaviorLayer::UpdateNarrowOccupancy()
{
    int ego_lane, object_lane;
    ego_lane = GetLane(ego.laneID);

    if(ego.direction == 1)
    {
        ego.narrow = isNarrowRoad(up_narrows, ego_lane, ego.lanePos);
    }
    else if(ego.direction == 2)
    {
        ego.narrow = isNarrowRoad(down_narrows, ego_lane, ego.lanePos);
    }
    else
    {
        ego.narrow = 0;
    }

    for(auto& object : objects)
    {
        object_lane = GetLane(object.laneID);
        if(object.direction == 1)
        {
            object.narrow = isNarrowRoad(up_narrows, object_lane, object.lanePos);
        }
        else if(object.direction == 2)
        {
            object.narrow = isNarrowRoad(down_narrows, object_lane, object.lanePos);
        }
        else
        {
            object.narrow = 0;
        }
    }
}

bool BehaviorLayer::isOrdinaryMeet()
{
    if(ego.direction == 1)
    {
        if(direction3.size() > 0 && direction3[0].distance < distanceMeet)
        {
            return true;
        }
        else
        {
            return false;
        }
    }
    else if(ego.direction == 2)
    {
        if(direction2.size() > 0 && -(direction2[0].distance) < distanceMeet)
        {
            return true;
        }
        else
        {
            return false;
        }
    }
    else
    {
        return false;
    }
}

bool BehaviorLayer::isNarrowMeet()
{
    if(ego.direction == 1)
    {
        if(ego.narrow == 0) //未处于窄路路段
        {
            return false;
        }
        else                //处于窄路路段
        {
            if(!egoDriveNarrow)      //自车未占用窄路
            {
                for(const auto& object : objects)
                {
                    if(object.direction == 2 && object.narrow == ego.narrow)
                    {
                        return true;
                    }
                }
                egoDriveNarrow = true;
                return false;
            }
            else                    //自车已占用窄路，则继续行驶即可
            {
                egoDriveNarrow = true;
                return false;
            }
        }
    }
    else if(ego.direction == 2)
    {
        if(ego.narrow == 0) //未处于窄路路段
        {
            egoDriveNarrow = false;
            return false;
        }
        else                //处于窄路路段
        {
            if(!egoDriveNarrow)      //自车未占用窄路
            {
                for(const auto& object : objects)
                {
                    if(object.direction == 1 && object.narrow == ego.narrow)
                    {
                        egoDriveNarrow = false;
                        return true;
                    }
                }
                egoDriveNarrow = true;
                return false;
            }
            else                    //自车已占用窄路，则继续行驶即可
            {
                egoDriveNarrow = true;
                return false;
            }
        }
    }
    else
    {
        egoDriveNarrow = false;
        return false;
    }
}

void BehaviorLayer::Object1InfoCallBack(const behavior::ObjectInfo::ConstPtr &msg)
{
    object1.objectID = msg->object_id;
    object1.laneID = msg->lane_id;
//    object1.distance = msg->distance;
    object1.velocity = msg->velocity;
    object1.direction = msg->direction;
    object1.lanePos = msg->lane_pos;
    object1.narrow = msg->narrow;
//    object1.position[0] = msg->position[0];
//    object1.position[1] = msg->position[1];
//    object1.position[2] = msg->position[2];
//    object1.acceleration = msg->acceleration;
//    object1.scenario = msg->scenario;
//    object1.task = msg->task;
}

void BehaviorLayer::Object2InfoCallBack(const behavior::ObjectInfo::ConstPtr &msg)
{
    object2.objectID = msg->object_id;
    object2.laneID = msg->lane_id;
//    object2.distance = msg->distance;
    object2.velocity = msg->velocity;
    object2.direction = msg->direction;
    object2.lanePos = msg->lane_pos;
    object2.narrow = msg->narrow;

//    object2.position[0] = msg->position[0];
//    object2.position[1] = msg->position[1];
//    object2.position[2] = msg->position[2];
//    object2.acceleration = msg->acceleration;
//    object2.scenario = msg->scenario;
//    object2.task = msg->task;
}

void BehaviorLayer::Object3InfoCallBack(const behavior::ObjectInfo::ConstPtr &msg)
{
    object3.objectID = msg->object_id;
    object3.laneID = msg->lane_id;
//    object3.distance = msg->distance;
    object3.velocity = msg->velocity;
    object3.direction = msg->direction;
    object3.lanePos = msg->lane_pos;
    object3.narrow = msg->narrow;
//    object3.position[0] = msg->position[0];
//    object3.position[1] = msg->position[1];
//    object3.position[2] = msg->position[2];
//    object3.acceleration = msg->acceleration;
//    object3.scenario = msg->scenario;
//    object3.task = msg->task;
}

void BehaviorLayer::AliveComm(int number)
{
    try{
        CommMsg.heart_beat = number;
        //CommMsg.connection = connect_success;

        alive_comm_pub.publish(CommMsg);

    }
    catch(const std::invalid_argument& e){
        ROS_INFO("ROS PUBLISH Comm Msg ERROR...\n");
        //cout<<"ROS PUBLISH ERROR..."<<e.what()<<endl;
    }
}

void BehaviorLayer::LogInit()
{
    std::time_t now = std::time(nullptr);
    std::tm* ptm = std::localtime(&now);

    // 创建一个包含日期和时间的文件名
    std::stringstream ss;
    ss << std::put_time(ptm, "%Y-%m-%d_%H-%M-%S");
    std::string filename = std::string(get_current_dir_name()) + "/logs/behavior/" + "log_" + ss.str() + ".csv";

    spdlog::set_level(spdlog::level::info);
    spdlog::flush_every(std::chrono::seconds(30));
    // 创建一个spdlog的logger，输出到CSV文件
    logger = spdlog::basic_logger_mt("csv_logger", filename);
    // 设置日志格式，使其符合CSV格式
    logger->set_pattern("%Y-%m-%d %H:%M:%S,%L,%v");

    std::ofstream logFile(filename);
    if(logFile.is_open())
    {
        logFile << "Time,Level,Behavior,VelLmt,EgoPos,EgoDir,EgoVel,EgoLane,EgoNarrow,FrontTruckID,Obj1Distance,Obj1Pos,Obj1Dir,Obj1Vel,Obj1Lane,Obj1Narrow,Obj2Distance,Obj2Pos,Obj2Dir,Obj2Vel,Obj2Lane,Obj2Narrow,Obj3Distance,Obj3Pos,Obj3Dir,Obj3Vel,Obj3Lane,Obj3Narrow" << std::endl;
        logFile.close();
    }
}

void BehaviorLayer::LogRecord()
{
    logger->info("{0},{1},{2},{3},{4},{5},{6},{7},{8},{9},{10},{11},{12},{13},{14},{15},{16},{17},{18},{19},{20},{21},{22},{23},{24},{25}", behaviorMsg.behavior, behaviorMsg.vel_limit, ego.pos, ego.direction, ego.velocity, ego.laneID, ego.narrow, frontTruckID,  object1.distance, object1.pos, object1.direction, object1.velocity, object1.laneID, object1.narrow, object2.distance, object2.pos, object2.direction, object2.velocity, object2.laneID, object2.narrow, object3.distance, object3.pos, object3.direction, object3.velocity, object3.laneID, object3.narrow);
}

int BehaviorLayer::GetLane(const std::string &str)
{
    std::istringstream iss(str);
    int interval, direction;
    char underscore = '_';
    iss >> interval >> underscore >> direction;

    if(iss)
    {
        return interval;
    }
    else
    {
        return -1;
    }

}

void BehaviorLayer::EgoInfoCallBack(const vehicle_plan::Plan_2_mqtt::ConstPtr &msg)
{
    ego.laneID = msg->current_road;
    ego.velocity = msg->current_v;
    ego.direction = msg->direction;
    ego.lanePos = msg->dis2current_road_start;
}
