#ifndef STRUCT_LIST_H
#define STRUCT_LIST_H

#include <string>

using namespace std;

struct EgoInfo
{
    string laneID;
    float velocity;
    //float acceleration;
    //float position[3];
    //float deviation;
    int direction;  //0-装载区，1-上坡，2-下坡， 3-卸载区
    int planMode;   //0-路网，1-栅格
    //int serial;
    //float interval;
    float pos;      //狭义位置
    int narrow;     //当前所处窄路路段,1~5
    float lanePos;
    //int task;
};

struct FollowInfo
{
    string objectID;
    float objectDistance;
    float targetVel;
};

struct ObjectInfo
{
    string objectID;
    string laneID;
    float distance;     //与自车的相对距离
    //float deviation;    //横向偏移
    float velocity;
    //float position[3];
    //float acceleration;
    //int scenario;
    //int task;
    int direction; //0-装载区，1-上坡，2-下坡， 3-卸载区
    //int serial;
    //float interval;
    float pos;      //狭义位置
    int narrow;
    float lanePos;//距离当前路段起点的距离
};

enum struct Scenario
{
    CRUISE = 0,         //正常巡航
    LANE_FOLLOW = 1,    //跟车
    //MEET = 2,           //会车
    OVERTAKE = 3,      //超车
    DETOUR = 4,          //绕障
    STOP = 5,           //停车
};

enum struct Direction
{
    UP = 0,             //上坡
    DOWN = 1,           //下坡
    LOAD = 2,           //装载区
    UNLOAD = 3,         //卸载区
};

struct NarrowRoad
{
    int sn;         //1~5
    int lane_id;
//    int direction;
    std::pair<float, float> range;  //距离区间
};

struct LaneInterval
{
    int id;
    double lengthUp;    //距离装载区的拼接距离
    double lengthDown;  //距离卸载区的拼接距离
};



#endif // STRUCT_LIST_H
