#include <ros/ros.h>
#include "behavior_layer.h"
const char* version = "\n---------------------\nZL-DQ-KK-ZT115G-000-behavior-1.0\n---------------------\n\n";
int heart_beat;

void *ThreadAlive(void *arg)
{
    ros::Rate loop_rate(2);
    while(ros::ok())
    {
        heart_beat += 1;
        BehaviorLayer::GetInstance()->AliveComm(heart_beat);
        loop_rate.sleep();
    }
    return NULL;
}

void *ThreadMain(void *arg)
{
    ros::Rate loop_rate(10);
    while(ros::ok())
    {
        BehaviorLayer::GetInstance()->Action();
        ros::spinOnce();
        loop_rate.sleep();
    }
    return NULL;
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "behavior");
    ros::Time::init();
    printf("%s", version);

    ros::Rate loop_rate(10);
    sleep(1);

    pthread_t thread_alive;
    if (pthread_create(&thread_alive, nullptr, ThreadAlive, (void *)nullptr))
    {
        return 0;
    }

    pthread_t thread_main;
    if (pthread_create(&thread_main, nullptr, ThreadMain, (void *)nullptr))
    {
        return 0;
    }

//    while(ros::ok())
//    {
//        printf("p2");
////        BehaviorLayer::GetInstance()->Action();
//        //BehaviorLayer::GetInstance();
//        ros::spinOnce();
//        loop_rate.sleep();
//    }

    pthread_join(thread_main, nullptr);
    pthread_join(thread_alive, nullptr);

    return 0;
}
