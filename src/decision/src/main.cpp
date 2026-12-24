#include "safety/safety.h"
// #include "safety/fault_config_loader.h"
#include "decider/driver_mode_decider/drive_mode.h"
#include "gci/datastream_gci.h"
#include "share_data/share_data.h"
#include "task_manager/task_manager.h"
#include "narrow_road_decision/narrow_road_decision.h"

// System lib
#include "ros/ros.h"
#include <clocale>

void *ThreadComm(void *arg);
void *ThreadMain(void *arg);

int main(int argc, char **argv)
{
    ros::init(argc, argv, "decision");
    setlocale(LC_ALL, "");
    // std::locale::global(std::locale(""));

    ros::Time::init();
    ros::Rate loop_rate(10);    
    zpollo::decider::ShareData::LoadPara();

    sleep(2);
    // sleep(zpollo::decider::ShareData::GetParaInputData().threshold.StartDelayTimes); /*延迟40*/


    pthread_t thread_comm;
    if (pthread_create(&thread_comm, nullptr, ThreadComm, (void *)nullptr))
    {
        return 0;
    }

    pthread_t thread_main;
    if (pthread_create(&thread_main, nullptr, ThreadMain, (void *)nullptr))
    {
        return 0;
    }
    pthread_join(thread_comm, nullptr);
    pthread_join(thread_main, nullptr);

    return 0;
}

void *ThreadComm(void *arg)
{
    // LOG(info)<<"\033[33mThread ThreadComm \033[32m ok \033[0m ";
    ros::Rate loop_rate(zpollo::decider::ShareData::GetParaInputData().threshold.CommThreadFreq);
    while (ros::ok())
    {
        zpollo::decider::Cdecision_GCI::GetInstance()->Action();

        ros::spinOnce();
        loop_rate.sleep();
    }
    // LOG(info)<<"\033[31m Shutdown ThreadComm \033[32m ok";
}


void *ThreadMain(void *arg)
{
    static uint16 m_cycle_cnt = 0;
    ros::Rate loop_rate(zpollo::decider::ShareData::GetParaInputData().threshold.MainThreadFreq);

    std::string decision_ver = "ZL-DQ-KK-ZT115G-000-DECISION-" +  zpollo::decider::ShareData::GetParaInputData().version.SoftwareVersion ;

    LOG(info) << decision_ver;
   

    while (ros::ok())
    {
        zpollo::decider::DriveModeCls::GetInstance()->Action();
        zpollo::decider::Safety::GetInstance()->Action();
        zpollo::decider::TaskManager::GetInstance()->Action();
        // zpollo::decider::Narrow_road_decision::GetInstance()->Action();

        m_cycle_cnt++;
        if(zpollo::decider::ShareData::GetParaInputData().threshold.FileSaveCycles == m_cycle_cnt)
        {
            zpollo::decider::ShareData::GetInstance()->SaveKeyData();
            m_cycle_cnt = 0;
        }        

        loop_rate.sleep();        
    }
    // LOG(info)<<"\033[31m Shutdown ThreadMain \033[32m ok";
}