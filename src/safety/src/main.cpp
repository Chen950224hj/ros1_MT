#include "business/business.h"
#include "gci/datastream_gci.h"
#include "common_data/common_data.h"

// System lib
#include "ros/ros.h"

void *ThreadComm(void *arg);
void *ThreadMain(void *arg);

int main(int argc, char **argv)
{
    ros::init(argc, argv, "safe");
    ros::Time::init();
    ros::Rate loop_rate(10);
    sleep(1); /*延迟1s*/
    zpollo::safe::CommonData::LoadPara();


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
    ros::Rate loop_rate(zpollo::safe::CommonData::GetParaInputData().threshold.CommThreadFreq);
    while (ros::ok())
    {
        zpollo::safe::CSafe_GCI::GetInstance()->Action();

        ros::spinOnce();
        loop_rate.sleep();
    }
}


void *ThreadMain(void *arg)
{
    static uint16 m_cycle_cnt = 0;
    ros::Rate loop_rate(zpollo::safe::CommonData::GetParaInputData().threshold.MainThreadFreq);

    std::string safe_ver = "ZL-DQ-KK-ZT115G-000-SAFE-" + zpollo::safe::CommonData::GetParaInputData().version.SoftwareVersion;

    LOG(info) << safe_ver;
   

    while (ros::ok())
    {
       zpollo::safe::Business::GetInstance()->Action();

        m_cycle_cnt++;
        if(zpollo::safe::CommonData::GetParaInputData().threshold.FileSaveCycles == m_cycle_cnt)
        {
            zpollo::safe::CommonData::GetInstance()->SaveKeyData();
            m_cycle_cnt = 0;
        }        

        loop_rate.sleep();
        
    }
}
