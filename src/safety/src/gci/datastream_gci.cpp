/***************************************************************************************************************
 ***File name: datastream_gci.cpp
 ***Create date: 2023-09-04
 ***Author: YHH
 ***Function: datastream communication interface
 ***Version: V1.0.0
 ***Remark:
 ***Modify history: First edition created
 ****************************************************************************************************************/
#include "datastream_gci.h"

namespace zpollo
{
    namespace safe
    {

        CSafe_GCI *CSafe_GCI::m_pInstance = nullptr;

        CSafe_GCI::CSafe_GCI()
        {
            RosInit();
        }

        CSafe_GCI *CSafe_GCI::GetInstance()
        {
            if (nullptr == m_pInstance)
            {
                if (nullptr == m_pInstance)
                {
                    m_pInstance = new CSafe_GCI();
                }
            }
            return m_pInstance;
        }

        void CSafe_GCI::Action()
        {
            static bool m_obst_stop_flag = false;

            ros::spinOnce();

            CommonData::GetInstance()->PublishDataReset();

            PublishSafe2DecisionMsg(CommonData::GetInstance()->PackSafe2DecisionMsg());

        }


        void CSafe_GCI::RosInit()
        {     
            /*获取规划障碍物消息*/
            sub_obst_info = nodehandle.subscribe("obs_info", 1, &CSafe_GCI::Recv_Obst_Info, this);

            /*获取pre消息*/
            sub_pre_info = nodehandle.subscribe("obs_pre_info", 1, &CSafe_GCI::Recv_Pre_data, this);
            /*获取车辆状态消息*/
            sub_truck_st = nodehandle.subscribe("truck_state", 1, &CSafe_GCI::Recv_Truck_St, this);

            /*安全->决策 触发式*/
            pub_safe2decision = nodehandle.advertise<safety::msg_Safe2Decision>("msg_safe2decision", 1);
        }


        /* 接收规划模块障碍物消息*/
        void CSafe_GCI::Recv_Obst_Info(const vehicle_plan::obstacle_pos &msg)
        {
            CommonData::GetInstance()->setObstInfo(msg);
        }     

        /* 接收pre消息*/
        void CSafe_GCI::Recv_Pre_data(const vehicle_plan::obs_pre &msg)
        {
            CommonData::GetInstance()->setPreInfo(msg);
        }

        /* 接收车辆状态消息*/
        void CSafe_GCI::Recv_Truck_St(const decision::TruckState &msg)
        {
            CommonData::GetInstance()->setTruckSt(msg);
        }


        void CSafe_GCI::PublishSafe2DecisionMsg(const safety::msg_Safe2Decision &pub_safe2decision_msg)
        {
            pub_safe2decision_mtx.lock();
            pub_safe2decision.publish(pub_safe2decision_msg);
            pub_safe2decision_mtx.unlock();
        }


    }
}
