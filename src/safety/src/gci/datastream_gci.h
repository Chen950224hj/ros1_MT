/***************************************************************************************************************
 ***File name: datastream_gci.cpp
 ***Create date: 2023-09-04
 ***Author: YHH
 ***Function: datastream communication interface
 ***Version: V1.0.0
 ***Remark:
 ***Modify history: First edition created
 ****************************************************************************************************************/

#ifndef DATASTREAM_GCI_H
#define DATASTREAM_GCI_H

// System lib
#include <iostream>
#include <vector>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <boost/timer/timer.hpp>
#include <ros/ros.h>
#include <vector>
#include <fstream>
#include <string>
#include <mutex>
#include <utility>
#include <eigen3/Eigen/Dense> //矩阵
#include <time.h>
#include <pthread.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/time.h>
#include <signal.h>

// Personal lib
#include "../util/my_typedef.h"
#include "../util/common.h"
#include "../util/timer.h"
#include "../config_header/config_io.h"
#include "../record/vas_log.h"
#include "../common_data/common_data.h"


#include <safety/msg_Safe2Decision.h>
#include <vehicle_plan/obs_pre.h>
#include <vehicle_plan/obstacle_pos.h>
#include <decision/TruckState.h>


namespace zpollo
{
    namespace safe
    {

        class CSafe_GCI
        {
            ~CSafe_GCI();
            CSafe_GCI();
            CSafe_GCI(const CSafe_GCI &rCSafe_GCI) = delete;
            CSafe_GCI &operator=(const CSafe_GCI &rCSafe_GCI) = delete;

        public:
            static CSafe_GCI *GetInstance();
            void Action();

            void RosInit();
            // 接收ros其他Node信息
   
            void Recv_Obst_Info(const vehicle_plan::obstacle_pos &msg);

            void Recv_Pre_data(const vehicle_plan::obs_pre &msg);            
            void Recv_Truck_St(const decision::TruckState &msg);

            
            //--Ros接受发送接口不承担数据打包责任，只负责数据发送接收,责任暂时转移到数据管理端 by czh


            void PublishSafe2DecisionMsg(const safety::msg_Safe2Decision &pub_safe2decision_msg);

        private:        
 


            /*订阅障碍物消息*/
            ros::Subscriber sub_obst_info;

            /*订阅预测消息*/
            ros::Subscriber sub_pre_info;

            /*订阅车辆状态消息*/
            ros::Subscriber sub_truck_st;            


            /*发布决策->调度系统ack消息*/
            ros::Publisher pub_safe2decision;
            std::mutex pub_safe2decision_mtx;


        private:
            static CSafe_GCI *m_pInstance;
            uint32 loop_count = 0; // 发送帧周期计数
            ros::NodeHandle nodehandle;
        }; // class CSafe_GCI
    }
}

#endif // SAFE_GCI_H
