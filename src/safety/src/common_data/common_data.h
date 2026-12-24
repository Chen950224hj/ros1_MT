#ifndef COMMON_DATA_H
#define COMMON_DATA_H
#include "interface_data.h"
#include <mutex>

namespace zpollo
{
    namespace safe
    {
        class CommonData
        {
        private:
            //--数据持久化的职责应该归属日志类 Level:Info  这个责任不属于数据管理类 后面要转移
            std::ofstream trace_file;

            CommonData() {}
            ~CommonData();
            CommonData(const CommonData &rCommonData) = delete;
            CommonData &operator=(const CommonData &rCommonData) = delete;

        private:
            /*其他软件节点输入消息*/

    
            decision::TruckState truckSt;                    /*车辆状态消息*/

            vehicle_plan::obstacle_pos obstInfo;                /*障碍物信息*/             
            vehicle_plan::obs_pre preInfo;                              /*预测消息*/

            /*组包输出消息*/

            safety::msg_Safe2Decision pub_safe2decision_msg;


            BusinessInputData business_input_data_;
            BusinessOutputData business_output_data_;

            static Paras Kparas;

            //--数据持久化的职责应该归属日志类 Level:Info  这个责任不属于数据管理类 后面要转移
            void OpenTraceFile();
            void closeTraceFile();
            void RefreshFiles();
            std::string GetNameOfTraceFile();

        public:
            static CommonData *GetInstance();
            static CommonData *m_pInstance;

            static Paras GetParaInputData();
            static void LoadPara();

            /*外部模块与共享数据接口函数*/

            void GetInputData(Paras &data);

            void SetBusinessInputData();
            void GetInputData(BusinessInputData &data);        

            void SetOutputData(BusinessOutputData data);
            void GetOutputData(BusinessOutputData &data);


            //--数据持久化的职责应该归属日志类 Level:Info  这个责任不属于数据管理类 后面要转移
            void SaveKeyData();

            safety::msg_Safe2Decision PackSafe2DecisionMsg();
         

            vehicle_plan::obstacle_pos getObstInfo() const;
            void setObstInfo(const vehicle_plan::obstacle_pos &value);

           decision::TruckState getTruckSt() const;
            void setTruckSt(const decision::TruckState &value);

            vehicle_plan::obs_pre getPreInfo() const;
            void setPreInfo(const vehicle_plan::obs_pre &value);

            void PublishDataReset();

            std::mutex mutex_;

            std::mutex  schedulingTask_mtx;
        };

    }
}

#endif // COMMON_DATA_H
