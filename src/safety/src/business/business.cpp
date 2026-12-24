#include <cmath>
#include <vector>
#include "business.h"
#include "../util/common.h"

// using namespace std;
namespace zpollo
{
    namespace safe
    {

        Business *Business::m_pInstance = new Business();


        Business *Business::GetInstance()
        {
            if (NULL == m_pInstance)
            {
                if (NULL == m_pInstance)
                {
                    m_pInstance = new Business();
                }
            }
            return m_pInstance;
        }

        void Business::Action()
        {
            GetCycleTime();

            CommonData::GetInstance()->SetBusinessInputData();
            CommonData::GetInstance()->GetInputData(business_input_data_);

            Paras para;
            CommonData::GetInstance()->GetInputData(para);


            ProcessObsDist();

  

            CommonData::GetInstance()->SetOutputData(business_output_data_);
            
            double run_time = GetCycleTime();
        }

        /*************************************************
         * Function:ProcessObsDist
         * Description:处理障碍物距离.
         * Param:
         * Return:
         *************************************************/
        void Business::ProcessObsDist()
        {
            float32 t_max_pre_dist = 0.0;

            t_max_pre_dist = 2.5*business_input_data_.truckSt.velocity; /*单位 m*/


            if(DriverMode::ManualWork == (DriverMode)business_input_data_.truckSt.drive_mode_state)
            {  

                if(business_input_data_.preInfo.obs_pre_dis < 6 || business_input_data_.preInfo.obs_pre_dis < t_max_pre_dist - 6)
                {
                    business_output_data_.brake_measures = 0x08;
                }
                else if(business_input_data_.preInfo.obs_pre_dis < 9  || business_input_data_.preInfo.obs_pre_dis < t_max_pre_dist - 4)
                {
                    business_output_data_.brake_measures = 0x04;
                }
                else if(business_input_data_.preInfo.obs_pre_dis < 12 || business_input_data_.preInfo.obs_pre_dis < t_max_pre_dist - 2)
                {
                    business_output_data_.brake_measures = 0x02;
                }
                else if(business_input_data_.preInfo.obs_pre_dis < 15 || business_input_data_.preInfo.obs_pre_dis < t_max_pre_dist)
                {
                    business_output_data_.brake_measures = 0x01;
                }
                else
                {
                    business_output_data_.brake_measures = 0;
                }
            }
            
            if(DriverMode::LocalAutomation == (DriverMode)business_input_data_.truckSt.drive_mode_state  
                || DriverMode::RemoteAutomation == (DriverMode)business_input_data_.truckSt.drive_mode_state  
                || DriverMode::Simulate == (DriverMode)business_input_data_.truckSt.drive_mode_state)   
            {
                if(business_input_data_.preInfo.obs_pre_dis < 9 || business_input_data_.preInfo.obs_pre_dis < t_max_pre_dist - 6)
                {
                    business_output_data_.brake_measures = 0x08;
                }
                else if(business_input_data_.preInfo.obs_pre_dis < 12  || business_input_data_.preInfo.obs_pre_dis < t_max_pre_dist - 4)
                {
                    business_output_data_.brake_measures = 0x04;
                }
                else
                {
                    business_output_data_.brake_measures = 0;
                }   
            }

        }


    }
}
