#include <exception>
#include <unistd.h>
#include <fstream>
#include <istream>
#include <iostream>
#include <dirent.h>
#include <algorithm>
#include <stdio.h>
#include <cstdio>
#include <vector>
#include <sys/stat.h>
#include <sys/types.h>
#include <tf/transform_datatypes.h>

#include "../util/common.h"
#include "../util/my_typedef.h"
#include "../config_header/config_io.h"
#include "../config_header/configuration_list.h"

#include "../gci/datastream_gci.h"

#include "common_data.h"

namespace zpollo
{
    namespace safe
    {

        CommonData *CommonData::m_pInstance = new CommonData();
        Paras CommonData::Kparas = {};
        static uint16 m_track_sync_cnt = 0;

        CommonData *CommonData::GetInstance()
        {
            if (nullptr == m_pInstance)
            {
                if (nullptr == m_pInstance)
                {
                    m_pInstance = new CommonData();
                }
            }
            return m_pInstance;
        }

        CommonData::~CommonData()
        {
            closeTraceFile();
        }




        decision::TruckState CommonData::getTruckSt() const
        {
            return truckSt;
        }
        void CommonData::setTruckSt(const decision::TruckState &value)
        {
            truckSt = value;
        }

        vehicle_plan::obstacle_pos CommonData::getObstInfo() const
        {
            return obstInfo;
        }
        void CommonData::setObstInfo(const vehicle_plan::obstacle_pos &value)
        {
            obstInfo = value;
        }

        vehicle_plan::obs_pre CommonData::getPreInfo() const
        {
            return preInfo;
        }
        void CommonData::setPreInfo(const vehicle_plan::obs_pre &value)
        {
            preInfo = value;
        }


        void CommonData::GetInputData(BusinessInputData &data)
        {
            if (typeid(data) == typeid(BusinessInputData))
            {
                data = business_input_data_;
            }
        }

        void CommonData::GetInputData(Paras &data)
        {
            if (typeid(data) == typeid(Paras))
            {
                data = Kparas;
            }
        }
        Paras CommonData::GetParaInputData()
        {
            return Kparas;
        }


        void CommonData::SetOutputData(BusinessOutputData data)
        {
            if (typeid(data) == typeid(BusinessOutputData))
            {
                business_output_data_ = data;
            }
        }
        void CommonData::GetOutputData(BusinessOutputData &data)
        {
            if (typeid(data) == typeid(BusinessOutputData))
            {
                data = business_output_data_;
            }
        }

        /*@brief 加载配置文件 */
        void CommonData::LoadPara()
        {
            // initLog();
            Config::UseDefaultPath(std::string("safecfg.ini"));

            Kparas.vehicle.length = Config::Get<float32>("Vehicle", "length");
            Kparas.vehicle.width = Config::Get<float32>("Vehicle", "width");
            Kparas.vehicle.height = Config::Get<float32>("Vehicle", "height");
            Kparas.vehicle.wheelBase = Config::Get<float32>("Vehicle", "wheelbase");
            Kparas.vehicle.code = Config::Get<float32>("Vehicle", "code");

            Kparas.controller.DestinationError = Config::Get<float32>("Controller", "DestinationError");
            

            Kparas.threshold.MainThreadFreq = Config::Get<uint32>("Threshold", "MainThreadFreq");
            Kparas.threshold.CommThreadFreq = Config::Get<uint32>("Threshold", "CommThreadFreq");
            Kparas.threshold.FileSaveCycles = Config::Get<uint32>("Threshold", "FileSaveCycles");
            Kparas.threshold.Filenum = Config::Get<uint32>("Threshold", "Filenum");

           
            Kparas.version.SoftwareVersion = Config::Get<std::string>("Version", "SoftwareVersion");
            
        }


        void CommonData::SetBusinessInputData()
        {

            business_input_data_.preInfo = preInfo;

            business_input_data_.truckSt = truckSt;                  
        }



        /*************************************************
         * Function:PackSafe2DecisionMsg
         * Description:组包安全模块消息(发给决策模块)
         * Param:
         * Data: Creat 2025-03-10(YHH)
         * Return:
         *************************************************/
        safety::msg_Safe2Decision CommonData::PackSafe2DecisionMsg()
        {
            static uint32 m_cnt = 0;

            pub_safe2decision_msg.life_count = m_cnt++;

            pub_safe2decision_msg.brake_measures = business_output_data_.brake_measures;
            
            pub_safe2decision_msg.brake_measures = 0;

            return pub_safe2decision_msg;
        }



        void CommonData::PublishDataReset()
        {

            pub_safe2decision_msg.life_count = 0;

            pub_safe2decision_msg.brake_measures = 0;

            return;
        }


        /***************************************************************************
       # 函数名: OpenTraceFile
       # 函数功能：创建日志文件
       # 输入参数: 无
       # 返回值：无
       # 作者：created by YHH
       # 时间：2023/09/02
       ***************************************************************************/
        void CommonData::OpenTraceFile()
        {          
            if (trace_file.is_open())
            {
                trace_file.close();
            }
            std::string trace_file_path = std::string(get_current_dir_name()) + "/logs/Safe/";

            if (access(trace_file_path.data(), F_OK) == -1)
            {
                LOG(info) << "directory \"" << trace_file_path << "\" is't exist !!! create directory.";
                mkdir(trace_file_path.data(), S_IRWXU);
            }
            else
            {
                RefreshFiles();
            }
            trace_file.open(trace_file_path + GetNameOfTraceFile(), std::ios::out | std::ios::trunc);
        }

        /***************************************************************************
       # 函数名: RefreshFiles
       # 函数功能：保留最新的日志文件
       # 输入参数: 无
       # 返回值：无
       # 作者：created by YHH
       # 时间：2024/06/06
       ***************************************************************************/
        void CommonData::RefreshFiles()
        {
            DIR* dirStream;
            std::string  trace_file_path = std::string(get_current_dir_name()) + "/logs/Safe/";
            dirStream = opendir(trace_file_path.c_str());
            
            struct dirent* dirInfo;   
            std::vector<std::string> trace_file_name;
            trace_file_name.clear();
            while(0 != (dirInfo = readdir(dirStream)))
            {
                trace_file_name.push_back(dirInfo->d_name);
            }
              
            if(trace_file_name.size())
            {
                std::sort(trace_file_name.begin(), trace_file_name.end(), std::greater<std::string>());
                if(trace_file_name.size() >= Kparas.threshold.Filenum)
                {
                    for(int i = Kparas.threshold.Filenum - 1;i < trace_file_name.size();i++)
                    {
                        std::string command = "find " + trace_file_path + " -name '" + trace_file_name[i] + "' -delete" ;
                        std::system(command.c_str());
                    }
                }
            }
            closedir(dirStream);              
        }

        /***************************************************************************
        # 函数名: GetNameOfTraceFile
        # 函数功能：获取文件名
        # 输入参数: 无
        # 返回值：无
        # 作者：created by YHH
        # 时间：2023/09/02
        ***************************************************************************/
        std::string CommonData::GetNameOfTraceFile()
        {
            std::time_t timestamp;
            std::time(&timestamp);
            std::tm *now = std::localtime(&timestamp);

            std::string pattern("%F-%H-%M-%S");
            std::stringstream sstream;
            sstream.imbue(std::locale(sstream.getloc()));
            sstream << std::put_time(now, pattern.data());

            std::string trace_file_name = sstream.str();
            const char *const trace_file_type = ".csv";
            return (trace_file_name + std::string(trace_file_type));
        }

        void CommonData::closeTraceFile()
        {
            if (trace_file.is_open())
                trace_file.close();
        }


       /***************************************************************************
        # 函数名: SaveKeyData
        # 函数功能：保存决策关键数据
        # 输入参数: 无
        # 返回值：无
        # 作者：created by YHH
        # 时间：2023/8/23
        ***************************************************************************/
        void CommonData::SaveKeyData()
        {
            static bool is_print_head = true;

            //LOG(info) << "cpu已使用"<< get_sysCpuUsage() << "%";

            if (is_print_head == true)
            {
                OpenTraceFile();
                trace_file
                    << "当前时刻" << std::setw(2) << ","

                    << "\t" << std::setw(2) << "drive_mode_state"
                    << ","
                    << "\t" << std::setw(2) << "obs_pre_dis"
                    << ","
                    << "\t" << std::setw(2) << "GPS_V"
                    << ","

                    << std::endl;

                is_print_head = false;
            }


            std::string time = GetTime();
            trace_file << time << std::setw(2) << ","

                                << "\t" << std::setw(2) << (uint16)truckSt.drive_mode_state << ","

                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(4) <<  preInfo.obs_pre_dis << ","
                                
                                << "\t" << std::setw(2) << std::fixed <<std::setprecision(4) << 3.6 *truckSt.velocity << ","


            << std::endl;

            int l = trace_file.tellp(); // 当前get流指针的位置
            /*文件大于10M重新创建*/
            if (l > 10 * 1024 * 1024)
            {
                OpenTraceFile();
                is_print_head = true;
            }
        }

    }
}

