#include "logfile.h"
#include <filesystem>
#include <iostream>
#include "ros/ros.h"
#include "control_data.h"

namespace fs = std::filesystem;

namespace
{
std::string getLogDirectory()
{
    std::string directory;
    ros::param::get("~control_log_dir", directory);
    if (directory.empty())
    {
        const std::string package_path = ros::package::getPath("model_predictive_control");
        if (package_path.empty())
        {
            ROS_ERROR("Cannot resolve model_predictive_control package path");
            return "";
        }
        // 包路径为 <工作空间>/src/model_predictive_control，向上两级得到工作空间根目录
        const fs::path workspace_root = fs::path(package_path).parent_path().parent_path();
        directory = workspace_root.string() + "/logs/control";
    }

    std::error_code error;
    fs::create_directories(directory, error);
    if (error)
    {
        ROS_ERROR("Cannot create control log directory %s: %s", directory.c_str(), error.message().c_str());
        return "";
    }
    static bool printed = false;
    if (!printed)
    {
        ROS_INFO("Control log directory: %s", directory.c_str());
        printed = true;
    }
    return directory;
}
}

logfile::~logfile()
{
    if (csvfile.is_open())
    {
        csvfile.close();
    }
}
void logfile::msg2log(const model_predictive_control::tracking_control &msg, const vehicle_para& vehicle_para, int dump_action, double ADCU_BrkPedPos, double ADCU_AccPedPos, double IC_TripDistance, double IC_TotalDistance, double FuelLevel, double ActualSpeed, double FusionSpeed, double isMPCSolverFail)
{
    if (excel_file_name == "") {
        excel_file_name = generateFileName();
    }

    // 每次打开文件时检查大小
    if (getFileSize(excel_file_name) > 10 * 1024 * 1024) { // 如果文件大于 10MB
        excel_file_name = generateFileName(); // 创建新文件名
    }

    if (excel_file_name.empty())
    {
        ROS_ERROR_THROTTLE(5.0, "Control log path is unavailable");
        return;
    }
    // 追加模式打开文件
    csvfile.open(excel_file_name, std::ios_base::app);
    csvfile.precision(10);
    if (!csvfile.is_open()) {
        ROS_ERROR_THROTTLE(5.0, "Cannot open control log: %s", excel_file_name.c_str());
        return;
    }

    // 写入 CSV 文件的表头，如果是新文件
    if (csvfile.tellp() == 0) { // 文件为空
        csvfile << "date_time,is_redundant_brake, Drive_mode,decision_state,"<<"cur_x,"<<"cur_y,"<<"cur_yaw,"
                 << "cur_vel,cur_angle,pitch,tar_x,tar_y,"
                 << "tar_yaw,tar_vel,tar_angle,cur_gear,ctr_Gear,ctr_vel,ctr_angle,TargetCurve,"
                 << "min_v,max_v,eror_des,end_dis,plan_size,present_index,"
                 << "Acc,Dec,park_status,Parkcmd,plan_mode,arrived_flag,replan_required, unload_request,"
                 << "dump_action,load_status,stucking_flag,is_stuck,exceeding_speed_limit,plan_vel_normal,gear_fail,plan_no_message,"
                 << "is_slip_flag, fl_slip, fr_slip, rl_slip, rr_slip, cal_time,publish_time,"
                 << "turn_light,LowBeamReq,HighBeamReq,BlindLampReq,FrontWorkLampReq,"
                 << "HornReq,PlatWorkLampReq,FogLampReq," 
                 << "ADCU_BrkPedPos,ADCU_AccPedPos,TripDistance,TotalDistance,FuelLevel,ActualSpeed,"
                 << "acc_x,acc_y,acc_z,gps_roll,"
                 << "RearAxle1Left_BrkPress,RearAxle1Right_BrkPress,RearAxle2Left_BrkPress,RearAxle2Right_BrkPress,RearAxle3Left_BrkPress,RearAxle3Right_BrkPress,OutShaftTq,OutShiftSpd,SteerOffset_Est,SteerOffset_WinEst, FusionSpeed, isMPCSolverFail"
                 << "\n";
    }

    // 写入消息数据
    std::lock_guard<std::mutex> guard(log_mutex_);
    //ROS_INFO("cur_x is %f",msg.cur_x);
    std::string arrived_flag_Str = msg.arrived_flag ? "true" : "false";
    std::string replan_Str = msg.replan_required ? "true" : "false";
    std::string plan_vel_normal_Str = msg.plan_vel_normal ? "true" : "false";
    std::string plan_message_normal = msg.plan_message_error? "true" : "false";
    csvfile << msg.date_time << ","
            << msg.is_redundant_brake << ","
            << msg.Drive_mode << ","
            << msg.decision_state << ","
            << msg.cur_x << ","
            << msg.cur_y << ","
            << msg.cur_yaw << ","
            << msg.cur_vel << ","
            << msg.cur_angle << ","
            << msg.pitch << ","
            << msg.tar_x << ","
            << msg.tar_y << ","
            << msg.tar_yaw << ","
            << msg.tar_vel << ","
            << msg.tar_angle << ","
            << msg.cur_gear <<","
            << msg.ctr_Gear << ","
            << msg.ctr_vel << ","
            << msg.ctr_angle << ","
            << msg.TargetCurve << ","
            << vehicle_para.min_v <<","
            << vehicle_para.max_v <<","
            << msg.eror <<","
            << msg.end_dis <<","
            << msg.plan_size <<","
            << msg.present_index <<","
            << msg.Acc << ","
            << msg.Dec << ","
            << msg.park_status << ","
            << msg.Parkcmd << ","
            << msg.plan_mode << ","
            << arrived_flag_Str << ","
            << replan_Str << ","           
            << msg.unload_request << ","
            << dump_action <<","
            << msg.load_status << ","
            << msg.stucking_flag << ","
            << msg.is_stuck << ","
            << msg.exceeding_speed_limit << ","
            << plan_vel_normal_Str << ","
            << msg.gear_fail<< ","
            << plan_message_normal  << ","  
            << msg.is_slip_flag << ","
            << msg.fl_slip << "," 
            << msg.fr_slip << ","
            << msg.rl_slip << ","
            << msg.rr_slip << ","          
            << msg.cal_time << ","
            << msg.publish_time <<","
            << msg.turn_light_enable <<","
            << msg.LowBeamReq <<","
            << msg.HighBeamReq <<","
            << msg.BlindLampReq <<","
            << msg.FrontWorkLampReq <<","
            << msg.HornReq <<","
            << msg.PlatWorkLampReq <<","
            << msg.FogLampReq <<","
            << ADCU_BrkPedPos << ","
            << ADCU_AccPedPos << ","
            << IC_TripDistance << ","
            << IC_TotalDistance << ","
            << FuelLevel << ","
            << ActualSpeed << ","
            << vehicle_para.acc_x << ","
            << vehicle_para.acc_y << ","
            << vehicle_para.acc_z << ","
            << vehicle_para.gps_roll << ","
            << vehicle_para.EBS_RearAxle1Left_BrkPress << ","
            << vehicle_para.EBS_RearAxle1Right_BrkPress << ","
            << vehicle_para.EBS_RearAxle2Left_BrkPress << ","
            << vehicle_para.EBS_RearAxle2Right_BrkPress << ","
            << vehicle_para.EBS_RearAxle3Left_BrkPress << ","
            << vehicle_para.EBS_RearAxle3Right_BrkPress << ","
            << vehicle_para.ADCU_OutShaftTq << ","
            << vehicle_para.ADCU_OutShiftSpd << ","
            << msg.SteerOffset_Est << "," 
            << msg.SteerOffset_WinEst << "," 
            << FusionSpeed << ","
            << isMPCSolverFail << "\n"; 

    //ROS_INFO("pubtime is %f",msg.publish_time);
    csvfile.close();
}

std::string logfile::generateFileName()
{
    // 获取当前时间点
    auto now = std::chrono::system_clock::now();
    auto time_t_now = std::chrono::system_clock::to_time_t(now);
    std::tm tm_now = *std::localtime(&time_t_now);

    // 格式化文件名
    std::ostringstream filename;
    filename << std::put_time(&tm_now, "%Y-%m-%d-%H-%M-%S") << ".csv";

    // 使用ROS包绝对路径，避免rosrun/roslaunch工作目录不同导致打开失败。
    const std::string directory = getLogDirectory();
    return directory.empty() ? "" : directory + "/" + filename.str();
}

size_t logfile::getFileSize(const std::string& filename)
{
    struct stat stat_buf;  // stat结构体  用于存放文件的状态信息（如文件大小，权限，时间戳等）
    // 获取指定文件状态信息
    int rc = stat(filename.c_str(), &stat_buf);

    return rc == 0 ? stat_buf.st_size : -1;  // 函数返回0表示成功，非零值表示失败
}

void logfile::run_rm()
{
    // 计算三天前的时间点，需使用file_time_type类型的时间才能和文件最后修改时间做比较
    auto three_days_ago = fs::file_time_type::clock::now() - std::chrono::hours(24 * 3);

    // 日志清理与写入使用同一绝对目录。
    const std::string source_path = getLogDirectory();
    std::error_code error;
    if (source_path.empty() || !fs::exists(source_path, error) || error)
    {
        return;
    }

    // 遍历指定目录
    for (const auto& entry : fs::directory_iterator(source_path))
    {
        // 获取文件的最后修改时间
        auto file_time = fs::last_write_time(entry);

        // 如果文件的修改时间早于三天前
        if (file_time <= three_days_ago)
        {
            try
            {
                if (fs::is_directory(entry.path())) {
                    // 删除目录
                    fs::remove_all(entry.path());
                } else {
                    // 删除文件
                    fs::remove(entry.path());
                }
                std::cout << "Deleted: " << entry.path() << std::endl;
            }
            catch (const std::exception& e)
            {
                std::cerr << "Error deleting " << entry.path() << ": " << e.what() << std::endl;
            }
        }
    }
}

template <typename T>
std::string logfile::vec2str(const std::vector<T>& vec)
{
    std::ostringstream oss;
    if (!vec.empty())
    {
        for (size_t i = 0; i < vec.size(); i++)
        {
            oss << vec[i];
            if (i < vec.size() - 1)
            {
                oss << '\n';
            }
        }

    }
    // else
    // {
    //     oss << '';
    // }
    return oss.str();
}
