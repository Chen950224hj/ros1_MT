#include "logfile.h"
#include <filesystem>
#include <iostream>
#include "ros/ros.h"

//namespace fs = std::filesystem;

//namespace fs = std::filesystem;
logfile::~logfile()
{
    if (csvfile.is_open())
    {
        csvfile.close();
    }
}
void logfile::msg2log(const cansensor::chassis_state &msg)
{
    if (excel_file_name == "") {
        excel_file_name = generateFileName();
    }

    // 每次打开文件时检查大小
    if (getFileSize(excel_file_name) > 10 * 1024 * 1024) { // 如果文件大于 10MB
        excel_file_name = generateFileName(); // 创建新文件名
    }

    // 追加模式打开文件
    csvfile.open(excel_file_name, std::ios_base::app);
    csvfile.precision(10);//小数点后10位的精度
    if (!csvfile.is_open()) {
        std::cerr << "Error opening file: " << excel_file_name << std::endl;
        return;
    }

    // 写入 CSV 文件的表头，如果是新文件
    // if (csvfile.tellp() == 0) { // 文件为空
    //     csvfile << "Time,"
    //             << "Auto_Drive_Ready,ADCU_Drive_Mode,park_status,ADCU_KeyOnSta,ADCU_EmergStopSwSta,ADCU_BrkPedPos,ActualCurverature,EHPS_Operation_State,"
    //             << "live_count,ADCU_OutShaftTq,ADCU_OutShiftSpd,ActualSpeed,ADCU_ActAccPedPos,ActualGear,ADCU_THCU_CurrentGear,ADCU_SCU_ReqGear,"
    //             << "ADCU_AMTSpd,ADCU_AMTActTq,ADCU_EngActTqPct_HighRes,wagon_status,ADCU_WagonBoxPos,ADCU_AxleDiffValveSw,ADCU_EBS_ABS_Actv,foundation_brake,"
    //             <<"\n";
    // }
    

    // 写入消息数据
    std::lock_guard<std::mutex> guard(log_mutex_);
    //ROS_INFO("cur_x is %f",msg.cur_x);
    //std::string arrived_flag_Str = msg.arrived_flag ? "true" : "false";
    char ch[64] = {0};
    time_t now = time(NULL);
    strftime(ch,sizeof(ch) -1,"%Y-%m-%d %H:%M:%S",localtime(&now));
    csvfile << ch << ","
            << static_cast<int>(msg.Auto_Drive_Ready) << ","
            << static_cast<int>(msg.ADCU_Drive_Mode) << ","
            << static_cast<int>(msg.ADCU_KeyOnSta) << ","
            << static_cast<int>(msg.ADCU_EmergStopSwSta) << ","
            << msg.ADCU_BrkPedPos << ","
            << msg.ActualCurverature << ","
            << static_cast<int>(msg.EHPS_Operation_State) << ","
            << static_cast<int>(msg.live_count) << ","
            << msg.ADCU_OutShaftTq << ","
            << msg.ADCU_OutShiftSpd << ","
            << msg.ActualSpeed << ","
            << msg.ADCU_ActAccPedPos << ","
            << static_cast<int>(msg.ActualGear) << ","
            << msg.ADCU_THCU_CurrentGear <<","
            << msg.ADCU_SCU_ReqGear << ","
            << msg.ADCU_AMTSpd << ","
            << static_cast<int>(msg.ADCU_AMTActTq) << ","
            << static_cast<int>(msg.wagon_status) << ","
            << static_cast<int>(msg.ADCU_WagonBoxPos) << ","
            << static_cast<int>(msg.ADCU_AxleDiffValveSw) << ","
            << static_cast<int>(msg.ADCU_EBS_ABS_Actv) << ","
            << "\n";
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

    // 文件路径：获取工作空间路径+拼接
    std::string full_file_name = std::string(get_current_dir_name()) + "/logs/cansensor/" + filename.str();

    return full_file_name;
}

size_t logfile::getFileSize(const std::string& filename)
{
    struct stat stat_buf;  // stat结构体  用于存放文件的状态信息（如文件大小，权限，时间戳等）
    // 获取指定文件状态信息
    int rc = stat(filename.c_str(), &stat_buf);

    return rc == 0 ? stat_buf.st_size : -1;  // 函数返回0表示成功，非零值表示失败
}

namespace fs = std::filesystem;

void logfile::run_rm()
{
    // 计算三天前的时间点，需使用file_time_type类型的时间才能和文件最后修改时间做比较
    auto three_days_ago = fs::file_time_type::clock::now() - std::chrono::hours(24 * 3);

    // 获取文件路径
    std::string source_path = std::string(get_current_dir_name()) + "/logs/cansensor/";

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
