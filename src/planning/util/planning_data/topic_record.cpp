#include "topic_record.h"
namespace fs = std::filesystem;

namespace zpollo {
namespace planning {
void RosbagController::startRecording(const std::string& bag_name) {
    if (record_pid_ > 0) return; // 防止重复启动

    // 检查并创建目录
    fs::path dir_path(bag_path_);
    try {
        if (!fs::exists(dir_path)) {
            fs::create_directories(dir_path); // 递归创建目录
        }
    } catch (const fs::filesystem_error& e) {
        std::cerr << "Error creating directory: " << e.what() << std::endl;
        return;
    }

    // // 获取当前时间点
    // auto now = std::chrono::system_clock::now();
    // auto time_t_now = std::chrono::system_clock::to_time_t(now);
    // std::tm tm_now = *std::localtime(&time_t_now);

    // // 格式化文件名
    // std::ostringstream filename;
    // filename << std::put_time(&tm_now, "%Y-%m-%d-%H-%M-%S");
    // // 文件路径：获取工作空间路径+
    // std::string full_file_name = filename.str();

    // // 构造完整输出路径
    fs::path output_path = dir_path / bag_name;
    std::string output_str = output_path.string();

    pid_t pid = fork();
    if (pid == 0) { // 子进程
        std::vector<std::string> args_str = {
            "rosbag", 
            "record", 
            "-O", 
            output_str, 
            "--split", 
            "--size=300", 
            "--duration=150" // 确保参数正确分隔
        };

        // 添加话题
        for (const auto& topic : topics_) {
            args_str.push_back(topic);
        }

        // 转换参数类型
        std::vector<char*> args;
        for (auto& arg : args_str) {
            args.push_back(const_cast<char*>(arg.c_str()));
        }
        args.push_back(nullptr); // 必须以nullptr结尾

        execvp("rosbag", args.data());
        // execvp失败时处理
        // std::cerr << "Failed to execute rosbag: " << strerror(errno) << std::endl;
        perror("FAILED to execute rosbag");
        exit(EXIT_FAILURE);
    } else if (pid > 0) { // 父进程
        record_pid_ = pid;
    } else { // fork失败
        // std::cerr << "Fork failed: " << strerror(errno) << std::endl;
        perror("FAILED to execute rosbag");
    }
}

void RosbagController::stopRecording() {
    if (record_pid_ > 0) {
        kill(record_pid_, SIGINT); // 发送终止信号
        waitpid(record_pid_, NULL, 0); // 等待进程结束
        record_pid_ = -1;
    }
}

void RosbagController::setTopics(const std::vector<std::string>& topics) {
    topics_ = topics;
}

void RosbagController::run_rm() 
{
    // 检查目录是否存在，如果不存在则创建
    const std::string dir_path = "./logs/plan/bag/";
    try
    {
        if (!fs::exists(dir_path))
        {
            fs::create_directory(dir_path);
        }
    }
    catch(const std::exception& e)
    {
        std::cerr << e.what() << '\n';
    }
    
    // 计算三天前的时间点，需使用file_time_type类型的时间才能和文件最后修改时间做比较
    auto three_days_ago = fs::file_time_type::clock::now() - std::chrono::hours(24 * 3);
    
    // 获取文件路径
    std::string source_path = "./logs/plan/bag/";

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

RosbagController::~RosbagController() {
    stopRecording(); // 析构函数中停止录制
} 

} // namespace planning
} // namespace zpollo
