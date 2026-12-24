#ifndef TOPIC_RECORD_H
#define TOPIC_RECORD_H

#include <sys/types.h>
#include <sys/wait.h>
#include <signal.h>
#include <unistd.h>
#include <filesystem>
#include <vector>
#include <string>
#include <cstdlib>
#include <iostream>

namespace zpollo {
namespace planning {

class RosbagController {
    public:
        RosbagController(const std::string& bag_path) : bag_path_(bag_path), record_pid_(-1) {}
        ~RosbagController();
        void startRecording(const std::string& bag_name);
        void stopRecording();
        void setTopics(const std::vector<std::string>& topics);
        void run_rm();
    private:
        pid_t record_pid_; // 记录子进程PID
        std::vector<std::string> topics_; // 目标话题列表
        std::string bag_path_;
    
    };
} // namespace planning
} // namespace zpollo

#endif
