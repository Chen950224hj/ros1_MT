#ifndef LOGFILE_H
#define LOGFILE_H

#include <ros/package.h>
#include <iostream>
#include <fstream>
#include <sstream>
//#include <filesystem>
#include <string>
#include <vector>
#include <ctime>
#include <sys/stat.h> // 仅在 Linux 或 MacOS 上
#include <chrono>
#include <iomanip>
#include <mutex>
//#include "cansensor/chassis_state.h"
#include <cansensor/chassis_state.h>
class logfile
{
public:
    logfile() = default;
    ~logfile();

    void msg2log(const cansensor::chassis_state &msg);
    void run_rm();
    size_t getFileSize(const std::string& filename);
    std::string generateFileName();
private:
    std::string excel_file_name;
    std::ofstream csvfile;
    std::mutex log_mutex_;

    template <typename T>
    std::string vec2str(const std::vector<T>& vec);
};
#endif // LOGFILE_H
