#ifndef PLANNING_DATA_BASE_H
#define PLANNING_DATA_BASE_H

#include <ros/package.h>
#include <iostream>
#include <fstream>
#include <sstream>
#include <filesystem>
#include <string>
#include <vector>
#include <ctime>
#include <sys/stat.h>
#include <chrono>
#include <iomanip>
#include <mutex>
#include "common/TrajectoryPoint.h"
#include "../../planning_base/common/log_info.h"


namespace zpollo {
namespace planning {

class PlanningDataBase
{
public:
    PlanningDataBase() = delete;
    explicit PlanningDataBase(const std::string &data_type)
        : data_type_(data_type) {}
    virtual ~PlanningDataBase();

    virtual void write(const DataRecord& data) = 0;
    virtual void cleanup_logs() = 0;
    
protected:
    std::string csv_filename;
    std::ofstream csv_output_file_;
    std::mutex log_mutex_;

    virtual std::string generate_file_name() = 0;

    size_t get_file_size(const std::string& filename);
    std::string trajectory_2_str(const common::TrajectoryPoint& point);

    template <typename T>
    std::string vec_2_str(const std::vector<T>& vec)
    {
        std::ostringstream oss;
        oss << "\"";  // 开始双引号：用双引号包围，确保csv解析器将其视为一个单元格
        if (!vec.empty())
        {
            // 设置浮点数输出格式  设置为固定格式和精度为6为小数
            oss << std::fixed << std::setprecision(2);
            for (size_t i = 0; i < vec.size(); i++)
            {
                oss << vec[i];
                if (i < vec.size() - 1)
                {
                    oss << ',';
                }
            }
        }
        oss << "\"";  // 结束双引号
        return oss.str();
    }

private:
    std::string data_type_;
};
} // namespace planning
} // namespace zpollo

#endif