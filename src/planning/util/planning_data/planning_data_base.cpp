#include "planning_data_base.h"

namespace zpollo {
namespace planning {

PlanningDataBase::~PlanningDataBase() {}

size_t PlanningDataBase::get_file_size(const std::string& filename)
{
    struct stat stat_buf;  // stat结构体  用于存放文件的状态信息（如文件大小，权限，时间戳等）
    // 获取指定文件状态信息
    int rc = stat(filename.c_str(), &stat_buf);
    
    return rc == 0 ? stat_buf.st_size : -1;  // 函数返回0表示成功，非零值表示失败
}

std::string PlanningDataBase::trajectory_2_str(const common::TrajectoryPoint& point)
{
    std::ostringstream oss;
    oss << "\"";  // 开始双引号：用双引号包围，确保csv解析器将其视为一个单元格
    // 设置浮点数输出格式  设置为固定格式和精度为3为小数
    oss << std::fixed << std::setprecision(3);
    oss << point.x << ','
        << point.y << ','
        << point.yaw << ','
        << point.angle << ','
        << point.speed << ','
        << point.s << ','
        << point.a;
    oss << "\"";  // 结束双引号
    return oss.str();
}
} // namespace planning
} // namespace zpollo
