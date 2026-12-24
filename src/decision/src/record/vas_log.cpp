#include "vas_log.h"

#include <fstream>
#include <istream>
#include <iostream>
#include <sys/stat.h>
#include <sys/types.h>

#include "../util/common.h"
#include "../util/my_typedef.h"

namespace logging = boost::log;
namespace src = boost::log::sources;
namespace sinks = boost::log::sinks;
namespace keywords = boost::log::keywords;

std::ofstream trace_file;

void initLog()
{
    std::string file_path = std::string(get_current_dir_name()) + "/logs/Decision/";
    auto sink = logging::add_file_log(
        keywords::file_name = file_path + "%Y-%m-%d-%H:%M:%S_decision.log",
        keywords::rotation_size = 10 * 1024 * 1024,
        keywords::time_based_rotation = sinks::file::rotation_at_time_point(0, 0, 0),
        keywords::format = "[%TimeStamp%]: %Severity% %Message%");
    logging::add_console_log(std::clog, keywords::format = "%TimeStamp%: %Severity% %Message%");
    logging::add_common_attributes();

    /*支持滚动删除 */
    sink->locked_backend()->set_file_collector(sinks::file::make_collector(
        keywords::target = file_path,
        keywords::max_size = 200 * 1024 * 1024,
        keywords::min_free_space = 200 * 1024 * 1024));

    sink->locked_backend()->scan_for_files();
}
