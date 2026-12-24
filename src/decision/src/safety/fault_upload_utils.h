#ifndef FAULT_UPLOAD_UTILS_H
#define FAULT_UPLOAD_UTILS_H

#include <string>
#include <ros/ros.h>

enum FaultLevel {
    LE_UNKNOWN,
    LE_WARN,
    LE_GENERAL,
    LE_ERROR
};

uint64_t SafeStrToUll(const std::string& s);
std::string trim(const std::string &s);
std::string cleanAllSpace(const std::string &s);
std::string unicodeToUtf8(const std::string &src);
std::string rosTimeToString(const ros::Time& t);
FaultLevel strToLevel(const std::string& levelStr);

#endif // FAULT_UPLOAD_UTILS_H
