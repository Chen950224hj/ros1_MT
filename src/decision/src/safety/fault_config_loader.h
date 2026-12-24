#ifndef FAULT_CONFIG_LOADER_H
#define FAULT_CONFIG_LOADER_H

#include <string>
#include <unordered_map>
#include <mutex>
#include "fault_upload_utils.h"

struct GlobalParam {
    int report_freq = 1;
    int max_msg_num = 1000;
};

struct FaultConfig {
    FaultLevel level = LE_UNKNOWN;
    std::string name;
    std::string desc;
};

extern std::unordered_map<std::string, FaultConfig> g_fault_config;
extern GlobalParam g_global_param;
extern std::mutex g_config_mutex;

bool loadGlobalParam(const std::string& cfgPath);
bool loadSingleConfig(const std::string& cfgPath);
bool verifyConfig();
bool loadHierarchyConfig();
bool getFaultConfig(const std::string& code, FaultLevel& level, std::string& name, std::string& desc);

#endif // FAULT_CONFIG_LOADER_H