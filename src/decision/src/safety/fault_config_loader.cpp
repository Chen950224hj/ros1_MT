#include "fault_config_loader.h"
#include <ros/ros.h>
#include <json/json.h>
#include <fstream>
#include <unordered_set>
#include <vector>
#include <unistd.h>

static std::string GetConfigDir()
{
    const std::string kRosRunPath = std::string(get_current_dir_name()) + "/src/decision/config/";

    if (access(kRosRunPath.c_str(), R_OK) == 0)
        return kRosRunPath;

    const std::string kDevelPath = std::string(get_current_dir_name()) + "/../../src/decision/config/";
    if (access(kDevelPath.c_str(), R_OK) == 0)
        return kDevelPath;

    return kRosRunPath;
}

static std::string resolveConfigPath(const std::string& fileName)
{
    return GetConfigDir() + fileName;
}

bool loadGlobalParam(const std::string& cfgPath)
{
    std::lock_guard<std::mutex> lock(g_config_mutex);
    std::ifstream ifs(cfgPath);
    if (!ifs.is_open())
    {
        ROS_WARN("全局参数文件打开失败: %s，使用默认参数", cfgPath.c_str());
        return false;
    }
    Json::Value root;
    Json::CharReaderBuilder builder;
    builder.settings_["allowComments"] = false;
    builder.settings_["strictRoot"] = true;
    std::string errMsg;
    if (!Json::parseFromStream(builder, ifs, &root, &errMsg))
    {
        ROS_ERROR("解析全局参数失败: %s", errMsg.c_str());
        ifs.close();
        return false;
    }
    ifs.close();
    if (root.isMember("report_freq") && root["report_freq"].isInt())
        g_global_param.report_freq = root["report_freq"].asInt();
    if (root.isMember("max_msg_num") && root["max_msg_num"].isInt())
        g_global_param.max_msg_num = root["max_msg_num"].asInt();
    ROS_INFO("加载全局参数成功：上报频率=%d, 最大消息数=%d",
             g_global_param.report_freq, g_global_param.max_msg_num);
    return true;
}

bool loadSingleConfig(const std::string& cfgPath)
{
    std::lock_guard<std::mutex> lock(g_config_mutex);
    std::ifstream ifs(cfgPath);
    if (!ifs.is_open())
    {
        ROS_WARN("配置文件打开失败: %s", cfgPath.c_str());
        return false;
    }
    Json::Value root;
    Json::CharReaderBuilder builder;
    builder.settings_["allowComments"] = false;
    builder.settings_["strictRoot"] = true;
    std::string errMsg;
    if (!Json::parseFromStream(builder, ifs, &root, &errMsg))
    {
        ROS_ERROR("解析配置 %s 失败", cfgPath.c_str());
        ifs.close();
        return false;
    }
    ifs.close();
    Json::Value::Members codeList = root.getMemberNames();
    for (const auto& code : codeList)
    {
        Json::Value item = root[code];
        if (!item.isObject())
        {
            ROS_ERROR("故障码 %s 格式错误：必须为JSON对象", code.c_str());
            continue;
        }
        if (!item.isMember("level") || !item.isMember("desc"))
        {
            ROS_ERROR("故障码 %s 缺少 level 或 desc 字段", code.c_str());
            continue;
        }
        std::string level_raw = item["level"].asString();
        FaultConfig cfg;
        cfg.level = strToLevel(level_raw);
        cfg.name  = item.isMember("name") ? item["name"].asString() : "";
        cfg.desc  = item["desc"].asString();
        g_fault_config[code] = cfg;
    }
    return true;
}

bool verifyConfig()
{
    std::lock_guard<std::mutex> lock(g_config_mutex);
    std::unordered_set<std::string> codeSet;
    for (const auto& pair : g_fault_config)
    {
        if (codeSet.count(pair.first))
        {
            ROS_ERROR("重复故障码: %s", pair.first.c_str());
            return false;
        }
        if (pair.second.desc.empty())
        {
            ROS_ERROR("故障码 %s 描述为空", pair.first.c_str());
            return false;
        }
        if (pair.second.level == LE_UNKNOWN)
        {
            ROS_ERROR("故障码 %s 等级非法", pair.first.c_str());
            return false;
        }
        codeSet.insert(pair.first);
    }
    return true;
}

bool loadHierarchyConfig()
{
    // ROS_WARN(">>> loadHierarchyConfig() 被调用了! <<<");
    // std::string base_path = "/home/nvidia/work/Mining_truck_ws/src/decision/config/";
    loadGlobalParam(resolveConfigPath("global_param.json"));
    g_fault_config.clear();
    bool globalOk = loadSingleConfig(resolveConfigPath("global_config.json"));
    std::vector<std::string> moduleFiles = {
        resolveConfigPath("fault_cansensor.json"),
        resolveConfigPath("fault_ctrl.json"),
        resolveConfigPath("fault_decision.json"),
        resolveConfigPath("fault_mqtt.json"),
        resolveConfigPath("fault_plan.json"),
        resolveConfigPath("fault_scheduling.json"),
        resolveConfigPath("fault_sensor.json"),
        resolveConfigPath("fault_veh.json")
    };
    for (const auto& f : moduleFiles)
        loadSingleConfig(f);
    bool cfgValid = verifyConfig();
    if (!cfgValid)
        ROS_WARN("配置存在非法项，仅加载合法数据");
    if (!globalOk && g_fault_config.empty())
    {
        ROS_ERROR("所有配置文件加载失败");
        return false;
    }
    ROS_WARN("初始配置加载完成，故障码总数: %zu", g_fault_config.size());
    // for(const auto& p : g_fault_config)
    //     ROS_WARN("加载故障码: %s level=%d desc=%s", p.first.c_str(), p.second.level, p.second.desc.c_str());
    return true;
}

bool getFaultConfig(const std::string& code, FaultLevel& level, std::string& name, std::string& desc)
{
    std::lock_guard<std::mutex> lock(g_config_mutex);
    auto iter = g_fault_config.find(code);
    if (iter == g_fault_config.end())
    {
        ROS_WARN("未知故障码: %s", code.c_str());
        return false;
    }
    level = iter->second.level;
    name  = iter->second.name;
    desc  = iter->second.desc;
    return true;
}
