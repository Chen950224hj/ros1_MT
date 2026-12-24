#include "setting.h"
using namespace zpollo::planning;


Settings::Settings()
{
    // const std::string ConfigDir = "./src/planning/config";
    const std::string ConfigDir = "./src/planning/config";

    // Check and create Config directory
    if (!boost::filesystem::exists(ConfigDir))
    {
        boost::filesystem::create_directory(ConfigDir);
    }

    // Initialize the INI file
    const std::string iniFile = ConfigDir + "/planning.ini";
    if (!boost::filesystem::exists(iniFile))
    {
        createINIFile(iniFile);
    }

    // Load settings from INI file
    loadINIFile(iniFile);
}

void Settings::loadINIFile(const std::string &filename)
{
    boost::property_tree::ptree pt;
    try
    {
        boost::property_tree::ini_parser::read_ini(filename, pt);

        road_tansition_distance = pt.get<double>("distance.road_tansition_distance", 1.0);
        access_road_distance = pt.get<double>("distance.access_road_distance", 10.0);
        LatErrorThresholdMode1 = pt.get<double>("distance.LatErrorThresholdMode1", 10000.0);
        LatErrorThresholdMode2 = pt.get<double>("distance.LatErrorThresholdMode2", 10000.0);
        
        PlanningThreadFrequency = pt.get<int>("frequency.PlanningThreadFrequency", 10);
        LoggingRecordFrequency = pt.get<int>("frequency.LoggingRecordFrequency", 100);
        Publish2ControlFrequency = pt.get<float>("frequency.Publish2ControlFrequency", 100);
        Publish2DecisionFrequency = pt.get<float>("frequency.Publish2DecisionFrequency", 100);
        Publish2ObstacleFrequency = pt.get<float>("frequency.Publish2ObstacleFrequency", 100);
        Publish2MQTTFrequency = pt.get<float>("frequency.Publish2MQTTFrequency", 1);
        Publish2RecordFrequency = pt.get<float>("frequency.Publish2RecordFrequency", 1);
    }
    catch(const std::exception& e)
    {
        std::cerr << e.what() << '\n';
    }
}

void Settings::createINIFile(const std::string &filename)
{
    boost::property_tree::ptree pt;

    pt.add("distance.road_tansition_distance", "1.0");
    pt.add("distance.access_road_distance", "10.0");
    pt.add("distance.LatErrorThresholdMode1", "10000.0");
    pt.add("distance.LatErrorThresholdMode2", "3.0");

    pt.add("frequency.PlanningThreadFrequency", "10");
    pt.add("frequency.LoggingRecordFrequency", "100");
    pt.add("frequency.Publish2ControlFrequency", "100");
    pt.add("frequency.Publish2DecisionFrequency", "100");
    pt.add("frequency.Publish2ObstacleFrequency", "100");
    pt.add("frequency.Publish2MQTTFrequency", "1");
    pt.add("frequency.Publish2RecordFrequency", "1");

    boost::property_tree::ini_parser::write_ini(filename, pt);
    std::cout << "INI file has been created: " << filename << std::endl;
}

