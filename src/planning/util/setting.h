#ifndef SETTING_H
#define SETTING_H

#include <iostream>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/ini_parser.hpp>
#include <boost/filesystem.hpp>


namespace zpollo{
namespace planning{

class Settings
{
    public:
        // Default constructor
        Settings();

        // Load configuration from INI file
        void loadINIFile(const std::string &filename);

        // Create initial INI file
        void createINIFile(const std::string &filename);

        double road_tansition_distance;
        double access_road_distance;
        double LatErrorThresholdMode1;
        double LatErrorThresholdMode2;

        int PlanningThreadFrequency;
        int LoggingRecordFrequency;
        float Publish2ControlFrequency;
        float Publish2DecisionFrequency;
        float Publish2ObstacleFrequency;
        float Publish2MQTTFrequency;
        float Publish2RecordFrequency;
};
}
}

#endif
