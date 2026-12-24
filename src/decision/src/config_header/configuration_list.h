#ifndef CONFIGURATION_LIST_H
#define CONFIGURATION_LIST_H

namespace zpollo {
    namespace decider{  

        namespace parameters{

            struct Vehicle
            {
                float length;
                float width;
                float height;
                float wheelBase;
                float rear_overhang;
                unsigned int code; 
            };

            struct AEB
            {
                int AEB_Enable;
                int AEB_SensorSource;
                std::string AEB_VehicleObstaclesTopic;
                float AEB_MinSpeed;
                float AEB_ReactionTime;
                float AEB_MaxDeceleration;
                float AEB_SafetyMargin;
                float AEB_TTC_Emergency;
                float AEB_TTC_Medium;
                float AEB_TTC_Mild;
                float AEB_TTC_Warning;
                float AEB_ConfirmFrames;
                float AEB_LateralMargin;
                float AEB_safety_distance;
            };

            struct Controller
            {
                float DestinationError;
                float SafeStopDistance;
                float SafeStopDec;
                float EmergStopDec;
                float StartAcc;  
                float FrictCoefficient;  
                float RoadLoadForwardSpeed; 
                float RoadLoadBackSpeed; 
                float RoadUnloadForwardSpeed; 
                float RoadUnloadBackSpeed; 
                float GripForwardSpeed; 
                float GripBackSpeed; 
                float ObstStopDist_20kmh; 
                float ObstStopDist_15kmh; 
                float ObstStopDist_10kmh; 
                float ObstStopDist_5kmh; 
                float MaxLineOffset;
                unsigned int BehaviorSwitch;

            };

            struct Threshold
            {
                unsigned int MainThreadFreq;
                unsigned int CommThreadFreq;
                unsigned int FileSaveCycles;
                unsigned int ObstRemoveTimes;
                unsigned int SpeedCkcTimes;  
                unsigned int HeartCkcTimes;                  
                float   SpeedThreshold;
                unsigned int Filenum;
                unsigned int LiftDriveTimes;
		        unsigned int HornTimes;
                unsigned int StartDelayTimes;
                unsigned int DebounceTimes;               
                unsigned int RollbackCkcTimes;               
                unsigned int RollbackSpeedThreshold;  
                unsigned int BrakePedalThreshold;               
                unsigned int DumpSpeedThreshold;               
                unsigned int DumpCkcTimes;               
                unsigned int DumpPositionCkcTimes;               
                unsigned int DumpHoldTimeThreshold; 
                float WallDetectStartDist;
                float WallDetectStopDist;              
                
            };

            struct Version
            {
                unsigned int SoftwareVersion_x;
                unsigned int SoftwareVersion_y;
                unsigned int SoftwareVersion_z;
                std::string SoftwareVersion;

            };

            struct narrow_road
            {
                float t_th;
                float a_max ;
                float a_min ;
                float alpha ;
                float beta ;
                float gamma ;
                float start_narrow_point_x ;
                float start_narrow_point_y;
                float over_narrow_point_x;
                float over_narrow_point_y ;
                float start_conflict_point_x ;
                float start_conflict_point_y;
                float over_conflict_point_x;
                float over_conflict_point_y ;
            };


        }//namespace parameters
    }
}

#endif //CONFIGURATION_LIST_H