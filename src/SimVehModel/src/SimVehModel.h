#include <gpscom/Gpscom.h>
#include <cansensor/chassis_state.h>
#include <cansensor/chassis_control.h>
#include <iostream>
#include <ros/ros.h>
#include <cmath>
#include <string>
#include "localization/localization.h" 
#include "control/control.h"
#include "chassis/chassis.h"
//#include <decision/msg_Decision2Ctrl.h>

extern cansensor::chassis_state g_vehicleStatusMsg_1;
extern gpscom::Gpscom g_locMsg_1;
extern cansensor::chassis_control g_cmd_1;

extern chassis::chassis g_vehicleStatusMsg;
extern localization::localization g_locMsg;
extern control::control g_cmd;


double GetCurrTime();
class SimVehModel{
    public:
        //params
        double T_VCU;                 // unit:s
        double T_EPS;                 // unit:s
        double l;                     // unit:m
        double steer_ratio; 
        double ts_;                   // unit:s
        double max_steeringwheel_angle_rad;          // unit:rad

        //Ros topic
        std::string loc_topic;
        std::string chassis_topic;
        std::string control_topic;
        //std::string decision_topic;

        //state
        double acc_last = 0.0;
        double steer_angle_last = 0.0;
        double acc_real = 0.0;
        double steer_angle_real = 0.0;
        double v_real = 0.0;
        double x = 0.0;
        double y = 0.0;
        double x_dot = 0.0;
        double y_dot = 0.0;

        //init pos
        double Xg = 0.0;   
        double Yg = 0.0;
        //must use float nums , otherwise 45/180 * 3.14 will be int calculate and will equal to 0!!!!
        double Psi = 0.0 / 180.0 * 3.141592653; //Ground Frame

        double Xg_dot = 0.0;
        double Yg_dot = 0.0;
        double heading_dot = 0.0;

        //calc rate for PC lose frame
        double current_timestamp_ = 0.0;
        double last_timestamp_ = 0.0;
        double mdl_update_rate_ = 100; //100Hz 0.01s
        
        void UpdateSimVehState(double steer_angle_cmd,double acc_cmd,int gear,int action_state,int parkstate);
        void LoadVehicleParams();
        
};
