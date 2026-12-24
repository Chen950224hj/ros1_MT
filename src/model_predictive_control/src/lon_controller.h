#ifndef LON_controller_H
#define LON_controller_H
#include <cmath>
#include <tuple>
//#include "datadefine.h"

class lon_controller
{
public:
    //lon_controller();
    //Outputs Lon_Controller(double tgt_v,double gps_v,double gps_pitch,double next_angle,int load_status,int drive_mode_state);

    std::tuple<double,double,int,int>  Lon_Controller(double tgt_v,double gps_v,double gps_pitch,double next_angle,int load_status,int drive_mode_state,double max_v,double plan_v);
    int is_stuck = 0;
    int stucking_flag = 0;
    double stuck_clc(int plan_mode);
private:
    double limit_fun(double Var,double min_num,double max_num);
    
    
};

#endif // LON_controller_H
