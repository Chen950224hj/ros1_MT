#ifndef SpeedCtl_H
#define SpeedCtl_H

#include <fstream>
#include <map>
#include <string>
#include<sstream>
#include "ros/ros.h"
#include<math.h>
#include<cmath>

class SpeedCtl
{
private:
    double Acc_before = 0;
    double Dec_before = 0;
    double a_before = 0;
    double speedup_flag;
    double speeddown_flag;
    double speeddown_flag2;
    std::map<int, std::map<int, double>> CalibrationTable;
    double linearInterpolate(double x, double x0, double y0, double x1, double y1); 
    double interpolateLinear(const std::vector<double>& x, const std::vector<double>& y, double xi);
    std::map<int, std::map<int, double>> readCalibrationTable(const std::string& filename);
    double getAcc(std::map<int, std::map<int, double>> table,double v, double a);
    double getDec(double a);
    std::tuple<double,double> handleCtl(double Acc ,double Dec, double pitch, double a_need);
    std::tuple<double,double> delay(double Acc, double Dec, double pitch);


public:
    SpeedCtl();
    // double para_apitch = 0.75; //坡度补偿修正量
    double para_KAcc = 0.8; //油门参数
    double para_KDec = 0.6; //刹车参数
    double para_AccSmooth = 0.8; //油门保持参数
    double delayRemaining = 4; //油门转刹车衰减时间
    
    std::tuple<double,double> getSpeedCtl(double delta_v , double gps_v , double pitch, double tar_v);
   
    
};



#endif
