#include "lon_controller.h"
#include "ros/ros.h"
#include <cmath>
#include <iostream>
#include<math.h>

std::tuple<double,double,int,int>  lon_controller::Lon_Controller(double tgt_v,double gps_v,double gps_pitch,double next_angle,int load_status,int drive_mode_state,double max_v,double plan_v)
{
    //Outputs outputs;
    double brake;
    double throttle;    
    double tgacc=fabs(tgt_v)-fabs(gps_v);    
    double speed_up_flag =1.0;
    double speed_down_flag =1.0;
    if (max_v > 2.7 && gps_pitch < -1){
        speed_up_flag = fabs(max_v/2.7)*0.85;
        //speed_down_flag = fabs(max_v/2.7)*1.1;
    }
    if (max_v > 2.7 && gps_pitch > 1){
        speed_up_flag = fabs(max_v/2.7)*1;
        //speed_down_flag = fabs(max_v/2.7)*1.1;
    }
    //判断是否卡住并发布异常
    if (abs(plan_v) >= 0.05 && abs(gps_v) <= 0.2){
        stucking_flag = stucking_flag + 1;       
        //ROS_INFO("stucking_flag is %d",stucking_flag);
        if (stucking_flag  >= 150){
            is_stuck=1;
        }
    }
    else{
        is_stuck=0;
        stucking_flag = 0;
    }
    //仿真模式
    if (drive_mode_state == 4){
        if (tgt_v * gps_v < 0){
            brake =- 1*fabs(tgacc);
            throttle = 0;
            //ROS_INFO("brake is %f",tgt_v);
        }
        else{
            //ROS_INFO("normal");
            tgacc=tgacc+9.8*sin(gps_pitch/57.3);
            if (tgacc > 0){
                throttle=tgacc;
                brake=0;
                //ROS_INFO("tgt_v is %f",tgt_v);
            }
            else{
                throttle = 0;
                brake = tgacc;
            }
            //ROS_INFO("cal_throttle is %f",throttle);
        }
        brake = limit_fun(brake,-10.0,0.0);
        throttle = limit_fun(throttle,0.0,100);

        //ROS_INFO("outputs_throttle is %f",throttle);
        //return outputs;
    }
    //实际模式
    if (drive_mode_state == 1 || drive_mode_state == 3){
        //ROS_INFO("actual");
        if (load_status == 1){                  //      空载
            //ROS_INFO("unload");
            if (tgt_v * gps_v < 0){
                brake =- 1*fabs(tgacc);
                throttle = 0;
            }
            else{
                if (tgacc >= 0){
                    brake = 0;
                    if (stucking_flag >= 25){
                        //ROS_INFO("stucking_flag is %d",stucking_flag);
                        throttle = throttle + 5;
                        throttle = limit_fun(throttle,20.0,60.0);
                        //ROS_INFO("stuck");
                    }
                    else{
                        if (fabs(gps_pitch) < 1 && fabs(tgt_v) < 0.6){
                            throttle=int(gps_pitch)+15;  //油门0%～100%
                        }
                        else if (gps_pitch > 1 && fabs(tgt_v) < 0.6){
                            throttle = 10+fabs(gps_pitch)*2;
                        }
                        else{
                            throttle = ((6*int(gps_pitch)+46)*tgacc+int(gps_pitch)+11) * speed_up_flag;
                            /*ROS_INFO("gps_pitch is %f",gps_pitch);
                            //ROS_INFO("tgacc is %f",tgacc);
                            //ROS_INFO("speed_up_flag is %f",speed_up_flag);
                            //ROS_INFO("throttle is %f",throttle);*/
                        }
                   }
               }
                if (tgacc < 0){
                    if (throttle > (10-int(gps_pitch))){
                        throttle = throttle - (10-int(gps_pitch));
                        brake = 0;
                    }
                    else{
                        throttle = 0;
                        brake = 1.2*tgacc*speed_up_flag;
                        if (gps_pitch < 0){
                            brake = brake+0.1*int(gps_pitch);
                        }
                    }

                }
           }
        }
        if (load_status == 2){              //重载
            if (fabs(gps_v) < 0.05 && tgacc > 0 && gps_pitch < 1){
                gps_pitch = 1;
            }
            if (fabs(gps_pitch) < 1){        //平路重载
                if (tgacc >= 0){
                    brake = 0;
                    if (fabs(tgt_v) < 0.4){
                        throttle = 20;
                    }
                    else{
                        throttle = 98*tgacc + 20;
                    }
                }
                else{
                    if (throttle > 10){
                        throttle = throttle -10;
                        brake = 0;
                    }
                    else{
                        throttle = 0;
                        brake = 3*tgacc;
                    }
                }
            }
            else if (gps_pitch >= 1){       //上坡重载
                if (tgacc > 0){
                    brake = 0;
                    if (stucking_flag >=25){
                        throttle = throttle+5;
                        throttle = limit_fun(throttle,35.0,80.0);
                    }
                    else{
                        throttle = 46*fabs(tgt_v);
                    }
                    if (tgt_v > 2 && next_angle < 2.0/57.0){
                        throttle = 100;
                    }
                    throttle = limit_fun(throttle,35.0,100.0);
                }
                else if (tgacc <= 0){
                    brake = 0;
                    if (tgacc >= -0.12 || throttle <=35){
                        throttle = 35;//(1+tgacc/0.12)*throttle;
                    }
                    else{
                        throttle = throttle - 10;
                    }
                }
            }
            else if (gps_pitch <= -1){      //下坡重载
                if (tgacc >= 0){
                    brake=0;
                    throttle = 0;
                }
                else{
                    throttle = 0;
                    brake = 6*tgacc;
                }
            }
        }
        //减速度滤波
        if (brake < 0 && brake > -0.3){
            brake = 0;
        }
        brake = limit_fun(brake,-10.0,0.0);
        throttle = limit_fun(throttle,0.0,100.0);
    }

    //ROS_INFO("pubthrottle is %f",throttle);
    return std::make_tuple(throttle,brake,is_stuck,stucking_flag);

}



double lon_controller::limit_fun(double Var,double min_num,double max_num)
{
    if(Var >= max_num){
        Var = max_num;
    }
    if(Var <= min_num){
        Var = min_num;
    }
    else{
        Var = Var;
    }
    return Var;
    //ROS_INFO("Var is %f",Var);

}
double lon_controller::stuck_clc(int plan_mode){
    if (plan_mode != 0){
        is_stuck = 0;
        stucking_flag = 0;
    }
}
