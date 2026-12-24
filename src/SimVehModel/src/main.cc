#include "SimVehModel.h"
#include <ros/ros.h>
//#include "localization/localization.h"
//#include "control/control.h"
#include <iostream>
#include "proto/config.pb.h"
#include <gpscom/Gpscom.h>
#include <cansensor/chassis_control.h>
#include <decision/TruckState.h>
#include <decision/msg_Decision2Ctrl.h>

int flag = 0;
int gear = 0;
int drive_flag = 0;
int action_state = 0;
int parkstate = 0;
SimVehModel simVehMdl;
int Drive_mode = 0;
int simulate_flag = 0;
cansensor::chassis_state g_vehicleStatusMsg_1;

void msgcback(const cansensor::chassis_control &msg)
{   
    if (msg.TargetThrottle > 0)
    {
        g_cmd.acceleration = msg.TargetThrottle;
    }
    else
    {
        g_cmd.acceleration = msg.TargetDec;
    }
    //printf("acc=\n",g_cmd.acceleration);
    gear = msg.TargetGear;
    // gear = 0;

    parkstate = msg.Parkcmd;
    g_cmd.steer_wheel_angle = msg.TargetCurverature; //此处应转换为转角，单位弧度
}

void decision_CallBack(const decision::TruckState &msg)
{
    if (msg.drive_mode_state == 4){
        simulate_flag = 1;
    }
    else{
        simulate_flag = 0;
    }
}

void action_CallBack(const decision::msg_Decision2Ctrl &msg)
{
    if (msg.dump_action == 0){
        action_state = 0;
    }
    else if (msg.dump_action ==1){
        action_state = 2;
    }
    else if (msg.dump_action ==2 ||msg.dump_action == 4 ){
        action_state = 2;
    }
    else if (msg.dump_action ==3){
        action_state = 0;
    }
    //printf("msg.dump_action = %d\n",msg.dump_action);
}

int main(int argc, char **argv){
    // ROS publish node init
    ros::init(argc, argv, "Sim_Vehicle_Model");
    ros::NodeHandle Sim_Veh_node;
    simVehMdl.LoadVehicleParams(); //get the ros topic name before start subscribe, otherwise error occur
    //ros::Publisher chassis_pub = Sim_Veh_node.advertise<chassis::chassis>(simVehMdl.chassis_topic, 20);
    //ros::Publisher loc_pub = Sim_Veh_node.advertise<gpscom::Gpscom>(simVehMdl.loc_topic,20);
    //ros::Subscriber cmd_sub = Sim_Veh_node.subscribe(simVehMdl.control_topic, 20, msgcback);


    ros::Publisher chassis_pub = Sim_Veh_node.advertise<cansensor::chassis_state>(simVehMdl.chassis_topic, 20);
    ros::Publisher loc_pub = Sim_Veh_node.advertise<gpscom::Gpscom>(simVehMdl.loc_topic,20);
    ros::Subscriber cmd_sub = Sim_Veh_node.subscribe(simVehMdl.control_topic, 20, msgcback);

    ros::Subscriber decision_sub = Sim_Veh_node.subscribe("truck_state" ,20, decision_CallBack);
    ros::Subscriber decision2ctrl_sub = Sim_Veh_node.subscribe("msg_decision2ctrl" ,20, action_CallBack);

    ros::Rate loopRate(1.0 / simVehMdl.ts_);
    ROS_INFO("ZL-DQ-KK-ZT115G-OOO-simulation-1.0.0");

while (Sim_Veh_node.ok()){
    //simVehMdl.LoadVehicleParams();
    
    if(simulate_flag == 1){
        loc_pub.publish(g_locMsg_1);
        chassis_pub.publish(g_vehicleStatusMsg_1);
        simVehMdl.UpdateSimVehState(g_cmd.steer_wheel_angle,g_cmd.acceleration,gear,action_state,parkstate);
        flag =1;
        printf("flag=1\n");
        }
    if(simulate_flag == 0 && flag == 1 ){

        flag = 0;
        simVehMdl.LoadVehicleParams();
        printf("flag=0\n");
    }

    ros::spinOnce();
    loopRate.sleep();
}
return 0;
}
