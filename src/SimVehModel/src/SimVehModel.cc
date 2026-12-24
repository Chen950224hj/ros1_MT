#include "SimVehModel.h"

#include "proto/config.pb.h"
#include <google/protobuf/text_format.h>
#include <google/protobuf/io/zero_copy_stream_impl.h>

#include <unistd.h>
#include <string.h>
#include <errno.h>
#include <string>
#include <fstream>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <stdlib.h>
#include <decision/msg_Decision2Ctrl.h>



chassis::chassis g_vehicleStatusMsg;
localization::localization g_locMsg;
control::control g_cmd;

extern cansensor::chassis_state g_vehicleStatusMsg_1;
gpscom::Gpscom g_locMsg_1;
cansensor::chassis_control g_cmd_1;

//decision::msg_Decision2Ctrl msg_Decision2Ctrl;

double GetCurrTime()
{ 
    double time;
    struct timespec time1 = {0, 0};
    clock_gettime(CLOCK_REALTIME, &time1); 
    time = time1.tv_sec + int(time1.tv_nsec / 1000000) / 1000.0;
    return time;
}

double NormalizeAngle(const double angle) {
  double a = std::fmod(angle + M_PI, 2.0 * M_PI);
  if (a < 0.0) {
    a += (2.0 * M_PI);
  }
  return a - M_PI;
}

void SimVehModel::UpdateSimVehState(double steer_angle_cmd,double acc_cmd,int gear,int action_state,int parkstate){
    current_timestamp_ = GetCurrTime();
    mdl_update_rate_ = 1.0 / (current_timestamp_ - last_timestamp_);
    double max_update_rate = 1.0 / ts_ * 1.5;
    double min_update_rate = 1.0 / ts_ * 0.5;
    if(mdl_update_rate_ >= max_update_rate){
        mdl_update_rate_ = max_update_rate;
    }
    if(mdl_update_rate_ <= min_update_rate){
        mdl_update_rate_ = min_update_rate;
    }
    double ts = 1.0 / mdl_update_rate_;   //ts-----real    ts_------ref
    last_timestamp_ = current_timestamp_;
    //lon
    acc_real = acc_last + ts / T_VCU * (acc_cmd - acc_last);


    //if(fabs(acc_real) < 0.01 && acc_cmd == 0){
        //acc_real = 0.0;
        //v_real = 0.0;
    //}

    //lat
    steer_angle_real = steer_angle_last + ts / T_EPS * (steer_angle_cmd - steer_angle_last);
    if(steer_angle_real >= max_steeringwheel_angle_rad){
        steer_angle_real = max_steeringwheel_angle_rad;
    }
    if(steer_angle_real <= -max_steeringwheel_angle_rad){
        steer_angle_real = -max_steeringwheel_angle_rad;
    }
    printf("tar_angle is %f\n",steer_angle_cmd);
    printf("cur_angle is %f\n",steer_angle_real);
    printf("ts is %f\n",ts);
    printf("max_steeringwheel_angle_rad is %f\n",max_steeringwheel_angle_rad);
    printf("T_EPS is %f\n",T_EPS);

    /***********************************Low Accuracy Code********************************************/
    /* @brief : if use low accuracy code, please comment high acuracy code below 
    */
    Psi = Psi + ts * heading_dot ;
    std::cout<<"Psi: "<<Psi<<std::endl;
    Psi = NormalizeAngle(Psi);

    Xg = Xg + ts * Xg_dot;
    Yg = Yg + ts * Yg_dot;

    if(fabs(v_real) < 0.01 && acc_cmd <= 0){
        acc_real = 0.0;
        v_real = 0.0;

    }
    if (gear!=2){
        v_real = v_real + ts * acc_real;
        ROS_INFO("acc_real is %f",acc_real);
        if(v_real < 0.1 && acc_cmd <= 0){
            acc_real = 0.0;
            v_real = 0.0;

        }
    }
    if (gear==2){
        v_real = v_real - ts * acc_real;
        if(v_real > -0.1 && acc_cmd <= 0){
            acc_real = 0.0;
            v_real = 0.0;
        }
    }


    //v_real = std::max(v_real, 0.01); //speed protection

    Xg_dot = v_real * cos(Psi);
    Yg_dot = v_real * sin(Psi);
    heading_dot = tan(steer_angle_real/steer_ratio) / l * v_real;
    /***********************************Low Accuracy Code********************************************/

    /***********************************High Accuracy Code********************************************/
    /* @brief : if use high accuracy code, please comment low acuracy code upon 
    */
    // double intermidiate_phi =
    //     Psi + 0.5 * ts * v_real * tan(steer_angle_real/steer_ratio) / l ;
    // Psi = Psi + ts * (v_real + 0.5 * ts * acc_real) * tan(steer_angle_real/steer_ratio) / l ;
    // std::cout<<"Psi: "<<Psi<<std::endl;
    // Psi = NormalizeAngle(Psi);
    // Xg = Xg + ts * (v_real + 0.5 * ts * acc_real) * std::cos(intermidiate_phi);
    // Yg = Yg + ts * (v_real + 0.5 * ts * acc_real) * std::sin(intermidiate_phi);

    // v_real = v_real + ts * acc_real;
    // v_real = std::max(v_real, 0.01); //speed protection

    // Xg_dot = v_real * cos(Psi);
    // Yg_dot = v_real * sin(Psi);
    // heading_dot = tan(steer_angle_real/steer_ratio) / l * v_real;
    /***********************************High Accuracy Code********************************************/
    
    g_vehicleStatusMsg.timestamp = GetCurrTime();
    g_vehicleStatusMsg.speed = v_real;
    g_vehicleStatusMsg.acceleration = acc_real;
    g_vehicleStatusMsg.steering_wheel_rate = (steer_angle_real - steer_angle_last)/ts;
    g_vehicleStatusMsg.steering_wheel_angle = steer_angle_real;


    //g_vehicleStatusMsg_1.timestamp = GetCurrTime();

    //g_vehicleStatusMsg_1.ActualCurverature = -1*atan(steer_angle_real)*1000000/5175;
    g_vehicleStatusMsg_1.ActualCurverature = (steer_angle_real);//此处转换成曲率
    // g_vehicleStatusMsg_1.current_driving_state = 1;
    g_vehicleStatusMsg_1.ADCU_Drive_Mode = 1;
    g_vehicleStatusMsg_1.Auto_Drive_Ready = 1;
    g_vehicleStatusMsg_1.ADCU_WagonBoxPos = action_state;
    // g_vehicleStatusMsg_1.current_driving_state = 1;
    // g_vehicleStatusMsg_1.wagon_status = action_state;
    g_vehicleStatusMsg_1.ActualGear = gear;
    g_vehicleStatusMsg_1.park_status = parkstate;
    acc_last = acc_real;
    steer_angle_last = steer_angle_real;

    g_locMsg.timestamp = GetCurrTime();

    g_locMsg.positionX = Xg;
    g_locMsg.positionY = Yg;
    g_locMsg.positionZ = 1.0;

    g_locMsg.velX = Xg_dot;
    g_locMsg.velY = Yg_dot;
    g_locMsg.velZ = 0.0;

    g_locMsg.accX = acc_real * cos(Psi);
    g_locMsg.accY = acc_real * sin(Psi);
    g_locMsg.accZ = 0.0;

    g_locMsg.heading = Psi*180/3.14;

    g_locMsg.acc_vrf_X = acc_real;
    g_locMsg.acc_vrf_Y = tan(steer_angle_real/steer_ratio) / l * v_real * v_real;
    g_locMsg.acc_vrf_Z = 0.0;

    g_locMsg.angular_vel_vrf_X = 0.0;
    g_locMsg.angular_vel_vrf_Y = 0.0;
    g_locMsg.angular_vel_vrf_Z = heading_dot;


    //g_locMsg_1.timestamp = GetCurrTime();
    g_locMsg_1.header.frame_id = "map";
    g_locMsg_1.header.stamp = ros::Time::now();
    g_locMsg_1.e = Xg;
    g_locMsg_1.n = Yg;
    g_locMsg_1.Status = 42;
    g_locMsg_1.Altitude = 1;

    //g_locMsg_1.positionZ = 0.0;

    g_locMsg_1.vel = v_real;
    //g_locMsg_1.velY = Yg_dot;
    //g_locMsg_1.velZ = 0.0;

    //g_locMsg_1.accX = acc_real * cos(Psi);
    //g_locMsg_1.accY = acc_real * sin(Psi);
    //g_locMsg_1.accZ = 0.0;

    g_locMsg_1.Heading = Psi*180/3.141592653;



    std::cout<<"X:   "<<Xg<<std::endl;
    std::cout<<"Y:   "<<Yg<<std::endl;
    std::cout<<"x':   "<<x_dot<<std::endl;
    std::cout<<"y':   "<<y_dot<<std::endl;
    std::cout<<"v:   "<<v_real<<std::endl;
    std::cout<<"acc:   "<<acc_real<<std::endl;
    std::cout<<"ts:   "<<ts<<std::endl;
}

void SimVehModel::LoadVehicleParams(){
    //read config from file
    int fd = open("./src/SimVehModel/config/config.pb.txt", O_RDONLY);   //here ./ stand for your curr path in terminal
    if (fd < 0)
    {
        printf("WJZProtoTest.pb.txt:%s \n",strerror(errno));
        return;
    }
    google::protobuf::io::FileInputStream fileInput(fd);
    msgType:: config config_;;
    google::protobuf::TextFormat::Parse(&fileInput, &config_);
    
    T_EPS = config_.vehicle_params().t_eps();
    T_VCU = config_.vehicle_params().t_vcu();
    l = config_.vehicle_params().l();
    steer_ratio = config_.vehicle_params().steer_ratio();
    ts_ = config_.vehicle_params().ts();
    max_steeringwheel_angle_rad = config_.vehicle_params().max_steeringwheel_angle_rad();
    loc_topic = config_.ros_topic().loc_topic();
    chassis_topic = config_.ros_topic().chassis_topic();
    control_topic = config_.ros_topic().control_topic();
    Xg = config_.vehicle_params().x_init();
    Yg = config_.vehicle_params().y_init();
    Psi = config_.vehicle_params().psi_init()/57.3;

    v_real = 0;
    acc_last = 0.0;
    acc_real = 0.0;

    std::cout<<"t_eps: "<<config_.vehicle_params().t_eps()<<std::endl;
    std::cout<<"control_topic: "<<control_topic<<std::endl;
}
