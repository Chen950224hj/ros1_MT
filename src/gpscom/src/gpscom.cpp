#include<sstream>
#include "ros/ros.h"
#include <serial/serial.h>
#include "std_msgs/String.h"
#include "std_msgs/Int8.h"
#include "std_msgs/Empty.h"
#include <string>
#include<vector>
#include<cmath>
#include<cstdlib>  //string转化为double
#include<iomanip>  //保留有效小
#include <gpscom/Gpscom.h>
#include "nav_msgs/Odometry.h"
#include "tf/transform_broadcaster.h"
#include <geometry_msgs/PoseStamped.h>

#include <ctime>
#include <fstream>

static const char* version = "\n---------------------\nZL-DQ-KK-ZT115G-OOO-gpscom-1.3.0\n---------------------\n\n";
serial::Serial ser;
gpscom::Gpscom Gps_data;
double head;
bool send_mode;
//解析GPS  Heading,Pitch,RollAltitude,vel
void RecePro(std::string s , double& heading, double& pitch, double& roll, double& acc_x , double& acc_y,  double& acc_z , double& alti, double& vel, double& status)
{
    //分割有效数据，存入vector中
    std::vector<std::string> v;
    std::string s_check;
    std::string s_check_1;
    int check_1;
    int check_2;
    std::string::size_type pos1, pos2 , pos3 , pos4 , pos5;
    pos2 = s.find(",");
    pos1 = 0;
    pos3 = s.find("$");
    pos4 = s.find("*");
    pos5 = s.find("<CR><LF>");
    s_check = s.substr( pos3+1, pos4-1 );
    s_check_1 = s.substr( pos4+1, pos5-1 );
    while ( std::string::npos !=pos2 )
    {
        v.push_back( s.substr( pos1, pos2-pos1 ) );
        pos1 = pos2 + 1;
        pos2 = s.find(",",pos1);
        //ROS_INFO("V is %s\n",s.substr( pos1, pos2-pos1).data());
    }
    if ( pos1 != s.length() )
        v.push_back( s.substr( pos1 ));
  //ROS_INFO("----sizeof(v1)------- %d \n",v.size());
  //ROS_INFO("----(v1)------- %s \n",s.c_str());
  //ROS_INFO("----(v1_check)------- %s \n",s_check_1.c_str());
    if(v.size()>=24)
    {
    s_check_1 = s.substr( pos4+1, pos5-1 );
    s_check = s.substr( pos3+1, pos4-1 );  
    char check = 0 ;
    for (size_t i =0 ; i< s_check.length() ; i++)
    {
        check^= s_check[i];

    }
    check_1 = check;
    check_2 = std::stoi(s_check_1.c_str(), 0 , 16);
    //ROS_INFO("----(mode)------- %d------%d \n",check_1 , check_2);
        if (check_1 == check_2)
    {
    	heading = std::atof(v[3].c_str());
        pitch = std::atof(v[4].c_str());
        roll = std::atof(v[5].c_str());
        acc_x = std::atof(v[9].c_str());
        acc_y = std::atof(v[10].c_str());
        acc_z = std::atof(v[8].c_str());
        alti = std::atof(v[14].c_str());
        vel = std::atof(v[18].c_str());
        status = std::atof(v[21].c_str());
    }
    else
    {
    ROS_INFO("GPS——XOR-ERROR");
    time_t curtime;
    time(&curtime);
    tm* nowtime = localtime(&curtime);
    std::fstream g_log;
    g_log.open("//home/nvidia/work/Mining_truck_ws/logs/gps_error.log", std::ios::out |  std::ios::app);
    g_log.seekg(0,g_log.end);
    g_log<<1900+nowtime->tm_year<<"-"<<1+nowtime->tm_mon<<"-"<< nowtime->tm_mday<<"-"<<nowtime->tm_hour<< ":" << nowtime->tm_min << ":" << nowtime->tm_sec<< std::endl;
    g_log<<"串口乱码:"<< s <<  std::endl;
    g_log.close();
    }
    if (status != 42)
    {
    ROS_INFO("GPS_status_error：%f",status);
    time_t curtime;
    time(&curtime);
    tm* nowtime = localtime(&curtime);
    std::fstream g_log;
    g_log.open("//home/nvidia/work/Mining_truck_ws/logs/gps_error.log",std::ios::out | std::ios::app);
    g_log.seekg(0,g_log.end);
    g_log<<1900+nowtime->tm_year<<"-"<<1+nowtime->tm_mon<<"-"<< nowtime->tm_mday<<"-"<<nowtime->tm_hour<< ":" << nowtime->tm_min << ":" << nowtime->tm_sec<< std::endl;
    g_log<<"gps状态不固定:"<< status << std::endl;  
    g_log.close();
 
    }

    }

    //if (check_1 == check_2)
    //{
    //send_mode = true;
    //}
    //else
    //{
    //send_mode = false;
    //}
    //ROS_INFO("----(check_1)------- %d \n",check);
    //ROS_INFO("----(check_2)------- %d \n",check_2);

    if(v.size()>=4)
    {
    heading = std::atof(v[3].c_str());
    }
}
void RecePro1(std::string s , double& n, double& e)
{
    //分割有效数据，存入vector中
    std::vector<std::string> v;
    std::string::size_type pos1, pos2;
    pos2 = s.find(",");
    pos1 = 0;
    while ( std::string::npos !=pos2 )
    {
        v.push_back( s.substr( pos1, pos2-pos1 ) );
        pos1 = pos2 + 1;
        pos2 = s.find(",",pos1);
    }
    if ( pos1 != s.length() )
        v.push_back( s.substr( pos1 ));
    //ROS_INFO("----sizeof(v2)------- %d \n",v.size());

    if(v.size()>=4)
    {
        n = std::atof(v[2].c_str());
        e = std::atof(v[3].c_str());
    }
}
int main(int argc, char **argv)
{
  printf("%s", version);
    ros::init(argc, argv, "gps_com");
    ros::NodeHandle n;
    ros::AsyncSpinner spinner(1);
    spinner.start();
    int count = 1;
    double n1, e1;
    n1=0.0;
    e1=0.0;
    ros::Publisher gpsdata_publisher = n.advertise<gpscom::Gpscom>("gps_data", 1000);
    try
    {
        //串口设ser.setPort("/dev/ttyTHS0");
        //ser.setPort("/dev/ttyS0");
        ser.setPort("/dev/ttyTHS0");
        ser.setBaudrate(460800);
        serial::Timeout to = serial::Timeout::simpleTimeout(1000);
        ser.setTimeout(to);
        ser.open();
    }
    catch (serial::IOException& e)
    {
        ROS_ERROR_STREAM("Unable to open Serial Port!");
        return -1;
    }
    if (ser.isOpen())
    {
        ROS_INFO_STREAM("Serial Port initialized");
    }
    else
    {
        return -1;
    }
    geometry_msgs::Quaternion odom_quat;
    nav_msgs::Odometry odom;
    ser.flushInput(); 
    ros::Rate loop_rate(50);
    std::string strRece;
    while(ros::ok())
    {
        if (ser.available())
        {
            //1、读取串口信息：
            strRece = ser.read(ser.available());
            //ROS_INFO("new strRece are %s!\n",strRece.data());
            //2.截取GPCHC数据、解析
            //GPS起始标志
            std::string gstart = "$GPCHC";
            //GPS终止标志
            std::string gend="$GPNEU";
            //找起始标志
            std::string::size_type start = strRece.find(gstart);

            //如果没找到，丢弃这部分数据，但要留下最后2位,避免遗漏掉起始标志
            if ( start == -1)
            {
                //ROS_INFO("NOT finded start flag!\n");
                if (strRece.length() > 3){
                    //strRece = strRece.substr(strRece.length()-3);
                    //ROS_INFO("strRece are %s!\n",strRece.data());
                }
            }
             //如果找到了起始标志，开始找终止标志
            else
            {
            //找终止标志
                //ROS_INFO("finded start flag! posisiton is %d\n", start);
                std::string::size_type end = strRece.find(gend);
            //如果没找到，把起始标志开始的数据留下，前面的数据丢弃，然后跳出循环
                if (end == -1)
                {
                  double heading, pitch, roll, acc_x, acc_y, acc_z ,alti, vel, status;
                  RecePro(strRece.substr(start),heading,pitch,roll,acc_x,acc_y, acc_z ,alti,vel,status);
                  head = heading;
                  Gps_data.Heading = heading;
                  Gps_data.Pitch = pitch;
                  Gps_data.Roll = roll;
                  Gps_data.n = n1;
                  Gps_data.e = e1;
                  Gps_data.Altitude = alti;
                  Gps_data.vel = vel;
                  Gps_data.Status = status;
                  Gps_data.acc_x = acc_x*9.8;
                  Gps_data.acc_y = acc_y*9.8;
                  Gps_data.acc_z = acc_z;

                 }
                 //如果找到了终止标志，把这段有效的数据剪切给解析的函数，剩下的继续开始寻找
                 else
                 {
                    //ROS_INFO("finded start and end flag!\n");
                    int i = end;
                    //把有效的数据给解析的函数以获取经纬度
                   // double heading, pitch, roll, acc_x, acc_y, alti, vel, status;
                    //strRece = strRece.substr(start,end+2-start);
                    //ROS_INFO("1 valid strRece are %s!\n",strRece.substr(start,end+3-start).data());
                   double heading, pitch, roll, acc_x, acc_y, acc_z ,alti, vel, status;
                  RecePro(strRece.substr(start),heading,pitch,roll,acc_x,acc_y, acc_z ,alti,vel,status);
                  head = heading;
                  Gps_data.Heading = heading;
                  Gps_data.Pitch = pitch;
                  Gps_data.Roll = roll;
                  Gps_data.n = n1;
                  Gps_data.e = e1;
                  Gps_data.Altitude = alti;
                  Gps_data.vel = vel;
                  Gps_data.Status = status;
                  Gps_data.acc_x = acc_x*9.8;
                  Gps_data.acc_y = acc_y*9.8;
                  Gps_data.acc_z = acc_z;

                  }

            }    
            std::string gstart1 = "$GPNEU";
            std::string gend1="$GPCHC";
             //找起始标志
            std::string::size_type start1 = strRece.find(gstart1);
            //如果没找到，丢弃这部分数据，但要留下最后2位,避免遗漏掉起始标志
            if ( start1 == -1)
            {
                //ROS_INFO("NOT finded NEU start1 flag!\n");
            }
             //如果找到了起始标志，开始找终止标志
            else
            {
            //找终止标志
                //ROS_INFO("finded start1 flag! posisiton is %d\n", start1);
                std::string::size_type end1 = strRece.find(gend1);
            //如果没找到，把起始标志开始的数据留下，前面的数据丢弃，然后跳出循环
                if (end1 == -1)
                {
                  RecePro1(strRece.substr(start1),n1,e1);

                  Gps_data.n = n1;
                  Gps_data.e = e1;
                    //ROS_INFO("NOT finded end1 flag!\n");
                 }
                 //如果找到了终止标志，把这段有效的数据剪切给解析的函数，剩下的继续开始寻找
                 else
                 {
                    //ROS_INFO("finded start1 and end1 flag!\n");

                    int i = end1;
                    //把有效的数据给解析的函数以获取经纬度

                    //ROS_INFO("2 valid strRece are %s!\n",strRece.substr(start1,end1+3-start1).data());
                    RecePro1(strRece.substr(start1,end1+3-start1),n1,e1);
                    Gps_data.n = n1;
                    Gps_data.e = e1;
                  }

            }
//                    Gps_data.n = Gps_data.n-679+10;
//                    Gps_data.e = Gps_data.e-79 + 10-90;
            Gps_data.Heading = head;
            Gps_data.Heading = 90-Gps_data.Heading;
            Gps_data.Alive_Mode+=1;
            if (Gps_data.Alive_Mode == 61)
            {
                Gps_data.Alive_Mode = 1;
            }
            Gps_data.header.frame_id = "map";
            Gps_data.header.stamp = ros::Time::now();
            gpsdata_publisher.publish(Gps_data);
//            odom.header.stamp = ros::Time::now();
//            odom.header.frame_id = odom_frame_id;
//            odom.child_frame_id = base_frame_id;
//            odom.pose.pose.position.x = Gps_data.e;
//            odom.pose.pose.position.y = Gps_data.n;
//            odom.pose.pose.position.z = 0;
//            odom.pose.pose.orientation = odom_quat;
//            odom.twist.twist.linear.x = myOdomCaculateData.velocity_linear;
//            odom.twist.twist.angular.z = myOdomCaculateData.velocity_angular;
//            odom_pub.publish(odom);

            
            
            
            
        }


        ros::spinOnce();
        //6.22
        loop_rate.sleep();
        //6.22
        ++count;
    }

    ros::waitForShutdown();
    return 0;


}



