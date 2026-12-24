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
serial::Serial ser;
gpscom::Gpscom Gps_data;
double heading,head , pitch, roll, lat, lon, alti, vel, status;
//解析GPS  Heading,Pitch,RollAltitude,vel
void RecePro(std::string s , double& heading, double& pitch, double& roll, double& lat , double& lon, double& alti, double& vel, double& status)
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
        //ROS_INFO("V is %s\n",s.substr( pos1, pos2-pos1).data());
    }
    if ( pos1 != s.length() )
        v.push_back( s.substr( pos1 ));
  ROS_INFO("----sizeof(v1)------- %d \n",v.size());
    if(v.size()>=22)
    {
    heading = std::atof(v[3].c_str());
        pitch = std::atof(v[4].c_str());
        roll = std::atof(v[5].c_str());
        lat = std::atof(v[10].c_str());
        lon = 0;
        alti = 0;
        vel = std::atof(v[18].c_str());
        status = std::atof(v[21].c_str());
    }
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
        //串口设置
        ser.setPort("/dev/ttyS1");
        ser.setBaudrate(115200);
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
    ros::Rate loop_rate(10);
    std::string strRece;
    std::string strRece1;
    std::string strRece2;


    while(ros::ok())
    {
        if (ser.available())
        {
            //1、读取串口信息：
            strRece = ser.read(ser.available());
            strRece1 += strRece;
            strRece2 += strRece;
            //ROS_INFO("new strRece are %s!\n",strRece.data());
            //2.截取GPCHC数据、解析
            //GPS起始标志
            std::string gstart = "GPCHC";
            //GPS终止标志
            std::string gend="GPNEU";
            int i = 0 ,start = -1 ,end =-1 ;
            while ( i < strRece1.length() )
            {
                start = strRece1.find(gstart);
                if ( start == -1)
                {
                    if (strRece1.length() > 4)
                        strRece1 = strRece1.substr(strRece1.length()-5);
                        break;
                }
                else
                {
                    end = strRece1.find(gend);
                    if (end == -1 || end < start)
                    {
                        if (end != 0)
                        strRece1 = strRece1.substr(start);
                        break;
                    }
                    else
                    {
                        //i = end;
                        double heading, pitch, roll, lat, lon, alti, vel, status;
                        RecePro(strRece1.substr(start,end+3-start),heading,pitch,roll,lat,lon,alti,vel,status);
                        Gps_data.Heading = heading;
                        head = heading;
                        Gps_data.Pitch = pitch;
                        Gps_data.Roll = roll;
                        Gps_data.n = n1;
                        Gps_data.e = e1;
                        Gps_data.Altitude = alti;
                        Gps_data.vel = vel;
                        Gps_data.Status = status;
                        Gps_data.acc_y = lat;
                        strRece1 = strRece1.substr(strRece1.length()-1);
                        break;
                    }
                }
            }

            std::string gstart1 = "GPNEU";
            std::string gend1="GPCHC";
            int start1 = -1 ,end1 =-1 ;
            while ( i < strRece2.length() )
            {
                start1 = strRece2.find(gstart1);
                if ( start1 == -1)
                {
                    if (strRece2.length() > 4)
                        strRece2 = strRece2.substr(strRece2.length()-5);
                        break;
                }
                else
                {
                    end1 = strRece2.find(gend1);
                    if (end1 == -1 || end1 < start1)
                    {
                        if (end1 != 0)
                        strRece2 = strRece2.substr(start1);
                        break;
                    }
                    else
                    {
                        //i = end1;
                        RecePro1(strRece2.substr(start1,end1+3-start1),n1,e1);
                        Gps_data.n = n1;
                        Gps_data.e = e1;
                        strRece2 = strRece2.substr(strRece2.length()-1);
                        break;
                    }
                }
            }
            Gps_data.Heading = head;
            Gps_data.Heading = 90-Gps_data.Heading;
            //printf("Gps_data %f\n",Gps_data.Heading);
            gpsdata_publisher.publish(Gps_data);

        }


        ros::spinOnce();
        //6.22
        loop_rate.sleep();

    }

    ros::waitForShutdown();
    return 0;


}



