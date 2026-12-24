#include "ros/ros.h"
#include "geometry_msgs/Twist.h"
#include "tf/transform_broadcaster.h"
#include <geometry_msgs/PoseStamped.h>
#include <visualization_msgs/Marker.h>

#include "nav_msgs/Odometry.h"
#include "std_msgs/Float32.h"

//string
#include <string>
//cos,sin
#include <math.h>

//1008
#include <gpscom/Gpscom.h>

#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <termios.h>
#include <errno.h>
#include <string.h>
#include <unistd.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <nav_msgs/Path.h>
#include <mqtt/GPSData.h>

#include "vehicle_plan/Point.h" // 替换为适当的包含路径
#include "vehicle_plan/Plan_2_mqtt.h"

ros::Subscriber  path1_sub;
ros::Subscriber  path2_sub;

double truck_1_position_x;
double truck_1_position_y;
double truck_1_position_z;
double truck_1_pose_r;
double truck_1_pose_p;
double truck_1_pose_y;

double truck_2_position_x;
double truck_2_position_y;
double truck_2_position_z;
double truck_2_pose_r;
double truck_2_pose_p;
double truck_2_pose_y;

double truck_3_position_x;
double truck_3_position_y;
double truck_3_position_z;
double truck_3_pose_r;
double truck_3_pose_p;
double truck_3_pose_y;

double truck_4_position_x;
double truck_4_position_y;
double truck_4_position_z;
double truck_4_pose_r;
double truck_4_pose_p;
double truck_4_pose_y;

static const char* version = "\n---------------------\n矿卡-Base Controller-V1.1-20240711\n---------------------\n\n";

struct OdomCaculateData
{
    //motor params
    double speed_ratio=0.000176; //unit: m/encode
    double wheel_distance=1.75; //unit: m
    double encode_sampling_time=0.04; //unit: s
    //odom result
    double position_x=0.0; //unit: m
    double position_y=0.0; //unit: m
    double position_z=0.0;
    double oriention_x=0.0; //unit: rad
    double oriention_y=0.0; //unit: rad
    double oriention_z=0.0; //unit: rad
    double velocity_linear=0.0; //unit: m/s
    double velocity_angular=0.0; //unit: rad/s
}myOdomCaculateData;

struct OdomCaculateData myOdomCaculateData_1;

//更新里程计信息
//void callback_1(const gpscom::Gpscom & Gps_data)
//{
//    myOdomCaculateData.position_z=1;
//    myOdomCaculateData.position_x =(Gps_data.e) ;//- 733809; //unit: m
//    myOdomCaculateData.position_y =Gps_data.n ;//- 439607.4; //unit: m
//    myOdomCaculateData.oriention = (Gps_data.Heading)*M_PI/180.0; //unit: rad
//}
void callback_750(const mqtt::GPSData & msg)
{
    myOdomCaculateData.position_z = 1;// Gps_data.Altitude - height;
    myOdomCaculateData.position_x = msg.position[0];//Gps_data.e; //unit: m
    myOdomCaculateData.position_y = msg.position[1]; //unit: m
    myOdomCaculateData.oriention_z = (msg.position[3])*M_PI/180.0; //unit: rad
}

void callback_550(const mqtt::GPSData & msg)
{
    myOdomCaculateData_1.position_z = 1;// Gps_data.Altitude - height;
    myOdomCaculateData_1.position_x = msg.position[0];//Gps_data.e; //unit: m
    myOdomCaculateData_1.position_y = msg.position[1]; //unit: m
    myOdomCaculateData_1.oriention_z = (msg.position[3])*M_PI/180.0; //unit: rad
}

void TruckGPS1Callback(const gpscom::Gpscom & Gps_data)
{
    truck_1_position_z = 1;
   truck_1_position_x =(Gps_data.e) ;//- 733809; //unit: m
   truck_1_position_y =Gps_data.n ;//- 439607.4; //unit: m

    truck_1_pose_r = 0; //unit: rad
    truck_1_pose_p = 0; //unit: rad
    truck_1_pose_y = (Gps_data.Heading)*M_PI/180.0; //unit: rad
}

void TruckGPS2Callback(const mqtt::GPSData & msg)
{
    truck_2_position_x = msg.position[0];
    truck_2_position_y = msg.position[1] ;//- 733809; //unit: m
    truck_2_position_z = msg.position[2] ;//- 439607.4; //unit: m
//    truck_2_pose_r = (msg.pose[0])*M_PI/180.0; //unit: rad
//    truck_2_pose_p = (msg.pose[1])*M_PI/180.0; //unit: rad
    truck_2_pose_r = 0; //unit: rad
    truck_2_pose_p = 0; //unit: rad
    truck_2_pose_y = (msg.position[3])*M_PI/180.0; //unit: rad
}

void TruckGPS3Callback(const mqtt::GPSData & msg)
{
    truck_3_position_x = msg.position[0];
    truck_3_position_y = msg.position[1] ;//- 733809; //unit: m
    truck_3_position_z = msg.position[2] ;//- 439607.4; //unit: m
//    truck_3_pose_r = (msg.pose[0])*M_PI/180.0; //unit: rad
//    truck_3_pose_p = (msg.pose[1])*M_PI/180.0; //unit: rad
    truck_3_pose_r = 0; //unit: rad
    truck_3_pose_p = 0; //unit: rad
    truck_3_pose_y = (msg.position[3])*M_PI/180.0; //unit: rad
}

void TruckGPS4Callback(const mqtt::GPSData & msg)
{
    truck_4_position_x = msg.position[0];
    truck_4_position_y = msg.position[1] ;//- 733809; //unit: m
    truck_4_position_z = msg.position[2] ;//- 439607.4; //unit: m
    truck_4_pose_r = 0; //unit: rad
    truck_4_pose_p = 0; //unit: rad
    truck_4_pose_y = (msg.position[3])*M_PI/180.0; //unit: rad
}

void path1_callback(const vehicle_plan::Plan_2_mqtt msg) {
    truck_3_position_z = 1;
   truck_3_position_x =(msg.current_x) ;//- 733809; //unit: m
   truck_3_position_y =(msg.current_y) ;//- 439607.4; //unit: m

    truck_3_pose_r = 0; //unit: rad
    truck_3_pose_p = 0; //unit: rad
    truck_3_pose_y = msg.current_yaw; //unit: rad

}

void path2_callback(const vehicle_plan::Plan_2_mqtt msg) {

    truck_2_position_x = msg.current_x;
    truck_2_position_y = msg.current_y ;//- 733809; //unit: m
    truck_2_position_z = 1 ;//- 439607.4; //unit: m
//    truck_2_pose_r = (msg.pose[0])*M_PI/180.0; //unit: rad
//    truck_2_pose_p = (msg.pose[1])*M_PI/180.0; //unit: rad
    truck_2_pose_r = 0; //unit: rad
    truck_2_pose_p = 0; //unit: rad
    truck_2_pose_y = msg.current_yaw; //unit: rad
}


int main(int argc, char **argv)
{
  ros::init(argc, argv, "base_controller");
  ros::NodeHandle n;

  printf("%s", version);

  //std::string odom_pub_topic = "odom";
  std::string odom_frame_id = "map";
  std::string base_frame_id = "base_footprint";

  //ros::Publisher odom_pub= n.advertise<nav_msgs::Odometry>(odom_pub_topic, 20);



  ros::Subscriber truck_gps1_sub = n.subscribe("/gps_data", 1000, TruckGPS1Callback);
  ros::Subscriber truck_gps2_sub = n.subscribe("truck1_pos", 1000, TruckGPS2Callback);
  ros::Subscriber truck_gps3_sub = n.subscribe("truck2_pos", 1000, TruckGPS3Callback);
  ros::Subscriber truck_gps4_sub = n.subscribe("truck3_pos", 1000, TruckGPS4Callback);
  ros::Subscriber sub_750 = n.subscribe("/digger1_pos", 20,callback_750);
  ros::Subscriber sub_550 = n.subscribe("/digger2_pos", 20,callback_550);

  path1_sub = n.subscribe("/plan_info_mqtt" ,1, path1_callback);
  path2_sub = n.subscribe("/plan_info_mqtt_1" ,1, path2_callback);


  //ros::Subscriber sub_1 = n.subscribe("/gps_data", 20,callback_1);
  //ros::Publisher path_pub = n.advertise<nav_msgs::Path>("/gpsTrack",1, true);

  static tf::TransformBroadcaster odom_broadcaster_1;
  static tf::TransformBroadcaster odom_broadcaster_2;
  static tf::TransformBroadcaster odom_broadcaster_3;
  static tf::TransformBroadcaster odom_broadcaster_4;

  geometry_msgs::TransformStamped odom_trans_1;
  geometry_msgs::TransformStamped odom_trans_2;
  geometry_msgs::TransformStamped odom_trans_3;
  geometry_msgs::TransformStamped odom_trans_4;

  nav_msgs::Odometry odom;

  geometry_msgs::Quaternion odom_quat_1;
  geometry_msgs::Quaternion odom_quat_2;
  geometry_msgs::Quaternion odom_quat_3;
  geometry_msgs::Quaternion odom_quat_4;


  static tf::TransformBroadcaster odom_broadcaster750;
  static tf::TransformBroadcaster odom_broadcaster550;
  geometry_msgs::TransformStamped odom_trans750;
  geometry_msgs::TransformStamped odom_trans550;
  geometry_msgs::Quaternion odom_quat750;
  geometry_msgs::Quaternion odom_quat550;



  //nav_msgs::Odometry odom;
//  geometry_msgs::PoseStamped this_pose_stamped;
//  nav_msgs::Path path;
  float covariance[36] = {0,   0,    0,     0,     0,     0,  // covariance on gps_x
                            0,  0, 0,     0,     0,     0,  // covariance on gps_y
                            0,  0,    0, 0,     0,     0,  // covariance on gps_z
                            0,  0,    0,     0, 0,     0,  // large covariance on rot x
                            0,  0,    0,     0,     0, 0,  // large covariance on rot y
                            0,  0,    0,     0,     0,     0};  // large covariance on rot z
  //load covariance matrix
//  for(int i = 0; i < 36; i++)
//  {
//      odom.pose.covariance[i] = covariance[i];
//  }

  ros::Publisher truck_label_pub = n.advertise<visualization_msgs::Marker>("TEXT_VIEW_FACING", 10);
  ros::Publisher truck_label_pub_1 = n.advertise<visualization_msgs::Marker>("TEXT_VIEW_FACING_1", 10);
  ros::Publisher truck_label_pub_2 = n.advertise<visualization_msgs::Marker>("TEXT_VIEW_FACING_2", 10);
  ros::Publisher truck_label_pub_3 = n.advertise<visualization_msgs::Marker>("TEXT_VIEW_FACING_3", 10);
  ros::Publisher truck_label_pub_4 = n.advertise<visualization_msgs::Marker>("TEXT_VIEW_FACING_4", 10);
  ros::Publisher truck_label_pub_5 = n.advertise<visualization_msgs::Marker>("TEXT_VIEW_FACING_5", 10);

  visualization_msgs::Marker truck1, truck2, truck3 , truck4 , digger1 , digger2;

  truck1.header.frame_id="truck_1/base_footprint";
  truck1.header.stamp = ros::Time::now();
  truck1.ns = "basic_shapes";
  truck1.action = visualization_msgs::Marker::ADD;
  truck1.pose.orientation.w = 1.0;
  truck1.pose.position.z = 10;
  truck1.id = 1;
  truck1.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
  truck1.scale.x = 9;
  truck1.scale.y = 9;
  truck1.scale.z = 9;
  truck1.color.b = 0;
  truck1.color.g = 1.0f;
  truck1.color.r = 0;
  truck1.color.a = 1;
  truck1.text = "Truck-own";

  truck2.header.frame_id="truck_2/base_footprint";
  truck2.header.stamp = ros::Time::now();
  truck2.ns = "basic_shapes";
  truck2.action = visualization_msgs::Marker::ADD;
  truck2.pose.orientation.w = 1.0;
  truck2.pose.position.z = 10;
  truck2.id = 2;
  truck2.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
  truck2.scale.x = 3;
  truck2.scale.y = 3;
  truck2.scale.z = 3;
  truck2.color.b = 0;
  truck2.color.g = 1.0f;
  truck2.color.r = 0;
  truck2.color.a = 1;
  truck2.text = "Truck-02";

  truck3.header.frame_id="truck_3/base_footprint";
  truck3.header.stamp = ros::Time::now();
  truck3.ns = "basic_shapes";
  truck3.action = visualization_msgs::Marker::ADD;
  truck3.pose.orientation.w = 1.0;
  truck3.pose.position.z = 10;
  truck3.id = 3;
  truck3.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
  truck3.scale.x = 3;
  truck3.scale.y = 3;
  truck3.scale.z = 3;
  truck3.color.b = 0;
  truck3.color.g = 1.0f;
  truck3.color.r = 0;
  truck3.color.a = 1;
  truck3.text = "Truck-03";
  
  truck4.header.frame_id="truck_4/base_footprint";
  truck4.header.stamp = ros::Time::now();
  truck4.ns = "basic_shapes";
  truck4.action = visualization_msgs::Marker::ADD;
  truck4.pose.orientation.w = 1.0;
  truck4.pose.position.z = 10;
  truck4.id = 3;
  truck4.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
  truck4.scale.x = 3;
  truck4.scale.y = 3;
  truck4.scale.z = 3;
  truck4.color.b = 0;
  truck4.color.g = 1.0f;
  truck4.color.r = 0;
  truck4.color.a = 1;
  truck4.text = "Truck-04";
  
  digger1.header.frame_id="digger750pro/base_footprint";
  digger1.header.stamp = ros::Time::now();
  digger1.ns = "basic_shapes";
  digger1.action = visualization_msgs::Marker::ADD;
  digger1.pose.orientation.w = 1.0;
  digger1.pose.position.z = 10;
  digger1.id = 3;
  digger1.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
  digger1.scale.x = 6;
  digger1.scale.y = 6;
  digger1.scale.z = 6;
  digger1.color.b = 0;
  digger1.color.g = 1.0f;
  digger1.color.r = 0;
  digger1.color.a = 1;
  digger1.text = "Excavator-750";
  
  digger2.header.frame_id="digger550/base_footprint";
  digger2.header.stamp = ros::Time::now();
  digger2.ns = "basic_shapes";
  digger2.action = visualization_msgs::Marker::ADD;
  digger2.pose.orientation.w = 1.0;
  digger2.pose.position.z = 10;
  digger2.id = 3;
  digger2.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
  digger2.scale.x = 6;
  digger2.scale.y = 6;
  digger2.scale.z = 6;
  digger2.color.b = 0;
  digger2.color.g = 1.0f;
  digger2.color.r = 0;
  digger2.color.a = 1;
  digger2.text = "Excavator-550";


  ros::Rate loop_rate(20.0);

  while(ros::ok())
  {
            //odom_oriention trans to odom_quat
            /*odom_quat = tf::createQuaternionMsgFromYaw(myOdomCaculateData.oriention);*///yaw trans quat
            //pub tf(odom->base_footprint)
//            odom_trans.header.stamp = ros::Time::now();
//            odom_trans.header.frame_id = odom_frame_id;
//            odom_trans.child_frame_id = base_frame_id;
//            odom_trans.transform.translation.x = myOdomCaculateData.position_x;
//            odom_trans.transform.translation.y = myOdomCaculateData.position_y;
//            odom_trans.transform.rotation = odom_quat;
//            odom_trans.transform.translation.z = myOdomCaculateData.position_z;
//            odom_broadcaster.sendTransform(odom_trans);

            //pub odom
            //odom.header.stamp = ros::Time::now();
            //odom.header.frame_id = odom_frame_id;
            //odom.child_frame_id = base_frame_id;
            //odom.pose.pose.position.x = myOdomCaculateData.position_x;
            //odom.pose.pose.position.y = myOdomCaculateData.position_y;
            //odom.pose.pose.position.z = myOdomCaculateData.position_z;
            //odom.pose.pose.orientation = odom_quat;
            //odom.twist.twist.linear.x = myOdomCaculateData.velocity_linear;
            //odom.twist.twist.angular.z = myOdomCaculateData.velocity_angular;

      odom_quat750 = tf::createQuaternionMsgFromRollPitchYaw(0,0,myOdomCaculateData.oriention_z);
      odom_quat550 = tf::createQuaternionMsgFromRollPitchYaw(0,0,myOdomCaculateData_1.oriention_z);
      // odom_quat = q;
      //pub tf(odom->base_footprint)
      odom_trans750.header.stamp = ros::Time::now();
      odom_trans750.header.frame_id = "map";
      odom_trans750.child_frame_id = "digger750pro/base_footprint";
      odom_trans750.transform.translation.x = myOdomCaculateData.position_x;
      odom_trans750.transform.translation.y = myOdomCaculateData.position_y;
      odom_trans750.transform.rotation = odom_quat750;
      odom_trans750.transform.translation.z = myOdomCaculateData.position_z;
      odom_broadcaster750.sendTransform(odom_trans750);

      odom_trans550.header.stamp = ros::Time::now();
      odom_trans550.header.frame_id = "map";
      odom_trans550.child_frame_id = "digger550/base_footprint";
      odom_trans550.transform.translation.x = myOdomCaculateData_1.position_x;
      odom_trans550.transform.translation.y = myOdomCaculateData_1.position_y;
      odom_trans550.transform.rotation = odom_quat550;
      odom_trans550.transform.translation.z = myOdomCaculateData_1.position_z;
      odom_broadcaster550.sendTransform(odom_trans550);


            odom_quat_1 = tf::createQuaternionMsgFromRollPitchYaw(truck_1_pose_r, truck_1_pose_p, truck_1_pose_y);
            odom_quat_2 = tf::createQuaternionMsgFromRollPitchYaw(truck_2_pose_r, truck_2_pose_p, truck_2_pose_y);
            odom_quat_3 = tf::createQuaternionMsgFromRollPitchYaw(truck_3_pose_r, truck_3_pose_p, truck_3_pose_y);
            odom_quat_4 = tf::createQuaternionMsgFromRollPitchYaw(truck_4_pose_r, truck_4_pose_p, truck_4_pose_y);
            //odom_pub.publish(odom);

            odom_trans_1.header.stamp = ros::Time::now();
            odom_trans_1.header.frame_id = "map";
            odom_trans_1.child_frame_id = "truck_1/base_footprint";
            odom_trans_1.transform.translation.x = truck_1_position_x;
            odom_trans_1.transform.translation.y = truck_1_position_y;
            odom_trans_1.transform.translation.z = 0.0;

//            odom_trans_1.transform.translation.z = truck_1_position_z;
            odom_trans_1.transform.rotation = odom_quat_1;
            odom_broadcaster_1.sendTransform(odom_trans_1);

            odom_trans_2.header.stamp = ros::Time::now();
            odom_trans_2.header.frame_id = "map";
            odom_trans_2.child_frame_id = "truck_2/base_footprint";
            odom_trans_2.transform.translation.x = truck_2_position_x;
            odom_trans_2.transform.translation.y = truck_2_position_y;
            odom_trans_2.transform.translation.z = 0.0;

//            odom_trans_2.transform.translation.z = truck_2_position_z;
            odom_trans_2.transform.rotation = odom_quat_2;
            odom_broadcaster_2.sendTransform(odom_trans_2);

            odom_trans_3.header.stamp = ros::Time::now();
            odom_trans_3.header.frame_id = "map";
            odom_trans_3.child_frame_id = "truck_3/base_footprint";
            odom_trans_3.transform.translation.x = truck_3_position_x;
            odom_trans_3.transform.translation.y = truck_3_position_y;
            odom_trans_3.transform.translation.z = 0.0;
            odom_trans_3.transform.rotation = odom_quat_3;
            odom_broadcaster_3.sendTransform(odom_trans_3);
            
            odom_trans_4.header.stamp = ros::Time::now();
            odom_trans_4.header.frame_id = "map";
            odom_trans_4.child_frame_id = "truck_4/base_footprint";
            odom_trans_4.transform.translation.x = truck_4_position_x;
            odom_trans_4.transform.translation.y = truck_4_position_y;
            odom_trans_4.transform.translation.z = 0.0;
            odom_trans_4.transform.rotation = odom_quat_4;
            odom_broadcaster_4.sendTransform(odom_trans_4);

//        if (path_pub.getNumSubscribers() > 0)
//        {


//            this_pose_stamped.header.frame_id = odom_frame_id;
//            this_pose_stamped.pose.position.x = myOdomCaculateData.position_x;
//            this_pose_stamped.pose.position.y = myOdomCaculateData.position_y;
//            this_pose_stamped.pose.position.z = myOdomCaculateData.position_z;
//            this_pose_stamped.pose.orientation = odom_quat;

//            path.poses.push_back(this_pose_stamped);
//            path.header.frame_id = odom_frame_id;
//        }

//        path_pub.publish(path);
            truck1.header.frame_id="truck_1/base_footprint";
            truck1.header.stamp = ros::Time::now();
            truck1.pose.position.x = 0;
            truck1.pose.position.y = 0;
            truck_label_pub.publish(truck1);
            
            truck2.header.frame_id="truck_2/base_footprint";            
            truck2.header.stamp = ros::Time::now();
            truck2.pose.position.x = 0;
            truck2.pose.position.y = 0;
            truck_label_pub_1.publish(truck2);
            
            truck3.header.frame_id="truck_3/base_footprint";            
            truck3.header.stamp = ros::Time::now();
            truck3.pose.position.x = 0;
            truck3.pose.position.y = 0;
            truck_label_pub_2.publish(truck3);
            
            truck4.header.frame_id="truck_4/base_footprint";            
            truck4.header.stamp = ros::Time::now();
            truck4.pose.position.x = 0;
            truck4.pose.position.y = 0;
            truck_label_pub_3.publish(truck4);
            
  	    digger1.header.frame_id="digger750pro/base_footprint";
            digger1.header.stamp = ros::Time::now();
            digger1.pose.position.x = 0;
            digger1.pose.position.y = 0;
            truck_label_pub_4.publish(digger1);
            
            digger2.header.frame_id="digger550/base_footprint";
            digger2.header.stamp = ros::Time::now();
            digger2.pose.position.x = 0;
            digger2.pose.position.y = 0;
            truck_label_pub_5.publish(digger2);




            ros::spinOnce();
            loop_rate.sleep();
  }
  return 0;
}
