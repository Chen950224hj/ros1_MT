#include "hybrid_a_star/hybrid_a_star_flow.h"
#include "hybrid_a_star/cubic_spline.h"
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include <model_predictive_control/tracking_control.h>
#include <ctime>
#include <fstream>
#include <iomanip>
gpscom::Gpscom gps_info;
double mpc_range;
decision::msg_Decision2Plan_Trigger plan_trigger;
ros::Publisher init_pose_pub_;
ros::Publisher goal_pose_pub_;
ros::Publisher trigger_pub_;
ros::Publisher map_pub_;
mqtt::GPSData digger1;
mqtt::GPSData digger2;
mqtt::GPSData truck1;
mqtt::GPSData truck2;
mqtt::GPSData truck3;
bool state_plan ;
std::vector<std::vector<double>> w_h_points(2);
std::vector<std::vector<double>> w_h_points_1(2);

//vector<vector<double>> w_h_path(4);

double Mod2Pi(const double &x) {
    double v = fmod(x, 2 * M_PI);

    if (v < -M_PI) {
        v += 2.0 * M_PI;
    } else if (v > M_PI) {
        v -= 2.0 * M_PI;
    }

    return v;
}

void set_wall(double x , double y , double yaw)
{
    for (float i = 0;i<=50.0;i+=0.2)
    {
        w_h_points[0].push_back((x-3.1*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-3.1*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x-3.1*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-3.1*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x-3.5*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-3.5*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x-3.5*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-3.5*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
    }
}

void set_wall_1(double x , double y , double yaw)
{
    for (float i = 0;i<=50.0;i+=0.2)
    {
        w_h_points_1[0].push_back((x-3.1*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points_1[1].push_back((y-3.1*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points_1[0].push_back((x-3.1*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points_1[1].push_back((y-3.1*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points_1[0].push_back((x-3.5*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points_1[1].push_back((y-3.5*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points_1[0].push_back((x-3.5*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points_1[1].push_back((y-3.5*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
    }
}

void set_veh(double x , double y , double yaw)
{
    for (float i = 0;i<=2.8;i+=0.2)
    {
        w_h_points[0].push_back((x-3.2*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-3.2*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x-3.2*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-3.2*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x+7.2*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y+7.2*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x+7.2*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y+7.2*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
    }
    for (float i = 0;i<=3.1;i+=0.2)
    {
        w_h_points[0].push_back((x-2.6*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y-2.6*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
        w_h_points[0].push_back((x+2.6*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y+2.6*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
    }
    for (float i = 0;i<=7.1;i+=0.2)
    {
        w_h_points[0].push_back((x-2.6*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y-2.6*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
        w_h_points[0].push_back((x+2.6*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y+2.6*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
    }
}
void set_digger(double x , double y , double yaw , double w , double l)
{
    for (float i = 0;i<=w;i+=0.2)
    {
        w_h_points[0].push_back((x-l*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-l*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x-l*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y-l*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x+l*std::cos(yaw*M_PI/180.0))-i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y+l*std::sin(yaw*M_PI/180.0))-i*std::sin((yaw+90)*M_PI/180.0));
        w_h_points[0].push_back((x+l*std::cos(yaw*M_PI/180.0))+i*std::cos((yaw+90)*M_PI/180.0));
        w_h_points[1].push_back((y+l*std::sin(yaw*M_PI/180.0))+i*std::sin((yaw+90)*M_PI/180.0));
    }
    for (float i = 0;i<=l;i+=0.2)
    {
        w_h_points[0].push_back((x-w*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y-w*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
        w_h_points[0].push_back((x+w*std::cos((yaw+90)*M_PI/180.0))-i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y+w*std::sin((yaw+90)*M_PI/180.0))-i*std::sin((yaw)*M_PI/180.0));
        w_h_points[0].push_back((x-w*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y-w*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
        w_h_points[0].push_back((x+w*std::cos((yaw+90)*M_PI/180.0))+i*std::cos((yaw)*M_PI/180.0));
        w_h_points[1].push_back((y+w*std::sin((yaw+90)*M_PI/180.0))+i*std::sin((yaw)*M_PI/180.0));
    }
}



void digger1_CallBack(const mqtt::GPSData & Gps_data)
{
    digger1 = Gps_data;
}
void digger2_CallBack(const mqtt::GPSData & Gps_data)
{
    digger2 = Gps_data;
}
void truck1_CallBack(const mqtt::GPSData & Gps_data)
{
    truck1 = Gps_data;
}
void truck2_CallBack(const mqtt::GPSData & Gps_data)
{
    truck2 = Gps_data;
}
void truck3_CallBack(const mqtt::GPSData & Gps_data)
{
    truck3 = Gps_data;
}



void gpsCallBack(const gpscom::Gpscom & Gps_data)
{
    gps_info = Gps_data;
}

void mpcCallBack(const model_predictive_control::tracking_control & data)
{
    double theta;
    theta = Mod2Pi(std::atan2(data.tar_y-data.cur_y ,data.tar_x - data.cur_x ));
        theta = std::abs(Mod2Pi(Mod2Pi(theta) - Mod2Pi(data.cur_yaw)));
        theta = std::abs(std::sin(theta));
        //ROS_INFO( "\033[1;32m  -->mpc_out_of_range:%f \033[0m\n" ,theta*sqrt(pow(data.cur_x - data.tar_x,2) + pow(data.cur_y - data.tar_y,2)) );

        if (data.Drive_mode == 1  && data.arrived_flag ==0 && theta*sqrt(pow(data.cur_x - data.tar_x,2) + pow(data.cur_y - data.tar_y,2)) > 0.8 )
    {
        mpc_range = sqrt(pow(data.cur_x - data.tar_x,2) + pow(data.cur_y - data.tar_y,2));

    ROS_INFO( "\033[1;32m  -->mpc_out_of_range:%f \033[0m\n" ,theta*sqrt(pow(data.cur_x - data.tar_x,2) + pow(data.cur_y - data.tar_y,2)) );
        //state_plan = false;
    }
//        if (data.arrived_flag ==1 && plan_trigger.tgt_type == 4)
//    {
//        plan_trigger.tgt_type = 9;
//        trigger_pub_.publish(plan_trigger);
//        plan_trigger.tgt_type = 100;
//    //ROS_INFO( "\033[1;32m  -->mpc_out_of_range:%f \033[0m\n" ,theta*sqrt(pow(data.cur_x - data.tar_x,2) + pow(data.cur_y - data.tar_y,2)) );
//        //state_plan = false;
//    }


}

void decisionCallBack(const decision::msg_Decision2Plan_Trigger & msg_Decision2Plan)
{
    long double i;
    if(msg_Decision2Plan.plan_mode == 1)
    {
        plan_trigger = msg_Decision2Plan;
        geometry_msgs::PoseWithCovarianceStamped init_pose_stamped;
        float covariance[36] = {0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.06853892326654787};  // large covariance on rot z 
        init_pose_stamped.header.frame_id = "map";
        init_pose_stamped.header.stamp = ros::Time::now();
        init_pose_stamped.pose.pose.position.x = gps_info.e;
        i = gps_info.e;
        init_pose_stamped.pose.pose.position.y = gps_info.n;
        init_pose_stamped.pose.pose.orientation = tf::createQuaternionMsgFromYaw(gps_info.Heading*M_PI/180.0);
         for(int i = 0; i < 36; i++)
     {
         init_pose_stamped.pose.covariance[i] = covariance[i];
     } 
        init_pose_pub_.publish(init_pose_stamped);
        geometry_msgs::PoseStamped goal_pose_stamped;
        goal_pose_stamped.header.frame_id = "map";
        goal_pose_stamped.header.stamp = ros::Time::now();
        goal_pose_stamped.pose.position.x = msg_Decision2Plan.tgt_x;
        goal_pose_stamped.pose.position.y = msg_Decision2Plan.tgt_y;
        goal_pose_stamped.pose.orientation = tf::createQuaternionMsgFromYaw(msg_Decision2Plan.tgt_yaw*M_PI/180.0);
//        if (msg_Decision2Plan.tgt_type == 4)
//        {
//            goal_pose_stamped.pose.position.x = (msg_Decision2Plan.tgt_x+3.1*std::cos(msg_Decision2Plan.tgt_yaw*M_PI/180.0));
//            goal_pose_stamped.pose.position.y = (msg_Decision2Plan.tgt_y+3.1*std::sin(msg_Decision2Plan.tgt_yaw*M_PI/180.0));
//            goal_pose_stamped.pose.orientation = tf::createQuaternionMsgFromYaw(msg_Decision2Plan.tgt_yaw*M_PI/180.0);
//            goal_pose_pub_.publish(goal_pose_stamped);
//        }
//        else
//        {
            goal_pose_pub_.publish(goal_pose_stamped);

//        }
        //goal_pose_pub_.publish(goal_pose_stamped);
        w_h_points[0].clear();
        w_h_points[1].clear();
        if (msg_Decision2Plan.tgt_type == 2 || msg_Decision2Plan.tgt_type == 4 )
        {
            set_wall(msg_Decision2Plan.tgt_x , msg_Decision2Plan.tgt_y , msg_Decision2Plan.tgt_yaw);
        }

        if ( msg_Decision2Plan.tgt_type == 5 )
        {
            set_wall(gps_info.e , gps_info.n , gps_info.Heading);
        }
        set_veh(truck1.position[0],truck1.position[1],truck1.position[3]);
        set_veh(truck2.position[0],truck2.position[1],truck2.position[3]);
        set_veh(truck3.position[0],truck3.position[1],truck3.position[3]);
        set_digger(digger1.position[0],digger1.position[1],digger1.position[3] , 4.4 , 4.4 );
        set_digger(digger2.position[0],digger2.position[1],digger2.position[3] , 4.4 , 4.4 );
        time_t curtime;
        time(&curtime);
        tm* nowtime = localtime(&curtime);
        std::fstream g_log;
        g_log.open("//home/nvidia/work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
        g_log.seekg(0,g_log.end);
        int buf_len = g_log.tellg();
        static std::ofstream f_log;
        if (buf_len/1024 < 20480)
        {
            g_log<<1900+nowtime->tm_year<<"-"<<1+nowtime->tm_mon<<"-"<< nowtime->tm_mday<<"-"<<nowtime->tm_hour<< ":" << nowtime->tm_min << ":" << nowtime->tm_sec<<endl;
            g_log<<"初始位置："<< fixed << setprecision(8)<<gps_info.e << ","<< init_pose_stamped.pose.pose.position.y << ","<< gps_info.Heading<<endl;
            g_log<<"目标位置："<< fixed << setprecision(8)<< msg_Decision2Plan.tgt_x << ","<< msg_Decision2Plan.tgt_y << ","<< msg_Decision2Plan.tgt_yaw << endl;
       //cout<< "1 " << buf_len/1024 << endl;
        }
        else
        {
            f_log.open("//home/nvidia/work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out);

            f_log<<1900+nowtime->tm_year<<"-"<<1+nowtime->tm_mon<<"-"<< nowtime->tm_mday<<"-"<<nowtime->tm_hour<< ":" << nowtime->tm_min << ":" << nowtime->tm_sec<<endl;
            f_log<<"初始位置："<< fixed << setprecision(10)<<i << ","<< init_pose_stamped.pose.pose.position.y << ","<< gps_info.Heading<<endl;
            f_log<<"目标位置："<< fixed << setprecision(10)<< msg_Decision2Plan.tgt_x << ","<< msg_Decision2Plan.tgt_y << ","<< msg_Decision2Plan.tgt_yaw << endl;
            //cout<< "2" << buf_len/1024 << endl;

        }
        g_log.close();
        f_log.close();
        cout<< "\033[4;34;43m" <<"时间:"<<1900+nowtime->tm_year<<"-"<<1+nowtime->tm_mon<<"-"<< nowtime->tm_mday<<"-"<<nowtime->tm_hour<< ":" << nowtime->tm_min << ":" << nowtime->tm_sec<<endl;
        cout<< "\033[4;34;43m" <<"初始位置e："<< fixed << setprecision(10) << init_pose_stamped.pose.pose.position.x << ","<< init_pose_stamped.pose.pose.position.y << ","<< gps_info.Heading<<endl;
        cout<< "\033[4;34;43m" <<"目标位置："<< fixed << setprecision(10)<< msg_Decision2Plan.tgt_x << ","<< msg_Decision2Plan.tgt_y << ","<< msg_Decision2Plan.tgt_yaw << endl;
    }
}

HybridAStarFlow::HybridAStarFlow(ros::NodeHandle &nh) {
    double steering_angle = nh.param("planner/steering_angle", 10);
    int steering_angle_discrete_num = nh.param("planner/steering_angle_discrete_num", 1);
    double wheel_base = nh.param("planner/wheel_base", 1.0);
    double segment_length = nh.param("planner/segment_length", 1.6);
    int segment_length_discrete_num = nh.param("planner/segment_length_discrete_num", 8);
    double steering_penalty = nh.param("planner/steering_penalty", 1.05);
    double steering_change_penalty = nh.param("planner/steering_change_penalty", 1.5);
    double reversing_penalty = nh.param("planner/reversing_penalty", 2.0);
    double shot_distance = nh.param("planner/shot_distance", 5.0);

    kinodynamic_astar_searcher_ptr_ = std::make_shared<HybridAStar>(
            steering_angle, steering_angle_discrete_num, segment_length, segment_length_discrete_num, wheel_base,
            steering_penalty, reversing_penalty, steering_change_penalty, shot_distance
    );
    // /move_base/local_costmap/costmap
    costmap_sub_ptr_ = std::make_shared<CostMapSubscriber>(nh, "/map", 1); // /move_base/global_costmap/costmap
    init_pose_sub_ptr_ = std::make_shared<InitPoseSubscriber2D>(nh, "/initialpose_1", 1);
    goal_pose_sub_ptr_ = std::make_shared<GoalPoseSubscriber2D>(nh, "/move_base_simple/goal_1", 1);

    gps_sub = nh.subscribe("/gps_data" ,1, gpsCallBack);  
    Decision2Plan_sub = nh.subscribe("/msg_decision2plan_trigger" ,1, decisionCallBack);  
    mpc_sub = nh.subscribe("/Data_test" ,1, mpcCallBack);

    digger1_sub = nh.subscribe("/digger1_pos" ,1, digger1_CallBack);
    digger2_sub = nh.subscribe("/digger2_pos" ,1, digger2_CallBack);
    truck1_sub = nh.subscribe("/truck1_pos" ,1, truck1_CallBack);
    truck2_sub = nh.subscribe("/truck2_pos" ,1, truck2_CallBack);
    truck3_sub = nh.subscribe("/truck3_pos" ,1, truck3_CallBack);


    path_pub_ = nh.advertise<nav_msgs::Path>("searched_path", 1);
    path_pub_1 = nh.advertise<nav_msgs::Path>("searched_path_1", 1);

    searched_tree_pub_ = nh.advertise<visualization_msgs::Marker>("searched_tree", 1);
    vehicle_path_pub_ = nh.advertise<visualization_msgs::MarkerArray>("vehicle_path", 1);
    grid_path_pub_ = nh.advertise<global_plan::grid_plan>("grid_path", 1);
    alive_pub_ = nh.advertise<global_plan::grid_plan>("AliveMode", 1);
    //status_pub_ = nh.advertise<global_plan::grid_plan>("Status", 1);
    init_pose_pub_ = nh.advertise<geometry_msgs::PoseWithCovarianceStamped>("/initialpose_1", 10);
    goal_pose_pub_ = nh.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal_1", 10);
    map_pub_ = nh.advertise<nav_msgs::OccupancyGrid>("/map", 10);

    trigger_pub_ = nh.advertise<decision::msg_Decision2Plan_Trigger>("/msg_decision2plan_trigger", 10);

    has_map_ = false;
}


void HybridAStarFlow::Run() {
    AliveMode.Alive_Mode += 1;
    if (AliveMode.Alive_Mode == 61)
    {
        AliveMode.Alive_Mode = 1;
    }
    alive_pub_.publish(AliveMode);


    ReadData();
    if (!has_map_) {
        if (costmap_deque_.empty()) {
            //std::cout << "x y "<< std::endl;

            return;
        }

        current_costmap_ptr_ = costmap_deque_.front();
        costmap_deque_.pop_front();



        const double map_resolution = 0.2;
        kinodynamic_astar_searcher_ptr_->Init(
                0.0,
                current_costmap_ptr_->info.width * current_costmap_ptr_->info.resolution ,
                0.0,
                current_costmap_ptr_->info.height * current_costmap_ptr_->info.resolution  ,
                current_costmap_ptr_->info.resolution,
                map_resolution
        );

        unsigned int map_w = std::floor((current_costmap_ptr_->info.width * current_costmap_ptr_->info.resolution )/ map_resolution);
        unsigned int map_h = std::floor((current_costmap_ptr_->info.height* current_costmap_ptr_->info.resolution ) / map_resolution);
        for (unsigned int w = 0; w < map_w; ++w) {
            for (unsigned int h = 0; h < map_h; ++h) {
                auto x = static_cast<unsigned int> ((w + 0.5) * map_resolution
                                                    / current_costmap_ptr_->info.resolution) ;
                auto y = static_cast<unsigned int> ((h + 0.5) * map_resolution
                                                    / current_costmap_ptr_->info.resolution) ;

                if (current_costmap_ptr_->data[y * current_costmap_ptr_->info.width + x]) {
                    kinodynamic_astar_searcher_ptr_->SetObstacle(w, h);
                }
            }
        }



        has_map_ = true;
    }
    costmap_deque_.clear();

    while (HasStartPose() && HasGoalPose()) {
        InitPoseData();
        double start_yaw = tf::getYaw(current_init_pose_ptr_->pose.pose.orientation);
        double goal_yaw = tf::getYaw(current_goal_pose_ptr_->pose.orientation);

        Vec3d start_state = Vec3d(
                    current_init_pose_ptr_->pose.pose.position.x - current_costmap_ptr_->info.origin.position.x,
                    current_init_pose_ptr_->pose.pose.position.y - current_costmap_ptr_->info.origin.position.y,
                start_yaw
        );
        Vec3d goal_state = Vec3d(
                    current_goal_pose_ptr_->pose.position.x - current_costmap_ptr_->info.origin.position.x,
                    current_goal_pose_ptr_->pose.position.y - current_costmap_ptr_->info.origin.position.y,
                goal_yaw
        );

//        const double map_resolution = 0.2;
//        unsigned int map_w = std::floor((current_costmap_ptr_->info.width * current_costmap_ptr_->info.resolution )/ map_resolution);
//        unsigned int map_h = std::floor((current_costmap_ptr_->info.height* current_costmap_ptr_->info.resolution ) / map_resolution);
//        const double map_resolution = 0.2;
//        unsigned int map_w = std::floor((current_costmap_ptr_->info.width * current_costmap_ptr_->info.resolution )/ map_resolution);
//        unsigned int map_h = std::floor((current_costmap_ptr_->info.height* current_costmap_ptr_->info.resolution ) / map_resolution);
//        for (unsigned int w = 0; w < map_w; ++w) {
//            for (unsigned int h = 0; h < map_h; ++h) {

//                    kinodynamic_astar_searcher_ptr_->SetObstacle(w, h);
//                }
//            }


        for(int i = 0; i < w_h_points[0].size(); i ++){
                 kinodynamic_astar_searcher_ptr_->SetObstacle(w_h_points[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points[1][i] - current_costmap_ptr_->info.origin.position.y);
                 //std::cout << "x y "<< w_h_points[0][i]<< "," << w_h_points[1][i] <<std::endl;
             }
\
        if ( plan_trigger.tgt_type == 4)
        {
            //            goal_pose_stamped.pose.position.x = (current_goal_pose_ptr_->pose.position.x+3.1*std::cos(goal_yaw));
            //            goal_pose_stamped.pose.position.y = (current_goal_pose_ptr_->pose.position.y+3.1*std::sin(goal_yaw));
            Vec3d goal_state_1 = Vec3d(
                        current_goal_pose_ptr_->pose.position.x + 7.1*std::cos(goal_yaw) - current_costmap_ptr_->info.origin.position.x,
                        current_goal_pose_ptr_->pose.position.y + 7.1*std::sin(goal_yaw) - current_costmap_ptr_->info.origin.position.y,
                        goal_yaw
            );
//            set_wall_1(goal_state_1[0] , goal_state_1[1] , goal_state_1[2]*57.3);
//            for(int i = 0; i < w_h_points[0].size(); i ++){
//                     kinodynamic_astar_searcher_ptr_->SetObstacle(w_h_points_1[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_1[1][i] - current_costmap_ptr_->info.origin.position.y);
//                 }

            if (kinodynamic_astar_searcher_ptr_->Search(start_state, goal_state_1)) {
                auto path = kinodynamic_astar_searcher_ptr_->GetPath();
                kinodynamic_astar_searcher_ptr_->Reset();
//                for(int i = 0; i < w_h_points[0].size(); i ++){
//                         kinodynamic_astar_searcher_ptr_->SetNoObstacle(w_h_points_1[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_1[1][i] - current_costmap_ptr_->info.origin.position.y);
//                         //std::cout << "x y "<< w_h_points[0][i]<< "," << w_h_points[1][i] <<std::endl;
//                     }
//                w_h_points_1[0].clear();
//                w_h_points_1[1].clear();
//                set_wall_1(goal_state[0] , goal_state[1] , goal_state[2]*57.3);
//                for(int i = 0; i < w_h_points[0].size(); i ++){
//                         kinodynamic_astar_searcher_ptr_->SetObstacle(w_h_points_1[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_1[1][i] - current_costmap_ptr_->info.origin.position.y);
//                     }
            if (kinodynamic_astar_searcher_ptr_->Search(goal_state_1, goal_state))
            {
                auto path_1 = kinodynamic_astar_searcher_ptr_->GetPath();
                path.insert(path.end(), path_1.begin(),path_1.end());
//                for (const auto &pose: path_1) {
//                    path[0].pu
//                    pose_stamped.pose.position.x = pose.x()+current_costmap_ptr_->info.origin.position.x;
//                    pose_stamped.pose.position.y = pose.y()+current_costmap_ptr_->info.origin.position.y;
//                    //cout<< pose_stamped.pose.position.x << "," <<  pose_stamped.pose.position.y << endl;
//                    pose_stamped.pose.position.z = 0.5;
//                    pose_stamped.pose.orientation = tf::createQuaternionMsgFromYaw(pose.z());

//                    nav_path.poses.emplace_back(pose_stamped);
//                    pose_stamped.pose.position.z = pose.z();

//                    grid_path.poses.emplace_back(pose_stamped);


//                }
                PublishPath(path);
            }
            else
            {
                global_plan::grid_plan grid_path;
                grid_path.header.frame_id = "map";
                grid_path.header.stamp = timestamp_;
                grid_path.Plan_Status = 0;
                grid_path_pub_.publish(grid_path);


                std::fstream g_log;
                g_log.open("//home/nvidia/work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                    g_log<< "初始点/目标点在边界外，规划失败" <<endl;
                g_log.close();
                cout<< "初始点/目标点在边界外，规划失败" <<endl;
            }
            }
            else
            {
                global_plan::grid_plan grid_path;
                grid_path.header.frame_id = "map";
                grid_path.header.stamp = timestamp_;
                grid_path.Plan_Status = 0;
                grid_path_pub_.publish(grid_path);


                std::fstream g_log;
                g_log.open("//home/nvidia/work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                    g_log<< "初始点/目标点在边界外，规划失败" <<endl;
                g_log.close();
                cout<< "初始点/目标点在边界外，规划失败" <<endl;

            }
//            for(int i = 0; i < w_h_points[0].size(); i ++){
//                     kinodynamic_astar_searcher_ptr_->SetNoObstacle(w_h_points_1[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points_1[1][i] - current_costmap_ptr_->info.origin.position.y);
//                     //std::cout << "x y "<< w_h_points[0][i]<< "," << w_h_points[1][i] <<std::endl;
//                 }
//            w_h_points_1[0].clear();
//            w_h_points_1[1].clear();
        }


        if ( plan_trigger.tgt_type != 4)
        {
            if (kinodynamic_astar_searcher_ptr_->Search(start_state, goal_state)) {
                auto path = kinodynamic_astar_searcher_ptr_->GetPath();
                PublishPath(path);
                //PublishVehiclePath(path, 9.8, 4.486, 5u);
                //PublishSearchedTree(kinodynamic_astar_searcher_ptr_->GetSearchedTree());

                // nav_msgs::Path path_ros;
                // geometry_msgs::PoseStamped pose_stamped;

                // for (const auto &pose: path) {
                //     pose_stamped.header.frame_id = "map";
                //     pose_stamped.pose.position.x = pose.x();
                //     pose_stamped.pose.position.y = pose.y();
                //     pose_stamped.pose.position.z = 0.0;

                //     pose_stamped.pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0, 0, pose.z());

                //     path_ros.poses.emplace_back(pose_stamped);
                // }

                // path_ros.header.frame_id = "map";
                // path_ros.header.stamp = ros::Time::now();
                // static tf::TransformBroadcaster transform_broadcaster;
                // for (const auto &pose: path_ros.poses) {
                //     tf::Transform transform;
                //     transform.setOrigin(tf::Vector3(pose.pose.position.x, pose.pose.position.y, 0.0));

                //     tf::Quaternion q;
                //     q.setX(pose.pose.orientation.x);
                //     q.setY(pose.pose.orientation.y);
                //     q.setZ(pose.pose.orientation.z);
                //     q.setW(pose.pose.orientation.w);
                //     transform.setRotation(q);

                //     transform_broadcaster.sendTransform(tf::StampedTransform(transform,
                //                                                              ros::Time::now(), "map",
                //                                                              "base_footprint")
                //     );

                //     ros::Duration(0.05).sleep();
                // }
            }
            else
            {
                global_plan::grid_plan grid_path;
                grid_path.header.frame_id = "map";
                grid_path.header.stamp = timestamp_;
                grid_path.Plan_Status = 0;
                grid_path_pub_.publish(grid_path);


                std::fstream g_log;
                g_log.open("//home/nvidia/work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);
                    g_log<< "初始点/目标点在边界外，规划失败" <<endl;
                g_log.close();
                cout<< "初始点/目标点在边界外，规划失败" <<endl;

            }
        }



        for(int i = 0; i < w_h_points[0].size(); i ++){
                 kinodynamic_astar_searcher_ptr_->SetNoObstacle(w_h_points[0][i] - current_costmap_ptr_->info.origin.position.x, w_h_points[1][i] - current_costmap_ptr_->info.origin.position.y);
                 //std::cout << "x y "<< w_h_points[0][i]<< "," << w_h_points[1][i] <<std::endl;
             }
        w_h_points[0].clear();
        w_h_points[1].clear();

        // debug
       //std::cout << "visited nodes: " << kinodynamic_astar_searcher_ptr_->GetVisitedNodesNumber() << std::endl;

         kinodynamic_astar_searcher_ptr_->Reset();
    }
}


void HybridAStarFlow::ReadData() {
    costmap_sub_ptr_->ParseData(costmap_deque_);
    init_pose_sub_ptr_->ParseData(init_pose_deque_);
    goal_pose_sub_ptr_->ParseData(goal_pose_deque_);

}

void HybridAStarFlow::InitPoseData() {
    current_init_pose_ptr_ = init_pose_deque_.front();
    init_pose_deque_.pop_front();

    current_goal_pose_ptr_ = goal_pose_deque_.front();
    goal_pose_deque_.pop_front();
}

bool HybridAStarFlow::HasGoalPose() {
    return !goal_pose_deque_.empty();
}

bool HybridAStarFlow::HasStartPose() {
    return !init_pose_deque_.empty();
}


// 将Hybrid A*计算的轨迹结果，按照行驶的正反方向切换，分割为数段，
// 并完善轨迹的静态、动态信息
// bool TrajectoryPartition(
//     const VectorVec3d &result,
//     global_plan::grid_plan &partitioned_result)
// {
//     const auto &x = result.x;
//     const auto &y = result.y;
//     const auto &phi = result.z;
//     if (x.size() != y.size() || x.size() != phi.size())
//     {
//         std::cout << "states sizes are not equal when do trajectory partitioning of "
//                      "Hybrid A Star result";
//         return false;
//     }
//     size_t horizon = x.size();
//     double heading_angle =   phi.front();
//     double tracking_angle = std::atan2(y[1] - y[0], x[1] - x[0]);
//     bool current_gear =
//         std::abs(tracking_angle - heading_angle) <
//         (M_PI_2);
//         partitioned_result.directions[0] = 0;
//     // 此时的result只有路径静态信息，x,y,phi
//     // 将Hybrid A*计算的轨迹结果，按照行驶的正反方向切换，分割为数段
//     //  std::atan2(y_, x_);
//     for (size_t i = 0; i < horizon - 1; ++i)
//     {
//         heading_angle = phi[i];
//         tracking_angle = std::atan2(y[i + 1] - y[i], x[i + 1] - x[i]);
//         //  路径朝向和车身朝向的夹角来判断“前进”还是“倒退”
//         bool gear =
//             std::abs(common::math::NormalizeAngle(tracking_angle - heading_angle)) <
//             (M_PI_2);
//         // 换 gear，这一段轨迹就完成了，重启一段
//         if (gear)
//         {
//         partitioned_result.directions[i] = 0;
//         }
//         else
//         {
//                     partitioned_result.directions[i] = 1;
//         }
//     }
//     return true;
//     }
  double NormalizeAngle(const double angle)
    {
      double a = std::fmod(angle + M_PI, 2.0 * M_PI);
      if (a < 0.0)
      {
        a += (2.0 * M_PI);
      }
      return a - M_PI;
    }


void HybridAStarFlow::PublishPath(const VectorVec3d &path) {
    nav_msgs::Path nav_path;
        //double heading_0;
    global_plan::grid_plan grid_path; 
    global_plan::grid_plan grid_path_1;
        std::fstream g_log;
        g_log.open("//home/nvidia/work/Mining_truck_ws/logs/global_plan/global_plan.log",ios::out | ios::app);

    std::vector<std::vector<double>> path_raw(3);
    std::vector<std::vector<double>> path_raw_(3);
    geometry_msgs::PoseStamped pose_stamped;

    nav_msgs::Path nav_path_1;
    geometry_msgs::PoseStamped pose_stamped_1;
    for (const auto &pose: path) {
        pose_stamped.header.frame_id = "map";
        pose_stamped.pose.position.x = pose.x()+current_costmap_ptr_->info.origin.position.x;
        pose_stamped.pose.position.y = pose.y()+current_costmap_ptr_->info.origin.position.y;
        //cout<< pose_stamped.pose.position.x << "," <<  pose_stamped.pose.position.y << endl;
        pose_stamped.pose.position.z = 0.5;
        pose_stamped.pose.orientation = tf::createQuaternionMsgFromYaw(pose.z());

        nav_path.poses.emplace_back(pose_stamped);
        pose_stamped.pose.position.z = pose.z();

        grid_path.poses.emplace_back(pose_stamped);   
        path_raw_[0].push_back(pose.x()+ current_costmap_ptr_->info.origin.position.x );
        path_raw_[1].push_back(pose.y() + current_costmap_ptr_->info.origin.position.y  );
        path_raw_[2].push_back(pose.z());
        //ROS_INFO( "HEADING:%f" , pose.z()*57.3);


    }
    double tracking_angle_1;
    //std::vector<std::vector<double>> tracking_angle_1(1);
    double tracking_angle_2;
//        double tracking_angle_3;
//            double tracking_angle_4;
    double discrete_steer;
    path_raw[0].clear();
    path_raw[1].clear();
    path_raw[2].clear();
//    path_raw[0].push_back(path_raw_[0][0]);
//    path_raw[1].push_back(path_raw_[1][0]);
//    path_raw[2].push_back(path_raw_[2][0]);
//    if (path_raw_[0].size()) > 25)
//    {
//        path_raw[0].push_back(path_raw_[0][20]);
//        path_raw[1].push_back(path_raw_[1][20]);
//        path_raw[2].push_back(path_raw_[2][20]);
//    }
//    if (path_raw_[0].size() > 3)
//    {
//        path_raw[0].push_back(path_raw_[0][1]);
//        path_raw[1].push_back(path_raw_[1][1]);
//        path_raw[2].push_back(path_raw_[2][1]);
//    }


    //path_raw_[2].push_back(std::atan2(path_raw_[1][1] - path_raw_[1][0],path_raw_[0][1] - path_raw_[0][0]));
    for(int i = 0; i < (path_raw_[0].size()) - 1; i += 1){
        //ROS_INFO( "HEADING:%f" , path_raw_[2][i-1]);
        //tracking_angle_3 = std::atan2(path_raw_[1][i-1] - path_raw_[1][i-2],path_raw_[0][i-1] - path_raw_[0][i-2]);
        tracking_angle_1 = std::atan2(path_raw_[1][i] - path_raw_[1][i-1],path_raw_[0][i] - path_raw_[0][i-1]);
        tracking_angle_2 = std::atan2(path_raw_[1][i+1] - path_raw_[1][i],path_raw_[0][i+1] - path_raw_[0][i]);
        //tracking_angle_4 = std::atan2(path_raw_[1][i+2] - path_raw_[1][i+1],path_raw_[0][i+2] - path_raw_[0][i+1]);

//    if(i%30 == 0)
//    {
//        path_raw[0].push_back(path_raw_[0][i]);
//        path_raw[1].push_back(path_raw_[1][i]);
//        path_raw[2].push_back(path_raw_[2][i]);
//    }
                path_raw[0].push_back(path_raw_[0][i]);
                path_raw[1].push_back(path_raw_[1][i]);
                path_raw[2].push_back(path_raw_[2][i]);
    if ( (std::abs(Mod2Pi(tracking_angle_2 - tracking_angle_1)) > (M_PI_2)) && path_raw[0].size() <=1 )
    {
        path_raw[0].clear();
        path_raw[1].clear();
        path_raw[2].clear();
    }

    if ( (std::abs(Mod2Pi(tracking_angle_2 - tracking_angle_1)) > (M_PI_2)) && path_raw[0].size() >1 )
    {
        ROS_INFO("SIZE_of_path_raw:%d",path_raw[0].size());

            vector<vector<double>> sp_path_(4);
            std::vector<std::vector<double>> path_raw_1(2);
            path_raw_1[0].push_back(path_raw[0][0]);
            path_raw_1[1].push_back(path_raw[1][0]);
            path_raw_1[0].push_back(path_raw[0][1]);
            path_raw_1[1].push_back(path_raw[1][1]);
            int j;
            if (path_raw[0].size() < 18)
            {
                 j  = 2;
            }
            else {
               j = (path_raw[0].size()-4)/7+1;
            }
            for(int i = 1+j; i < (path_raw[0].size()) - 2; i += j)
            {
                path_raw_1[0].push_back(path_raw[0][i]);
                path_raw_1[1].push_back(path_raw[1][i]);
            }
            if (path_raw[0].size() > 3)
            {
                path_raw_1[0].push_back(path_raw[0][ (path_raw[0].size()-2)]);
                path_raw_1[1].push_back(path_raw[1][(path_raw[0].size()-2)]);
            }
            if (path_raw[0].size() > 2)
            {
            path_raw_1[0].push_back(path_raw[0][ (path_raw[0].size()-1)]);
            path_raw_1[1].push_back(path_raw[1][(path_raw[0].size()-1)]);
            }
            ROS_INFO("SIZE_of_path_raw_1:%d",path_raw_1[0].size());
        CubicSpline2D my_spline2D(path_raw_1[0],path_raw_1[1]);
        sp_path_ = my_spline2D.calc_path_with_xy_yaw_curv(0.2);



            if (std::abs(Mod2Pi(tracking_angle_1 - path_raw_[2][i])) < (M_PI_2))
            {
                for(int i = 0; i < sp_path_[0].size(); i ++){
                  pose_stamped_1.header.frame_id = "map";
                  pose_stamped_1.pose.position.x = sp_path_[0][i];
                  pose_stamped_1.pose.position.y = sp_path_[1][i];
                  pose_stamped_1.pose.position.z = 0.5;
                  pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(sp_path_[2][i]);
                  //double discrete_steer;
                  discrete_steer = 57.3*std::atan(Mod2Pi(Mod2Pi(sp_path_[2][i+1]) - Mod2Pi(sp_path_[2][i])) *4.725 / sqrt(pow((sp_path_[1][i+1] - sp_path_[1][i]),2)+pow((sp_path_[0][i+1] - sp_path_[0][i]),2)));
                  if (i == sp_path_[0].size()-1)
                  {
                      discrete_steer = 57.3*std::atan(Mod2Pi(Mod2Pi(sp_path_[2][i]) - Mod2Pi(sp_path_[2][i-1])) *4.725 / sqrt(pow((sp_path_[1][i] - sp_path_[1][i-1]),2)+pow((sp_path_[0][i] - sp_path_[0][i-1]),2)));
                  }

                  nav_path_1.poses.emplace_back(pose_stamped_1);
                  pose_stamped_1.pose.position.z = Mod2Pi(sp_path_[2][i]);
                  grid_path_1.poses.emplace_back(pose_stamped_1);
                  grid_path_1.directions.emplace_back(0);
                  grid_path_1.phi.emplace_back(discrete_steer);
                  //ROS_INFO( "discrete_steer:0,%f,%f,%f , %f " , sp_path_[0][i] , sp_path_[1][i] , pose_stamped_1.pose.position.z*57.3, discrete_steer);
                  g_log<< fixed << setprecision(8)<<"档位：0"<<"，转角：" << discrete_steer << "，航向:" << pose_stamped_1.pose.position.z*57.3 << "，x:" << sp_path_[0][i] << "，y:" << sp_path_[1][i] << endl;



                }
            }
            else
            {
                for(int i = 0; i < sp_path_[0].size(); i ++){
                  pose_stamped_1.header.frame_id = "map";
                  pose_stamped_1.pose.position.x = sp_path_[0][i];
                  pose_stamped_1.pose.position.y = sp_path_[1][i];
                  pose_stamped_1.pose.position.z = 0.5;
                  pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(sp_path_[2][i]+M_PI);
                  //double discrete_steer;
                  discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i+1] + M_PI) - Mod2Pi(sp_path_[2][i]+ M_PI)) *4.725 / sqrt(pow((sp_path_[1][i+1] - sp_path_[1][i]),2)+pow((sp_path_[0][i+1] - sp_path_[0][i]),2)));
                  if (i == sp_path_[0].size()-1)
                  {
                      discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i] + M_PI) - Mod2Pi(sp_path_[2][i-1]+ M_PI)) *4.725 / sqrt(pow((sp_path_[1][i] - sp_path_[1][i-1]),2)+pow((sp_path_[0][i] - sp_path_[0][i-1]),2)));
                  }
                  nav_path_1.poses.emplace_back(pose_stamped_1);
                  pose_stamped_1.pose.position.z = Mod2Pi(sp_path_[2][i]+M_PI) ;
                  grid_path_1.poses.emplace_back(pose_stamped_1);
                  grid_path_1.directions.emplace_back(1);
                  grid_path_1.phi.emplace_back(discrete_steer);
                  //ROS_INFO( "discrete_steer:1,%f,%f,%f , %f " , sp_path_[0][i] , sp_path_[1][i] , pose_stamped_1.pose.position.z*57.3, discrete_steer);
                  g_log<< fixed << setprecision(8)<<"档位：1"<<"，转角：" << discrete_steer << "，航向:" << pose_stamped_1.pose.position.z*57.3 << "，x:" << sp_path_[0][i] << "，y:" << sp_path_[1][i] << endl;

                }
            }
        path_raw[0].clear();
        path_raw[1].clear();
        path_raw[2].clear();
        }
    else if ( i == (path_raw_[0].size()) -2   )
    {

            path_raw[0].push_back(path_raw_[0][(path_raw_[0].size()) -1]);
            path_raw[1].push_back(path_raw_[1][(path_raw_[0].size()) -1]);
            path_raw[2].push_back(path_raw_[2][(path_raw_[0].size()) -1]);
            ROS_INFO("SIZE_of_path_raw:%d",path_raw[0].size());
            vector<vector<double>> sp_path_(4);
            std::vector<std::vector<double>> path_raw_1(2);
            path_raw_1[0].push_back(path_raw[0][0]);
            path_raw_1[1].push_back(path_raw[1][0]);
            if (path_raw[0].size() >1)
            {
                path_raw_1[0].push_back(path_raw[0][1]);
                path_raw_1[1].push_back(path_raw[1][1]);
            }

            int j;
            if (path_raw[0].size() < 18)
            {
                 j  = 2;
            }
            else
            {
               j = (path_raw[0].size()-4)/7;
            }
            for(int i = 1+j; i < (path_raw[0].size()) - 2; i += j)
            {
                path_raw_1[0].push_back(path_raw[0][i]);
                path_raw_1[1].push_back(path_raw[1][i]);
            }
            if (path_raw[0].size() > 3)
            {
                path_raw_1[0].push_back(path_raw[0][ (path_raw[0].size()-2)]);
                path_raw_1[1].push_back(path_raw[1][(path_raw[0].size()-2)]);
            }
            if (path_raw[0].size() > 2)
            {
            path_raw_1[0].push_back(path_raw[0][ (path_raw[0].size()-1)]);
            path_raw_1[1].push_back(path_raw[1][(path_raw[0].size()-1)]);
            }
            ROS_INFO("SIZE_of_path_raw_1:%d",path_raw_1[0].size());

        CubicSpline2D my_spline2D(path_raw_1[0],path_raw_1[1]);
        sp_path_ = my_spline2D.calc_path_with_xy_yaw_curv(0.2);



        if (std::abs(Mod2Pi(tracking_angle_2 - path_raw_[2][i])) < (M_PI_2))
        {

            for(int i = 0; i < sp_path_[0].size(); i ++){
              pose_stamped_1.header.frame_id = "map";
              pose_stamped_1.pose.position.x = sp_path_[0][i];
              pose_stamped_1.pose.position.y = sp_path_[1][i];
              pose_stamped_1.pose.position.z = 0.5;
              pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(sp_path_[2][i]);
              discrete_steer = 57.3*std::atan(Mod2Pi(Mod2Pi(sp_path_[2][i+1]) - Mod2Pi(sp_path_[2][i])) *4.725 / sqrt(pow((sp_path_[1][i+1] - sp_path_[1][i]),2)+pow((sp_path_[0][i+1] - sp_path_[0][i]),2)));
              if (i == sp_path_[0].size()-1)
              {
                  discrete_steer = 57.3*std::atan(Mod2Pi(Mod2Pi(sp_path_[2][i]) - Mod2Pi(sp_path_[2][i-1])) *4.725 / sqrt(pow((sp_path_[1][i] - sp_path_[1][i-1]),2)+pow((sp_path_[0][i] - sp_path_[0][i-1]),2)));
              }
              nav_path_1.poses.emplace_back(pose_stamped_1);
              pose_stamped_1.pose.position.z = Mod2Pi(sp_path_[2][i]);
              grid_path_1.poses.emplace_back(pose_stamped_1);
              grid_path_1.directions.emplace_back(0);
              grid_path_1.phi.emplace_back(discrete_steer);
              //ROS_INFO( "discrete_steer:0,%f,%f,%f , %f " , sp_path_[0][i] , sp_path_[1][i] , pose_stamped_1.pose.position.z*57.3, discrete_steer);
              g_log<< fixed << setprecision(8)<<"档位：0"<<"，转角：" << discrete_steer << "，航向:" << pose_stamped_1.pose.position.z*57.3 << "，x:" << sp_path_[0][i] << "，y:" << sp_path_[1][i] << endl;


            }
        }
        else
        {
            for(int i = 0; i < sp_path_[0].size(); i ++){
              pose_stamped_1.header.frame_id = "map";
              pose_stamped_1.pose.position.x = sp_path_[0][i];
              pose_stamped_1.pose.position.y = sp_path_[1][i];
              pose_stamped_1.pose.position.z = 0.5;
              pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(sp_path_[2][i]+M_PI);
              //double discrete_steer;
              discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i+1]+M_PI) - Mod2Pi(sp_path_[2][i]+M_PI)) *4.725 / sqrt(pow((sp_path_[1][i+1] - sp_path_[1][i]),2)+pow((sp_path_[0][i+1] - sp_path_[0][i]),2)));
              if (i == sp_path_[0].size()-1)
              {
                  discrete_steer = 57.3*std::atan(-Mod2Pi(Mod2Pi(sp_path_[2][i] + M_PI) - Mod2Pi(sp_path_[2][i-1]+ M_PI)) *4.725 / sqrt(pow((sp_path_[1][i] - sp_path_[1][i-1]),2)+pow((sp_path_[0][i] - sp_path_[0][i-1]),2)));
              }
              nav_path_1.poses.emplace_back(pose_stamped_1);
              pose_stamped_1.pose.position.z = Mod2Pi(sp_path_[2][i]+M_PI);
              grid_path_1.poses.emplace_back(pose_stamped_1);
              grid_path_1.directions.emplace_back(1);
              grid_path_1.phi.emplace_back(discrete_steer);
              //ROS_INFO( "discrete_steer:1,%f,%f,%f , %f " , sp_path_[0][i] , sp_path_[1][i] , pose_stamped_1.pose.position.z*57.3, discrete_steer);
              g_log<< fixed << setprecision(8)<<"档位：1"<<"，转角：" << discrete_steer << "，航向:" << pose_stamped_1.pose.position.z*57.3 << "，x:" << sp_path_[0][i] << "，y:" << sp_path_[1][i] << endl;



            }
        }
        path_raw[0].clear();
        path_raw[1].clear();
        path_raw[2].clear();
        break;
    }

    }






  //CubicSpline2D my_spline2D(path_raw[0],path_raw[1]);
  //vector<vector<double>> sp_path_ = my_spline2D.calc_path_with_xy_yaw_curv(0.1);


//  pose_stamped_1.header.frame_id = "map";
//  pose_stamped_1.pose.position.x = sp_path_[0][0];
//  pose_stamped_1.pose.position.y = sp_path_[1][0];
//  pose_stamped_1.pose.position.z = 0.5;
//  pose_stamped_1.pose.orientation = tf::createQuaternionMsgFromYaw(path_raw_[2][0]);
//  nav_path_1.poses.emplace_back(pose_stamped_1);

  nav_path_1.header.frame_id = "map";
  nav_path_1.header.stamp = timestamp_;



    //double discrete_steer ;
   double heading_angle ;
      double heading_angle_1;

   double tracking_angle;
    for (int i = 0; i < (end(grid_path.poses) - begin(grid_path.poses) - 1); ++i)
    {
        tf::Quaternion quat;
        tf::quaternionMsgToTF(grid_path.poses[i].pose.orientation, quat );
        heading_angle =  tf::getYaw(quat);
        tf::quaternionMsgToTF(grid_path.poses[i+1].pose.orientation, quat );
        heading_angle_1 =  tf::getYaw(quat);
        tracking_angle = std::atan2(grid_path.poses[i+1].pose.position.y - grid_path.poses[i].pose.position.y,grid_path.poses[i+1].pose.position.x - grid_path.poses[i].pose.position.x);
        //  路径朝向和车身朝向的夹角来判断“前进”还是“倒退”
        int gear;
            if (std::abs(Mod2Pi(tracking_angle - heading_angle)) < (M_PI_2))
            {
grid_path.directions.emplace_back(0);
gear = 0;
        discrete_steer = 57.3*std::atan(Mod2Pi(heading_angle_1 - heading_angle) *4.725 / sqrt(pow((grid_path.poses[i+1].pose.position.y - grid_path.poses[i].pose.position.y),2)+pow((grid_path.poses[i+1].pose.position.x - grid_path.poses[i].pose.position.x),2)));

            }
            else
            {
grid_path.directions.emplace_back(1);  
gear = 1;
        discrete_steer = 57.3*std::atan(-Mod2Pi(heading_angle_1 - heading_angle) *4.725 / sqrt(pow((grid_path.poses[i+1].pose.position.y - grid_path.poses[i].pose.position.y),2)+pow((grid_path.poses[i+1].pose.position.x - grid_path.poses[i].pose.position.x),2)));

            }
            if (discrete_steer < -22 )
            {
                    discrete_steer =-22;
            }
                        if (discrete_steer > 35 )
            {
                    discrete_steer =35;
            }
                 //std::cout<<gear<<std::endl;

        // 换 gear，这一段轨迹就完成了，重启一段
        // if (gear)
        // {
        // grid_path.directions[i] = 0;
        // }
        // else
        // {
        //             grid_path.directions[i] = 1;
        // }
        grid_path.phi.emplace_back(discrete_steer);


    }
            grid_path.phi.emplace_back(0);  
            grid_path.directions.emplace_back(2);

        // ROS_INFO( "track_angle%d", end(grid_path.poses) - begin(grid_path.poses));
        // ROS_INFO( "heading_angle%d", end(grid_path.phi) - begin(grid_path.phi));
        // ROS_INFO( "DIRECTION%d",end(grid_path.directions) - begin(grid_path.directions));
            g_log.close();
            nav_path.header.frame_id = "map";
    nav_path.header.stamp = timestamp_;
    path_pub_1.publish(nav_path_1);

    path_pub_.publish(nav_path_1);

    grid_path.header.frame_id = "map";
    grid_path.header.stamp = timestamp_;
    grid_path.Plan_Status = 1;
    //path_pub_.publish(nav_path);
    grid_path_1.header.frame_id = "map";
    grid_path_1.header.stamp = timestamp_;
    grid_path_1.Plan_Status = 1;
    grid_path_pub_.publish(grid_path_1);
    //sleep(7);
    state_plan = true;
}


void HybridAStarFlow::PublishVehiclePath(const VectorVec3d &path, double width,
                                         double length, unsigned int vehicle_interval = 5u) {
    visualization_msgs::MarkerArray vehicle_array;

    for (unsigned int i = 0; i < path.size(); i += vehicle_interval) {
        visualization_msgs::Marker vehicle;

        if (i == 0) {
            vehicle.action = 3;
        }

        vehicle.header.frame_id = "map";
        vehicle.header.stamp = ros::Time::now();
        vehicle.type = visualization_msgs::Marker::CUBE;
        vehicle.id = static_cast<int>(i / vehicle_interval);
        vehicle.scale.x = width;
        vehicle.scale.y = length;
        vehicle.scale.z = 0.01;
        vehicle.color.a = 0.1;

        vehicle.color.r = 1.0;
        vehicle.color.b = 0.0;
        vehicle.color.g = 0.0;

        vehicle.pose.position.x = path[i].x();
        vehicle.pose.position.y = path[i].y();
        vehicle.pose.position.z = 0.0;

        vehicle.pose.orientation = tf::createQuaternionMsgFromYaw(path[i].z());
        vehicle_array.markers.emplace_back(vehicle);
    }

    vehicle_path_pub_.publish(vehicle_array);
}

void HybridAStarFlow::PublishSearchedTree(const VectorVec4d &searched_tree) {
    visualization_msgs::Marker tree_list;
    tree_list.header.frame_id = "map";
    tree_list.header.stamp = ros::Time::now();
    tree_list.type = visualization_msgs::Marker::LINE_LIST;
    tree_list.action = visualization_msgs::Marker::ADD;
    tree_list.ns = "searched_tree";
    tree_list.scale.x = 0.02;

    tree_list.color.a = 1.0;
    tree_list.color.r = 0;
    tree_list.color.g = 0;
    tree_list.color.b = 0;

    tree_list.pose.orientation.w = 1.0;
    tree_list.pose.orientation.x = 0.0;
    tree_list.pose.orientation.y = 0.0;
    tree_list.pose.orientation.z = 0.0;

    geometry_msgs::Point point;
    for (const auto &i: searched_tree) {
        point.x = i.x();
        point.y = i.y();
        point.z = 0.0;
        tree_list.points.emplace_back(point);

        point.x = i.z();
        point.y = i.w();
        point.z = 0.0;
        tree_list.points.emplace_back(point);
    }

    searched_tree_pub_.publish(tree_list);
}
