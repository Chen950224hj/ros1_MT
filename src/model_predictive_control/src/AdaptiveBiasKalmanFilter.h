#ifndef ADAPTIVE_BIAS_KALMAN_FILTER1_HPP
#define ADAPTIVE_BIAS_KALMAN_FILTER1_HPP

#include <Eigen/Dense>
#include <deque>

class AdaptiveBiasKalmanFilter {
private:
	
	double v;  // 当前车速 (m/s)
	double L;  // 车辆轴距 (m)
	const double low_speed_thresh = 2.3;  // 速度阈值(2 m/s)
	const double high_yaw_rate_thresh = 0.8 * M_PI / 180.0;  // 横摆角速度阈值ֵ(1 deg/s)
	
	const double high_SteerAngle_thresh = 6.0 * M_PI / 180.0;
	double prev_yaw;
	double prev_time;
	std::deque<double> yaw_rate_window;
	int yaw_rate_window_size;
	double min_valid_dt;
	double max_valid_dt;
	double smoothed_yaw_rate;
	double Angle_in;
	
	Eigen::Vector2d x_hat;  
	Eigen::Matrix2d P;      

	
	Eigen::Matrix2d F;      
	Eigen::Vector2d B;      
	Eigen::RowVector2d H;   

	
	Eigen::Matrix2d Q_normal;    
	Eigen::Matrix2d Q_low_speed; 
	double R;                    

	// 更新零偏标志
	bool should_update_bias;  

    // 窗口均值估计相关参数
    struct WindowEstimateParams {
        int window_size;          // 窗口大小（数据点数）
        double yaw_rate_thresh;   // 横摆角速度阈值(rad/s)
        double speed_thresh;      // 速度阈值(m/s)
        int min_valid_points;     // 窗口内最小有效点数
        double Angle_thresh;      // 角度阈值(rad)       
    };
    
    WindowEstimateParams window_params;
    
    // 窗口数据存储
    struct WindowData {
        double steering_cmd;
        double speed;
        double yaw_rate;
        double Angle;
    };
    std::deque<WindowData> data_window;
    
    // 窗口估计结果
    double window_bias_estimate;
    bool is_valid_scene;

	
	void checkUpdateCondition();

public:
	
	AdaptiveBiasKalmanFilter();
	
	void setVelocity(double new_v, double new_angle);

	void predict(double steering_cmd);

	void update(double yaw, double current_time);

	double getEstimatedBias() const;

	double getEstimatedYawRate() const;

	double calculateSmoothedYawRate(double yaw, double current_time);
	
	double getCalculatedYawRate() const;

	void updateWindowEstimate(double steering_cmd);

    double getWindowBiasEstimate() const;

    bool isValidScene() const;
};

#endif // ADAPTIVE_BIAS_KALMAN_FILTER1_HPP
