#include "AdaptiveBiasKalmanFilter.h"
#include "control_data.h"
#include <cmath>
#include <iostream>
#include <deque>
#include <numeric>

AdaptiveBiasKalmanFilter::AdaptiveBiasKalmanFilter()
{

	x_hat << 0, 0;  // [yaw_rate, bias]
	P = Eigen::Matrix2d::Identity();
	v = 0;
	L = vehicle_params::wheelbase_m;
	Angle_in = 0;
	prev_yaw = 0.0;
	prev_time = 0.0;
	yaw_rate_window.clear();
	smoothed_yaw_rate = 0;
	H << 1, 0;
	yaw_rate_window_size = 20;
	min_valid_dt = 0.05;
	max_valid_dt = 0.3;

	Q_normal << 0.1, 0,      
		0, 0.00001;       

	Q_low_speed << 0.1, 0,   
		0, 0.0000001;   

	R = 0.1;  

	F << 0, v / L,
		0, 1;

	B << v / L,
		0;

    window_params.window_size = 60;      // 对应6秒窗口，0.1秒采样
    window_params.yaw_rate_thresh = 0.5 * M_PI / 180.0;  // 转换为弧度
    window_params.speed_thresh = 2.3;
    window_params.min_valid_points = 50; // 至少5秒有效数据
	window_params.Angle_thresh = 5 * M_PI / 180.0;
    
    window_bias_estimate = 0.0;
    is_valid_scene = false;
	checkUpdateCondition();
}


void AdaptiveBiasKalmanFilter::checkUpdateCondition() {
	should_update_bias = !(v < low_speed_thresh || std::abs(smoothed_yaw_rate) > high_yaw_rate_thresh || std::abs(Angle_in) > high_SteerAngle_thresh);
}


void AdaptiveBiasKalmanFilter::setVelocity(double new_v, double new_angle) {
	v = new_v;
	Angle_in = new_angle;
	F << 0, v / L,
		0, 1;

	B << v / L,
		0;

	checkUpdateCondition();
}

void AdaptiveBiasKalmanFilter::predict(double steering_cmd) {

	Eigen::Matrix2d Q = should_update_bias ? Q_normal : Q_low_speed;
	x_hat = F * x_hat + B * steering_cmd;
	P = F * P * F.transpose() + Q;
}


double AdaptiveBiasKalmanFilter::calculateSmoothedYawRate(double yaw, double current_time) {

	if (prev_time <= 0 || prev_time >= current_time) {
		prev_yaw = yaw;
		prev_time = current_time;
		return x_hat(0);
	}
	double dt = current_time - prev_time;
	if (dt < min_valid_dt || dt > max_valid_dt) {
		prev_yaw = yaw;
		prev_time = current_time;
		return x_hat(0);
	}
	double yaw_diff = yaw - prev_yaw;
	yaw_diff = fmod(yaw_diff + M_PI, 2 * M_PI);
	if (yaw_diff < 0) yaw_diff += 2 * M_PI;
	yaw_diff -= M_PI;
	double current_yaw_rate = yaw_diff / dt;
	yaw_rate_window.push_back(current_yaw_rate);
	if (yaw_rate_window.size() > yaw_rate_window_size) {
		yaw_rate_window.pop_front();
	}
	if (!yaw_rate_window.empty()) {
		smoothed_yaw_rate = 0.0;  // [FIX 2026-11-04] 累加前必须清零：否则每帧把上帧均值再次滚入，横摆角速度被泄漏积分污染，导致零偏解锁/冻结条件(0.8deg/s)误判
		for (double rate : yaw_rate_window) {
			smoothed_yaw_rate += rate;
		}
		smoothed_yaw_rate /= yaw_rate_window.size();
	}
	else {
		smoothed_yaw_rate = current_yaw_rate;
	}
	prev_yaw = yaw;
	prev_time = current_time;
	return smoothed_yaw_rate;
}


void AdaptiveBiasKalmanFilter::update(double yaw, double current_time) {

	if (std::isnan(yaw) || std::isnan(current_time) ||
		std::isinf(yaw) || std::isinf(current_time)) {
		return;
	}

	double yaw_rate_measurement = calculateSmoothedYawRate(yaw, current_time);

	Eigen::Vector2d K = P * H.transpose() / (H * P * H.transpose() + R);

	if (should_update_bias) {

		x_hat += K * (yaw_rate_measurement - H * x_hat);
		P = (Eigen::Matrix2d::Identity() - K * H) * P;
	}
	else {
		double innovation = yaw_rate_measurement - H * x_hat;
		x_hat(0) += K(0) * innovation;
		Eigen::Matrix2d temp_P = (Eigen::Matrix2d::Identity() - K * H) * P;
		temp_P(1, 1) = P(1, 1);
		P = temp_P;
	}


	checkUpdateCondition();
}

void AdaptiveBiasKalmanFilter::updateWindowEstimate(double steering_cmd) {
    // 添加新数据到窗口
    WindowData new_data{steering_cmd, v, smoothed_yaw_rate, Angle_in};
    data_window.push_back(new_data);
    
    // 维护窗口大小
    if(data_window.size() > window_params.window_size) {
        data_window.pop_front();
    }
    
    // 检查是否有足够数据
    if(data_window.size() < window_params.min_valid_points) {
        is_valid_scene = false;
        return;
    }
    
    // 检查是否满足稳态条件
    bool is_steady = true;
    for(const auto& data : data_window) {
        if(std::abs(data.yaw_rate) > window_params.yaw_rate_thresh || 
           data.speed < window_params.speed_thresh || std::abs(data.Angle) > window_params.Angle_thresh) {
            is_steady = false;
            break;
        }
    }
    
    if(!is_steady) {
        is_valid_scene = false;
        return;
    }
    
    // 计算统计量并剔除异常值
    std::vector<double> steering_vals;
    std::vector<double> speed_vals;
    std::vector<double> yaw_rate_vals;
    
    for(const auto& data : data_window) {
        steering_vals.push_back(data.steering_cmd);
        speed_vals.push_back(data.speed);
        yaw_rate_vals.push_back(data.yaw_rate);
    }
    
    // 计算均值和标准差
    double mean_steering = std::accumulate(steering_vals.begin(), steering_vals.end(), 0.0) / steering_vals.size();
    double std_steering = 0.0;
    for(double val : steering_vals) {
        std_steering += (val - mean_steering) * (val - mean_steering);
    }
    std_steering = std::sqrt(std_steering / steering_vals.size());
    
    // 筛选有效数据
    std::vector<double> valid_steering;
    std::vector<double> valid_speed;
    std::vector<double> valid_yaw_rate;
    
    for(size_t i = 0; i < steering_vals.size(); ++i) {
        if(std::abs(steering_vals[i] - mean_steering) < 3.0 * std_steering) {
            valid_steering.push_back(steering_vals[i]);
            valid_speed.push_back(speed_vals[i]);
            valid_yaw_rate.push_back(yaw_rate_vals[i]);
        }
    }
    
    // 计算窗口估计值
    if(valid_steering.size() >= window_params.min_valid_points) {
        is_valid_scene = true;
        double sum = 0.0;
        for(size_t i = 0; i < valid_steering.size(); ++i) {
            sum += valid_steering[i] - L * valid_yaw_rate[i] / valid_speed[i];
        }
        window_bias_estimate = sum / valid_steering.size();
    } else {
        is_valid_scene = false;
    }
}

double AdaptiveBiasKalmanFilter::getEstimatedBias() const {
	return x_hat(1);
}

double AdaptiveBiasKalmanFilter::getEstimatedYawRate() const {
	return x_hat(0);
}

double AdaptiveBiasKalmanFilter::getCalculatedYawRate() const {
	return smoothed_yaw_rate;
}

double AdaptiveBiasKalmanFilter::getWindowBiasEstimate() const {
    return window_bias_estimate;
}

bool AdaptiveBiasKalmanFilter::isValidScene() const {
    return is_valid_scene;
}