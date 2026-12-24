#ifndef SPEEDCTL_PRO_H
#define SPEEDCTL_PRO_H

#include <vector>
#include <map>
#include <deque>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <iostream>
#include "ros/ros.h"

class PIController {
private:
    double kp_;           // 比例系数
    double ki_;           // 积分系数
    double integral_;     // 积分项
    double output_max_;   // 输出上限
    double output_min_;   // 输出下限
    double integral_max_; // 积分限幅
    bool enabled_;        // 使能标志

public:
    PIController(double kp = 30, double ki = 0.8, 
                 double output_max = 35, double output_min = 0.0,
                 double integral_max = 10)
        : kp_(kp), ki_(ki), integral_(0.0), 
          output_max_(output_max), output_min_(output_min),
          integral_max_(integral_max), enabled_(true) {}

    double update(double error) 
    {
        if (!enabled_) return 0.0;
        double dt = 0.1;

        // 积分项更新（带限幅）
        integral_ += error * dt;
        integral_ = std::max(-integral_max_, std::min(integral_max_, integral_));
        
        // PI计算
        double output = kp_ * error + ki_ * integral_;
        
        // 输出限幅
        return std::max(output_min_, std::min(output_max_, output));
    }

    void reset() {
        integral_ = 0.0;
    }

    void setEnabled(bool enabled) {
        enabled_ = enabled;
        if (!enabled) reset();
    }

    void setGains(double kp, double ki) {
        kp_ = kp;
        ki_ = ki;
    }

    bool isEnabled() const { return enabled_; }
};

class LongitudinalController {
private:
    // 控制模式
    enum ControlMode {
        THROTTLE_MODE,
        BRAKE_MODE,
        TRANSITION_TO_BRAKE,  // 油门转刹车过渡
        TRANSITION_TO_THROTTLE // 刹车转油门过渡
    };
    
    // 控制器
    PIController throttle_pi_;
    
    // 控制参数
    double max_throttle_rate_;      // 最大油门变化率 (%/s)
    double max_brake_rate_;         // 最大刹车变化率 (%/s)
    double throttle_deadzone_;      // 油门死区
    double brake_deadzone_;         // 刹车死区

    // 状态变量
    ControlMode current_mode_;
    ControlMode last_mode_;
    double last_throttle_;
    double last_brake_;
    bool is_initialized_;
    bool is_stucked_;
    int moving_count_;
    
    // 平滑切换参数
    double transition_progress_;    // 切换进度 0-1
    double transition_time_;        // 切换时间
    double throttle_hold_;          // 切换时保持的油门值
    double brake_hold_;             // 切换时保持的刹车值
    double target_brake_;           // 目标刹车值
    double target_throttle_;        // 目标油门值
    double delayRemaining = 6; //油门转刹车衰减时间

public:
    LongitudinalController();
    
    // 主控制函数
    void update(double desired_acceleration, 
               double current_speed,
               double target_speed,
               double& throttle_output,
               double& brake_output,
               int stucking_flag);
    
    // 状态获取
    ControlMode getCurrentMode() const { return current_mode_; }
    double getLastThrottle() const { return last_throttle_; }
    double getLastBrake() const { return last_brake_; }
    bool isInitialized() const { return is_initialized_; }
    
    // 重置
    void reset();

private:
    // 获取油门刹车
    double getthrottle(double acceleration);
    double getbrake(double deceleration);
    
    // 变化率限制
    double applyThrottleRateLimit(double throttle_cmd);
    
    // 平滑切换处理
    void handleModeTransition(double desired_acceleration, 
                            double& throttle_cmd, 
                            double& brake_cmd);
    void delay(double& Acc, double& Dec);
    // 死区处理
    double applyThrottleDeadzone(double throttle_cmd);
    double applyBrakeDeadzone(double brake_cmd);
    
    // 辅助函数
    double linearInterpolate(const std::vector<double>& x_vals,
                           const std::vector<double>& y_vals,
                           double x);
};

#endif // SPEEDCTL_PRO_H
