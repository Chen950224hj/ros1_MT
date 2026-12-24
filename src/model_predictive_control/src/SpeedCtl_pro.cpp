#include "SpeedCtl_pro.h"

LongitudinalController::LongitudinalController()
    : 
      max_throttle_rate_(8.0),
      throttle_deadzone_(6.0),
      brake_deadzone_(-0.3),
      current_mode_(THROTTLE_MODE),
      last_mode_(THROTTLE_MODE),
      last_throttle_(0.0),
      last_brake_(0.0),
      is_initialized_(false),
      is_stucked_(false),
      transition_progress_(0.0),
      transition_time_(1.0),
      throttle_hold_(0.0),
      brake_hold_(0.0),
      moving_count_(0) {}


double LongitudinalController::getthrottle(double acceleration) {
    
    //return 32.44*acceleration + 2.95;
    return 28*acceleration + 2.95;
}

double LongitudinalController::getbrake(double deceleration) {

    //std::vector<double> Dec = {-2,-1,-0.6,-0.3}; 
    std::vector<double> Dec = {-2,-1,-0.6,-0.2};     
    std::vector<double> a_down = {-3,-2.33,-1.24,-0.45};
    
    return linearInterpolate(Dec, a_down, deceleration);
}

double LongitudinalController::linearInterpolate(const std::vector<double>& x_vals,
                                                const std::vector<double>& y_vals,
                                                double x) {
    if (x_vals.empty() || y_vals.empty()) return 0.0;
    
    // 边界检查
    if (x <= x_vals.front()) return y_vals.front();
    if (x >= x_vals.back()) return y_vals.back();
    
    // 查找插值区间
    for (size_t i = 0; i < x_vals.size() - 1; ++i) {
        if (x >= x_vals[i] && x <= x_vals[i + 1]) {
            double t = (x - x_vals[i]) / (x_vals[i + 1] - x_vals[i]);
            return y_vals[i] + t * (y_vals[i + 1] - y_vals[i]);
        }
    }
    
    return 0.0;
}

double LongitudinalController::applyThrottleRateLimit(double throttle_cmd) {

    double max_change = max_throttle_rate_;
    double throttle_difference = throttle_cmd - last_throttle_;
    
    if (std::abs(throttle_difference) <= max_change) {
        return throttle_cmd;
    } else {
        if (throttle_difference > 0) {
            return last_throttle_ + max_change;
        } else {
            return last_throttle_ - max_change;
        }
    }
}

double LongitudinalController::applyThrottleDeadzone(double throttle_cmd) {
    if (throttle_cmd < throttle_deadzone_) 
    {
        return 0.0;
    }
    return throttle_cmd;
}

double LongitudinalController::applyBrakeDeadzone(double brake_cmd) {
    if (brake_cmd > brake_deadzone_) 
    {
        return 0.0;
    }
    return brake_cmd;
}


void LongitudinalController::delay(double& Acc, double& Dec) {
    // 1. 油门转刹车
    double decayRate;
    if (last_throttle_ > 0 && Acc == 0 && delayRemaining > 0) 
    { 
        //上一步是油门，这一步要刹车或松油门，且在延迟时间内
        delayRemaining = delayRemaining - 1;
        // 延迟期间只衰减油门，不执行刹车
        decayRate = std::max(5.0 , 0.4*last_throttle_); //变化率限制
        Acc = std::max(0.0, last_throttle_ - decayRate);
        Dec = 0;
    } 
    else 
    { 
        //一旦不是油门转刹车，延迟时间重置
        delayRemaining = 6;       
    }   
}

void LongitudinalController::handleModeTransition(  double desired_acceleration, 
                                                    double& throttle_cmd, 
                                                    double& brake_cmd) {
    // 确定目标模式
    ControlMode target_mode = (desired_acceleration >= 0) ? THROTTLE_MODE : BRAKE_MODE;
    
    // 模式未变化，直接返回
    if (current_mode_ == target_mode) {
        transition_progress_ = 0.0;
        return;
    }
    
    // 开始新的切换
    if (transition_progress_ == 0.0) {
        last_mode_ = current_mode_;
        
        if (last_mode_ == THROTTLE_MODE && target_mode == BRAKE_MODE) {
            current_mode_ = TRANSITION_TO_BRAKE;
            throttle_hold_ = last_throttle_;
            brake_hold_ = 0.0;
            target_brake_ = brake_cmd;
        } else if (last_mode_ == BRAKE_MODE && target_mode == THROTTLE_MODE) {
            current_mode_ = TRANSITION_TO_THROTTLE;
            brake_hold_ = last_brake_;
            throttle_hold_ = 0.0;
            target_throttle_ = throttle_cmd;
        }
    }
    
    // 更新切换进度
    double dt = 0.1;
    transition_progress_ += dt / transition_time_;
    transition_progress_ = std::min(1.0, transition_progress_);
    
    // 根据当前切换状态处理
    switch (current_mode_) {
        case TRANSITION_TO_BRAKE:
            // 油门转刹车：先完全释放油门，再应用刹车
            if (transition_progress_ < 0.7) {
                // 第一阶段：油门衰减到0
                double blend = 1.0 - (transition_progress_ / 0.7);
                throttle_cmd = throttle_hold_ * blend;
                brake_cmd = 0.0;  // 刹车保持为0
            } else {
                // 第二阶段：刹车从0增加到目标值
                double blend = (transition_progress_ - 0.7) / 0.3;
                throttle_cmd = 0.0;  // 油门保持为0
                brake_cmd = target_brake_ * blend;
            }
            break;
            
        case TRANSITION_TO_THROTTLE:
            // 刹车转油门：先完全释放刹车，再应用油门
            if (transition_progress_ < 0.3) {
                // 第一阶段：刹车衰减到0
                double blend = 1.0 - (transition_progress_ / 0.3);
                brake_cmd = brake_hold_ * blend;
                throttle_cmd = 0.0;  // 油门保持为0
            } else {
                // 第二阶段：油门从0增加到目标值
                double blend = (transition_progress_ - 0.3) / 0.7;
                brake_cmd = 0.0;  // 刹车保持为0
                throttle_cmd = target_throttle_ * blend;
            }
            break;
            
        default:
            // 正常模式，不需要特殊处理
            break;
    }
    
    // 切换完成
    if (transition_progress_ >= 1.0) {
        current_mode_ = target_mode;
        transition_progress_ = 0.0;
    }
}


void LongitudinalController::update(double desired_acceleration, 
                                    double current_speed,
                                    double target_speed,
                                    double& throttle_output,
                                    double& brake_output,
                                    int stucking_flag) {
    // if (!is_initialized_) {
    //     throttle_output = 0.0;
    //     brake_output = 0.0;
    //     return;
    // }
   
    // 前馈控制量计算
    double throttle_ff = 0.0;
    double brake_ff = 0.0;
    double speed_error = abs(target_speed) - abs(current_speed);
    if (speed_error >= 0) 
    {
        // 加速工况 - 使用油门
        throttle_ff = 0.4 * getthrottle(desired_acceleration);
        if (throttle_ff < 0)
        {
        	throttle_ff = 0;
        }
        brake_ff = 0;
    } else {
        // 减速工况 - 使用刹车
        throttle_ff = 0;
        brake_ff = 0.4 * getbrake(desired_acceleration);
        if (brake_ff > 0)
        {
        	brake_ff = 0;
        }
    }
    
    // PI反馈控制
    double throttle_fb = 0.0;
    double brake_fb = 0.0;

    
    if(stucking_flag >= 50 && abs(current_speed) <= 0.5)
    {
        if(!is_stucked_)
        {
            throttle_pi_.setGains(40,8);
            moving_count_ = 0;
            is_stucked_ = true;
        }
    }else
    {
        if(is_stucked_)
        {
            moving_count_ += 1;
            if(moving_count_ >= 10)
            {
                throttle_pi_.setGains(28,0.8);
                moving_count_ = 0;
                is_stucked_ = false;
            }
        }
        else
        {
            moving_count_ = 0;
        }
    }



     if (speed_error >= 0) {
         // 油门PI控制
         throttle_fb = throttle_pi_.update(speed_error);
         brake_fb = 0;
         //ROS_INFO("throttle_fb is %f", throttle_fb);
     } else {
         // throttle_pi_.reset();  // 重置油门积分器
         throttle_fb = 0;
         brake_fb = speed_error * 0.3;
     }
    
    // 合并前馈和反馈
    double throttle_cmd = throttle_ff + throttle_fb;
    double brake_cmd = brake_ff + brake_fb;
    
    // // 死区处理
    //throttle_cmd = applyThrottleDeadzone(throttle_cmd);
    //brake_cmd = applyBrakeDeadzone(brake_cmd);
    
    // 限幅
    throttle_cmd = std::max(0.0, std::min(40.0, throttle_cmd));
    brake_cmd = std::min(0.0, std::max(-3.0, brake_cmd));
    
    // 平滑切换处理
    //handleModeTransition(speed_error, throttle_cmd, brake_cmd);
    // delay(throttle_cmd , brake_cmd);
     
    // 变化率限制
    throttle_cmd = applyThrottleRateLimit(throttle_cmd);

    throttle_output = throttle_cmd;
    brake_output = brake_cmd;
    
    // 更新状态
    last_throttle_ = throttle_output;
    last_brake_ = brake_output;
}

void LongitudinalController::reset() {
    throttle_pi_.reset();

    last_throttle_ = 0.0;
    last_brake_ = 0.0;
    current_mode_ = THROTTLE_MODE;
    last_mode_ = THROTTLE_MODE;
    transition_progress_ = 0.0;
}
