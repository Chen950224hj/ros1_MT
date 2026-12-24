#include "SpeedFusion.h"
#include <cmath> 

SpeedFusion::SpeedFusion(double process_noise_q, double measure_noise_r)
    : Q_(process_noise_q), R_(measure_noise_r), 
      x_est_(0.0), P_(1.0), 
      last_chassis_speed_(0.0), initialized_(false) {}
void SpeedFusion::reset() {
    initialized_ = false;
    x_est_ = 0.0;
    P_ = 1.0;
    last_chassis_speed_ = 0.0;
}
double SpeedFusion::update(double chassis_speed, double gps_speed) {
    if (!initialized_) {
        last_chassis_speed_ = chassis_speed;
        x_est_ = gps_speed;
        initialized_ = true;
        return x_est_;
    }

    // 如果底盘车速几乎为0，强制输出0
    if (std::fabs(chassis_speed) < ZUP_THRESHOLD) {
        x_est_ = 0.0;
        P_ = 0.1;
        last_chassis_speed_ = chassis_speed;
        return 0.0;
    }

    double delta_v = chassis_speed - last_chassis_speed_;
    double x_pred = x_est_ + delta_v;
    double P_pred = P_ + Q_;

    double K = P_pred / (P_pred + R_);
    x_est_ = x_pred + K * (gps_speed - x_pred);
    P_ = (1.0 - K) * P_pred;
    last_chassis_speed_ = chassis_speed;
    return x_est_;
}