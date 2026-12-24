#include "LateralController.h"
#include "control_data.h"

#include <algorithm>
#include <cmath>
const double LateralController::cross_track_gain_ = 0.8;
const double LateralController::heading_gain_ = 1.2;
const double LateralController::speed_softening_ = 0.5;
const double LateralController::yaw_rate_damping_ = 0.4;
const double LateralController::straight_cross_track_gain_ = 0.4;
const double LateralController::straight_heading_gain_ = 1.5;
const double LateralController::straight_speed_softening_ = 0.8;
const double LateralController::straight_yaw_rate_damping_ = 0.35;
const double LateralController::straight_speed_gain_ = 0.06;
const double LateralController::max_angle_ = 32.0 * 3.14159265358979323846 / 180.0;
const double LateralController::max_angle_rate_ = 15.0 * 3.14159265358979323846 / 180.0;
const double LateralController::control_period_ = 0.1;

double LateralController::calculate(double reference_x, double reference_y, double reference_yaw,
                                    double reference_angle, double preview_angle,
                                    double x, double y, double yaw, double speed,
                                    double actual_angle, double previous_command) const
{
    const double dx = x - reference_x;
    const double dy = y - reference_y;
    const double cross_track_error = -std::sin(reference_yaw) * dx + std::cos(reference_yaw) * dy;
    const double heading_error = normalizeAngle(yaw - reference_yaw);
    const double speed_magnitude = std::abs(speed);
    const double heading_direction = speed >= 0.0 ? 1.0 : -1.0;
    const double yaw_rate = speed * std::tan(actual_angle) / vehicle_params::wheelbase_m;
    const double reference_yaw_rate = speed * std::tan(reference_angle) / vehicle_params::wheelbase_m;

    const double curve_gate = 2.0 * 3.14159265358979323846 / 180.0;
    const bool straight = std::abs(reference_angle) < curve_gate && std::abs(preview_angle) < curve_gate;
    const double cross_track_gain = straight
        ? straight_cross_track_gain_ + straight_speed_gain_ * speed_magnitude : cross_track_gain_;
    const double heading_gain = straight ? straight_heading_gain_ : heading_gain_;
    const double speed_softening = straight ? straight_speed_softening_ : speed_softening_;
    const double yaw_rate_damping = straight ? straight_yaw_rate_damping_ : yaw_rate_damping_;

    double desired = preview_angle
                   - heading_direction * heading_gain * heading_error
                   - std::atan2(cross_track_gain * cross_track_error, speed_magnitude + speed_softening)
                   - heading_direction * yaw_rate_damping * (yaw_rate - reference_yaw_rate);
    desired = clampValue(desired, -max_angle_, max_angle_);

    const double max_delta = max_angle_rate_ * control_period_;
    const double delta = clampValue(desired - previous_command, -max_delta, max_delta);
    return clampValue(previous_command + delta, -max_angle_, max_angle_);
}

double LateralController::normalizeAngle(double angle)
{
    const double pi = 3.14159265358979323846;
    while (angle >= pi) angle -= 2.0 * pi;
    while (angle < -pi) angle += 2.0 * pi;
    return angle;
}

double LateralController::clampValue(double value, double lower, double upper)
{
    return std::max(lower, std::min(value, upper));
}
