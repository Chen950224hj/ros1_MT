#ifndef LATERAL_CONTROLLER_H
#define LATERAL_CONTROLLER_H

class LateralController
{
public:
    double calculate(double reference_x, double reference_y, double reference_yaw,
                     double reference_angle, double preview_angle,
                     double x, double y, double yaw, double speed,
                     double actual_angle, double previous_command) const;

private:
    static double normalizeAngle(double angle);
    static double clampValue(double value, double lower, double upper);

    static const double cross_track_gain_;
    static const double heading_gain_;
    static const double speed_softening_;
    static const double yaw_rate_damping_;
    static const double straight_cross_track_gain_;
    static const double straight_heading_gain_;
    static const double straight_speed_softening_;
    static const double straight_yaw_rate_damping_;
    static const double straight_speed_gain_;
    static const double max_angle_;
    static const double max_angle_rate_;
    static const double control_period_;
};

#endif
