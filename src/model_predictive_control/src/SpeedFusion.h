#ifndef SPEED_FUSION_H
#define SPEED_FUSION_H

class SpeedFusion {

public:

    SpeedFusion(double process_noise_q = 0.001, double measure_noise_r = 2.0);

    double update(double chassis_speed, double gps_speed);

    void reset();

private:

    // 卡尔曼滤波状态变量
    double x_est_;      // 估计的最优车速 
    double P_;          // 估计误差协方差 

    // 调优参数
    double Q_;          // Process Noise
    double R_;          // Measurement Noise
    
    // 辅助变量
    double last_chassis_speed_;
    bool initialized_;

    // 内部参数
    const double ZUP_THRESHOLD = 0.1; // 零速更新阈值，底盘小于此值强制为0
};

#endif // SPEED_FUSION_H