#include "wheel_slip_monitor.h"
#include <math.h>
#include "ros/ros.h" // ROS_WARN

double slip_ratio_th_on = 0.30;//进入打滑阈值
double slip_ratio_th_off = 0.20;//退出打滑阈值
int    slip_hold_frames = 3;//打滑判断时间常数
double min_v_for_slip = 0.5;//低速不判断

// ---- 输出结果 ----
double slip_ratio_fl = 0;
double slip_ratio_fr = 0;
double slip_ratio_rl = 0;
double slip_ratio_rr = 0;
int    slip_wheel_flag = 0;

static int slip_wheel_flag_raw = 0; // 本帧滞回后瞬时判定
static int slip_hold_cnt = 0;       // 连续超阈帧计数

void WheelSlipMonitor_Update(double gps_v, double wheel_fl_kmh, double wheel_fr_kmh,
                             double wheel_rl_kmh, double wheel_rr_kmh)
{
    double v_ref = fabs(gps_v);        // 参考车速
    double vw_fl = wheel_fl_kmh; // 轮速 km/h -> m/s
    double vw_fr = wheel_fr_kmh;
    double vw_rl = wheel_rl_kmh;
    double vw_rr = wheel_rr_kmh;

    int raw = 0;
    if (v_ref > min_v_for_slip) // 低速保护：分母太小/低速GPS不准时不判
    {
        slip_ratio_fl = (vw_fl - v_ref) / v_ref; // 正=空转(驱动滑)，负=抱死(制动滑)
        slip_ratio_fr = (vw_fr - v_ref) / v_ref;
        slip_ratio_rl = (vw_rl - v_ref) / v_ref;
        slip_ratio_rr = (vw_rr - v_ref) / v_ref;
        // 滞回：该轮上一帧已在打滑则用退出阈值，否则用进入阈值
        if (fabs(slip_ratio_fl) > ((slip_wheel_flag_raw & 1) ? slip_ratio_th_off : slip_ratio_th_on)) raw |= 1;
        if (fabs(slip_ratio_fr) > ((slip_wheel_flag_raw & 2) ? slip_ratio_th_off : slip_ratio_th_on)) raw |= 2;
        if (fabs(slip_ratio_rl) > ((slip_wheel_flag_raw & 4) ? slip_ratio_th_off : slip_ratio_th_on)) raw |= 4;
        if (fabs(slip_ratio_rr) > ((slip_wheel_flag_raw & 8) ? slip_ratio_th_off : slip_ratio_th_on)) raw |= 8;
    }
    slip_wheel_flag_raw = raw;
    slip_hold_cnt = (raw != 0) ? (slip_hold_cnt + 1) : 0; // 连续超阈计数

    int slip_prev = slip_wheel_flag;
    slip_wheel_flag = (slip_hold_cnt >= slip_hold_frames) ? raw : 0;
    if (slip_wheel_flag != 0 && slip_prev == 0) // 打滑开始，打一条
    {
        ROS_WARN("[SLIP] 打滑开始: flag=%d, lambda_fl=%.2f fr=%.2f rl=%.2f rr=%.2f, gps_v=%.2f",
                 slip_wheel_flag, slip_ratio_fl, slip_ratio_fr, slip_ratio_rl, slip_ratio_rr, gps_v);
    }
    else if (slip_wheel_flag == 0 && slip_prev != 0) // 打滑结束，打一条
    {
        ROS_WARN("[SLIP] 打滑结束: gps_v=%.2f", gps_v);
    }
}

void WheelSlipMonitor_Reset()
{
    slip_wheel_flag = 0;
    slip_wheel_flag_raw = 0;
    slip_hold_cnt = 0;
}
