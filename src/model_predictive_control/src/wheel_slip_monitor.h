#ifndef WHEEL_SLIP_MONITOR_H
#define WHEEL_SLIP_MONITOR_H

// ===================== WheelSlipMonitor 打滑检测模块 =====================
// 方法：基于独立地速基准的逐轮滑移率滞回检测（代号"地锚法"）
// 原理：参考车速 v 用独立的 GPS 地速（不用轮速系的底盘车速，避免同源循环导致 λ 恒≈0），
//       逐轮计算滑移率 λ=(轮线速度−v)/v，|λ|>阈值即判该轮打滑；
//       滞回阈值(进入/退出)防临界抖动 + 连续N帧确认防瞬时尖峰。
// 单位约定：gps_v 为 m/s（带符号，倒车为负，内部取绝对值）；轮速为 km/h 线速度（内部转 m/s）。

// ---- 可调参数（需实车标定，矿山碎石/泥泞路面宜放宽） ----
extern double slip_ratio_th_on;   // 打滑进入阈值(无量纲)，默认 0.30
extern double slip_ratio_th_off;  // 打滑退出阈值(滞回)，默认 0.20，须 < 进入阈值
extern int    slip_hold_frames;   // 连续超阈N帧才确认打滑，默认 3（10Hz 下≈0.3s）
extern double min_v_for_slip;     // 车速低于此值(m/s)不判打滑，默认 0.5

// ---- 输出结果 ----
extern double slip_ratio_fl;      // 前左轮滑移率（正=空转/驱动滑，负=抱死/制动滑）
extern double slip_ratio_fr;      // 前右轮滑移率
extern double slip_ratio_rl;      // 后左轮滑移率
extern double slip_ratio_rr;      // 后右轮滑移率
extern int    slip_wheel_flag;    // 打滑确认输出：bit0前左 bit1前右 bit2后左 bit3后右，0=无打滑

// 每个控制周期调用一次（仅在进入智驾后调用）
void WheelSlipMonitor_Update(double gps_v, double wheel_fl_kmh, double wheel_fr_kmh,
                             double wheel_rl_kmh, double wheel_rr_kmh);

// 退出智驾时调用：清空打滑状态与计数，防止残留标志带入下次智驾
void WheelSlipMonitor_Reset();

#endif // WHEEL_SLIP_MONITOR_H
