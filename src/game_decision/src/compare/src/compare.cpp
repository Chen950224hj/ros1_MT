#include <iostream>
#include <vector>
#include <map>
#include <cmath>
#include <iomanip>
#include <algorithm>
#include <limits>

/* 驾驶员类型枚举 */
enum class DriverType {
    CONSERVATIVE, // 保守型
    NORMAL, // 普通型
    AGGRESSIVE // 冲动型
};
/* 动作策略 */
enum class Action {
    ACCELERATE, // 加速
    DECELERATE // 减速
};

/* 车辆状态类 */
class Vehicle {
public:
    double distance; // 距冲突点的距离(m)
    double speed; // 速度(m/s)
    double accel; // 加速度(m/s²)
    DriverType type; // 驾驶员类型

    Vehicle(double d, double v, double a, DriverType t)
        : distance(d), speed(v), accel(a), type(t) {}

    void update(double dt) {
        // std::cout << "speed=" << speed <<"\n acc= " << accel <<"\n";
        speed += accel * dt;
        if (speed < 0) speed = 0;
        distance -= speed * dt;
        if (distance < 0) distance = 0;
    }
};

/* 博弈模型类 */
class IntersectionGameModel {

private:
    /* 安全防撞时间间隔(s) */
    const double t_th = 3.0;
    /* 最大加速度(m/s²) */
    const double a_max = 2.0;
    /* 最大减速度(m/s²) */
    const double a_min = -2.0;
    /* 收益权重 */
    const double alpha = 20; // 安全
    const double beta = 0.3; // 效率
    const double gamma = 0.2; // 舒适性
    std::pair<double, double> conflict_point;

public:
    struct UtilityResult
    {
        double total_utility;
        double hd_utility;
        double iv_utility;
        double safety;
        double hd_efficiency;
        double iv_efficiency;
        double hd_comfort;
        double iv_comfort;
    };
    
    /* 计算安全收益（论文公式4）*/
    double calculateSafetyUtility(const Vehicle& hd, const Vehicle& iv) const {
        /* 计算到达冲突点时间差 Δt */
        double t_hd = hd_time_to_conflict(hd);
        double t_iv = iv_time_to_conflict(iv);
        // double delta_t = std::abs(hd.distance/hd.speed - iv.distance/iv.speed);
        double delta_t = std::abs(t_hd - t_iv);
        double lambda = getDriverTypeFactor(hd.type, iv.type);
        double L_i = std::min(hd.distance, iv.distance);
        // double L_max = std::max(hd.distance, iv.distance);
        double L_max = 100.0; // 最大影响距离
        return -lambda * exp(-delta_t) * L_i / L_max;
    }

    double hd_time_to_conflict(const Vehicle& hd) const {
        // double dist = (39-hd.distance) ;
        double dist = 39 ;
        double v0 = hd.speed;
        /* 解二次方程: s = v0*t + 0.5*a*t^2 */
        if (std::abs(hd.accel) < 1e-3) {
            return dist / v0; // 匀速运动
        } else {
            double discriminant = v0*v0 + 2 * hd.accel * dist;
            if (discriminant < 0) {
                return std::numeric_limits<double>::infinity();
            }
            return (std::sqrt(discriminant) - v0) / hd.accel;
        }
    } 

    double iv_time_to_conflict( const Vehicle& iv) const {
        // double dist = (39-iv.distance) ;
        double dist = 39 ;
        double v0 = iv.speed;
        /* 解二次方程: s = v0*t + 0.5*a*t^2 */
        if (std::abs(iv.accel) < 1e-3) {
            return dist / v0; // 匀速运动
        } else {
            double discriminant = v0*v0 + 2 * iv.accel * dist;
            if (discriminant < 0) {
                return std::numeric_limits<double>::infinity();
            }
            return (std::sqrt(discriminant) - v0) / iv.accel;
        }
    } 

    /* 计算车辆到冲突点的距离 */
    // double distance_to_conflict(const Vehicle& vehicle) const {
    //     double dx = conflict_point.first - vehicle.distance;
    //     double dy = conflict_point.second - vehicle.y;
    //     return std::sqrt(dx*dx + dy*dy);
    // }


    /* 计算效率收益（论文公式5）*/
    double calculateEfficiencyUtility(const Vehicle& vehicle) const {

        if (vehicle.accel == 0) return 0; // 避免除以零
        double l_i = sqrt(pow(vehicle.speed/vehicle.accel, 2) + 
                         2*vehicle.distance/vehicle.accel) - 
                     vehicle.speed/vehicle.accel;
        return -(vehicle.distance - l_i) / vehicle.speed;

    }

    /* 计算舒适性收益（论文公式6）*/
    double calculateComfortUtility(double prev_accel, double curr_accel) const {
        return std::abs(curr_accel - prev_accel) / (a_max - a_min);
    }

    /* 计算综合收益（论文公式7）*/
    UtilityResult calculateTotalUtility(const Vehicle& hd, const Vehicle& iv, 
                               double hd_prev_accel, double iv_prev_accel) const {
        // std::cout << "hd_speed=" << hd.speed << "\t" << "iv_speed=" << iv.speed << "\n";
        
        double safety = calculateSafetyUtility(hd, iv);
        double hd_efficiency = calculateEfficiencyUtility(hd);
        double iv_efficiency = calculateEfficiencyUtility(iv);
        double hd_comfort = calculateComfortUtility(hd_prev_accel, hd.accel);
        double iv_comfort = calculateComfortUtility(iv_prev_accel, iv.accel);
        double norm_hd_eff = (hd_efficiency + 1) / 2; // 映射到[0,1]
        double norm_iv_eff = (iv_efficiency + 1) / 2;
        double hd_utility = alpha * safety + beta * norm_hd_eff + gamma * (1 - hd_comfort);
        double iv_utility = alpha * safety + beta * norm_iv_eff + gamma * (1 - iv_comfort);
        double total_utility = (hd_utility + iv_utility) / 2;
        // std::cout << "safety=, " << safety << "\t"
        // << "hd_efficiency=" << hd_efficiency << "\t"
        // << "iv_efficiency=" << iv_efficiency << "\t"
        // << "hd_comfort=" << hd_comfort << "\t"
        // << "iv_comfort=" << iv_comfort << "\n";
        // std::cout << "hd_u=" << hd_utility << "\t" << "iv_u=" << iv_utility << "\n";
        return {total_utility, hd_utility, iv_utility, safety, hd_efficiency, iv_efficiency, hd_comfort, iv_comfort}; // 综合双方收益
    }
    
    
    /* 获取驾驶员类型因子 */
    double getDriverTypeFactor(DriverType hdType, DriverType ivType) const {
        if (hdType == DriverType::CONSERVATIVE) return 0.8;
        if (hdType == DriverType::NORMAL) return 1.0;
        if (hdType == DriverType::AGGRESSIVE) return 1.2;
        if (ivType == DriverType::CONSERVATIVE) return 0.8;
        if (ivType == DriverType::NORMAL) return 1.0;
    }

    /* 获取可能的加速度值 */
    std::vector<double> getPossibleAccelerations(DriverType type) const {
        switch (type) {
            case DriverType::CONSERVATIVE: return {0.5, -0.5};
            case DriverType::NORMAL: return {1.0, -1.0};
            case DriverType::AGGRESSIVE: return {1.5, -1.5};
            default: return {0.0};
        }
    }

    /* 求解纳什均衡 */
    std::pair<double, double> findNashEquilibrium(const Vehicle& hd, const Vehicle& iv) const {
        auto hd_accels = getPossibleAccelerations(hd.type);
        auto iv_accels = getPossibleAccelerations(iv.type);
        /* 存储所有策略组合的收益 */
        std::vector<std::vector<double>> utilities(hd_accels.size(), std::vector<double>(iv_accels.size(), 0.0));
        std::vector<std::vector<double>> hd_utilities(hd_accels.size(), std::vector<double>(iv_accels.size(), 0.0));
        std::vector<std::vector<double>> iv_utilities(hd_accels.size(), std::vector<double>(iv_accels.size(), 0.0));
        std::vector<std::vector<double>> safety(hd_accels.size(), std::vector<double>(iv_accels.size(), 0.0));
        std::vector<std::vector<double>> hd_efficiency(hd_accels.size(), std::vector<double>(iv_accels.size(), 0.0));
        std::vector<std::vector<double>> iv_efficiency(hd_accels.size(), std::vector<double>(iv_accels.size(), 0.0));
        std::vector<std::vector<double>> hd_comfort(hd_accels.size(), std::vector<double>(iv_accels.size(), 0.0));
        std::vector<std::vector<double>> iv_comfort(hd_accels.size(), std::vector<double>(iv_accels.size(), 0.0));
        std::vector<std::vector<double>> norm_hd_eff(hd_accels.size(), std::vector<double>(iv_accels.size(), 0.0));
        std::vector<std::vector<double>> norm_iv_eff(hd_accels.size(), std::vector<double>(iv_accels.size(), 0.0));
        // std::cout << "hd_accels.size()=" << hd_accels.size() << "\t" << "iv_accels.size()=" << iv_accels.size() << "\n";
        /* 计算所有策略组合的收益 */
        std::cout << "\n┌──────────┬──────────┬──────────┬──────────┬──────────┬──────────┬──────────┬────────────┬────────────┬─────────────┬─────────────┬────────────┐\n";
        std::cout << "│ HD Accel │ HD Speed │ IV Accel │ IV Speed │  Safety  │  HD Eff  │  IV Eff  │ HD Comfort │ IV Comfort │ All HD Util │ All IV Util │ Total Util │\n";
        std::cout << "├──────────┼──────────┼──────────┼──────────┼──────────┼──────────┼──────────┼────────────┼────────────┼─────────────┼─────────────┼────────────┤\n";
    
        for (size_t i = 0; i < hd_accels.size(); ++i) {
            for (size_t j = 0; j < iv_accels.size(); ++j) {
                Vehicle temp_hd = hd;
                Vehicle temp_iv = iv;
                temp_hd.accel = hd_accels[i];
                temp_iv.accel = iv_accels[j];
                if (!check_constraints(hd, iv)) continue;
                // std::cout << "temp_hd.accel=" << temp_hd.accel << "\t"<< "temp_iv.accel=" << temp_iv.accel<< "\n";
                // TotalUtility = calculateTotalUtility(temp_hd, temp_iv, hd.accel, iv.accel);
                auto resutls = calculateTotalUtility(temp_hd, temp_iv, hd.accel, iv.accel);
                utilities[i][j] = resutls.total_utility;
                hd_utilities[i][j] = resutls.hd_utility;
                iv_utilities[i][j] = resutls.iv_utility;
                safety[i][j] = resutls.safety;
                hd_efficiency[i][j] = resutls.hd_efficiency;
                iv_efficiency[i][j] = resutls.iv_efficiency;
                hd_comfort[i][j] = resutls.hd_comfort;
                iv_comfort[i][j] = resutls.iv_comfort;
                norm_hd_eff[i][j] = (hd_efficiency[i][j] + 1) / 2; // 映射到[0,1]
                norm_iv_eff[i][j] = (iv_efficiency[i][j] + 1) / 2; // 映射到[0,1]
                std::cout << "│ " << std::setw(8) << std::fixed << std::setprecision(4) << hd_accels[i] << " │ "
                << std::setw(8) << std::fixed << std::setprecision(4) << hd.speed << " │ "
                << std::setw(8) << std::fixed << std::setprecision(4) << iv_accels[j] << " │ "
                << std::setw(8) << std::fixed << std::setprecision(4) << iv.speed << " │ "
                << std::setw(8) << std::fixed << std::setprecision(4) << safety[i][j] << " │ "
                << std::setw(8) << std::fixed << std::setprecision(4) << hd_efficiency[i][j] << " │ "
                << std::setw(8) << std::fixed << std::setprecision(4) << iv_efficiency[i][j] << " │ "
                << std::setw(10) << std::fixed << std::setprecision(4) << hd_comfort[i][j] << " │ "
                << std::setw(10) << std::fixed << std::setprecision(4) << iv_comfort[i][j] << " │ "
                << std::setw(11) << std::fixed << std::setprecision(4) << hd_utilities[i][j] << " │ "
                << std::setw(11) << std::fixed << std::setprecision(4) << norm_iv_eff[i][j] << " │ "
                << std::setw(10) << std::fixed << std::setprecision(4) << iv_utilities[i][j] << " │\n";
            }
        }
        std::cout << "└──────────┴──────────┴──────────┴──────────┴──────────┴──────────┴──────────┴────────────┴────────────┴─────────────┴─────────────┴────────────┘\n";
        
        /* 纳什均衡 */
        double best_hd_accel = 0.0;
        double best_iv_accel = 0.0;
        double max_utility = -std::numeric_limits<double>::max();

        for (size_t i = 0; i < hd_accels.size(); ++i) {
            for (size_t j = 0; j < iv_accels.size(); ++j) {
                bool is_nash = true;
                /* 检查HD是否有动机偏离 */
                for (size_t k = 0; k < hd_accels.size(); ++k) {
                    if (utilities[k][j] > utilities[i][j]) {
                        is_nash = false;
                        break;
                    }
                }
                /* 检查IV是否有动机偏离 */
                if (is_nash) {
                    for (size_t l = 0; l < iv_accels.size(); ++l) {
                        if (utilities[i][l] > utilities[i][j]) {
                            is_nash = false;
                            break;
                        }
                    }
                }
                /* 如果是纳什均衡且收益更高 */
                if (is_nash && utilities[i][j] > max_utility) {
                    max_utility = utilities[i][j];
                    best_hd_accel = hd_accels[i];
                    best_iv_accel = iv_accels[j];
                }
            }
        }
        
        std::cout << "\n最佳策略组合:\n";
        std::cout << "HD加速度: " << best_hd_accel << "\tIV加速度: " << best_iv_accel 
        << "\t最大效益值: " << max_utility << "\n";
        return {best_hd_accel, best_iv_accel};
    }

    /* 执行博弈决策 */
    void makeGameDecision(Vehicle& hd, Vehicle& iv) const {
        auto [hd_accel, iv_accel] = findNashEquilibrium(hd, iv);
        hd.accel = hd_accel;
        iv.accel = iv_accel;
    }

    /* 基于冲突表的协作算法（论文对比算法）*/
    void makeConflictTableDecision(Vehicle& hd, Vehicle& iv) const {
        if (hd.distance < iv.distance) {
            /* HD更接近冲突点，IV减速让行*/
            iv.accel = -1.0;
            hd.accel = 0.0;
        } else {
            /* IV更接近冲突点，HD减速让行*/
            hd.accel = -1.0;
            iv.accel = 0.0;
        }
    }

    /* 计算冲突时间(TTC)*/
    double calculateTTC(const Vehicle& hd, const Vehicle& iv) const {
        double relative_speed = std::abs(hd.speed - iv.speed);
        if (relative_speed < 1e-5) return 1000.0; // 避免除以零
        return std::abs(hd.distance - iv.distance) / relative_speed;
    }

    /* 检查约束条件*/
    bool check_constraints(const Vehicle& hd, const Vehicle& iv) const {
        /* 速度约束*/
        const double v_max = 15.0; // m/s
        /* 计算新速度*/
        double new_speed_hd = hd.speed + hd.accel;
        double new_speed_iv = iv.speed + iv.accel;
        if (new_speed_hd < 0 || new_speed_hd > v_max || 
            new_speed_iv < 0 || new_speed_iv > v_max) {
            return false;
        }
        /* 加速度约束*/
        const double a_min = -2.0, a_max = 2.0; // m/s²
        if (hd.accel < a_min || hd.accel > a_max || iv.accel < a_min || iv.accel > a_max) {
            return false;
        }
        /* 安全距离约束 */
        return true;

    }

    /* 检查是否存在冲突风险 */
    bool needGame(const Vehicle& hd, const Vehicle& iv) const {
        return calculateTTC(hd, iv) <= t_th;
    }
    /* 模拟车辆通过交叉口 */
    double simulate(Vehicle hd, Vehicle iv, bool useGameTheory = true) const {
        const double dt = 0.1; // 时间步长(s)
        double time = 0.0;
        double hd_prev_accel = hd.accel;
        double iv_prev_accel = iv.accel;

        while (hd.distance > 0 || iv.distance > 0) {
            /* 每0.5秒更新一次决策 */
            if (fmod(time, 0.5) < 1e-5) {
                if (useGameTheory) {
                    makeGameDecision(hd, iv);
                } else {
                    makeConflictTableDecision(hd, iv);
                }
            }
            /* 更新车辆状态 */
            hd_prev_accel = hd.accel;
            iv_prev_accel = iv.accel;
            hd.update(dt);
            iv.update(dt);
            time += dt;
            /* 检查冲突是否解除 */
            if (hd.distance <= 0 && iv.distance <= 0) {
                break;
            }
        }
        return time;
    }

    std::string driverTypeToString(DriverType type) const {
        switch (type) {
            case DriverType::CONSERVATIVE: return "保守型";
            case DriverType::NORMAL: return "普通型";
            case DriverType::AGGRESSIVE: return "冲动型";
            default: return "未知";
        }
    }
};

int main() {

    IntersectionGameModel gameModel;
    const double initialHdDistance = 39.0; // HD初始距离(m)
    const double initialIvDistance = 39.0; // IV初始距离(m)
    const double initialHdSpeed = 11.0; // HD初始速度(m/s)
    const double initialIvSpeed = 11.0; // IV初始速度(m/s)

    /* 不同驾驶员类型组合 */
    std::vector<std::pair<DriverType, DriverType>> testCases = {
        {DriverType::CONSERVATIVE, DriverType::CONSERVATIVE},
        {DriverType::CONSERVATIVE, DriverType::NORMAL},
        // {DriverType::CONSERVATIVE, DriverType::AGGRESSIVE},
        {DriverType::NORMAL, DriverType::CONSERVATIVE},
        {DriverType::NORMAL, DriverType::NORMAL},
        // {DriverType::NORMAL, DriverType::AGGRESSIVE}
        {DriverType::AGGRESSIVE, DriverType::CONSERVATIVE},
        {DriverType::AGGRESSIVE, DriverType::NORMAL}

    };

    std::cout << "=============== 博弈算法模拟结果 ===============\n";
    std::cout << "初始状态: HD距离=" << initialHdDistance << "m, 速度=" << initialHdSpeed << "m/s\n";
    std::cout << " IV距离=" << initialIvDistance << "m, 速度=" << initialIvSpeed << "m/s\n\n";

    for (const auto& [hdType, ivType] : testCases) {
        Vehicle hd(initialHdDistance, initialHdSpeed, 0.0, hdType);
        Vehicle iv(initialIvDistance, initialIvSpeed, 0.0, ivType);
        double gameTime = gameModel.simulate(hd, iv, true);
        std::cout << "HD类型: " << gameModel.driverTypeToString(hdType)
                  << " | IV类型: " << gameModel.driverTypeToString(ivType)
                  << " | 冲突消解时间: " << std::fixed << std::setprecision(1) << gameTime << "秒\n";
    }

    /* 与冲突表算法对比（保守型-保守型）*/
    // std::cout << "\n=============== 算法对比 (保守型-保守型) ===============\n";

    // Vehicle hdGame(initialHdDistance, initialHdSpeed, 0.0, DriverType::CONSERVATIVE);
    // Vehicle ivGame(initialIvDistance, initialIvSpeed, 0.0, DriverType::CONSERVATIVE);
    // double gameTime = gameModel.simulate(hdGame, ivGame, true);
    // Vehicle hdTable(initialHdDistance, initialHdSpeed, 0.0, DriverType::CONSERVATIVE);
    // Vehicle ivTable(initialIvDistance, initialIvSpeed, 0.0, DriverType::CONSERVATIVE);
    // double tableTime = gameModel.simulate(hdTable, ivTable, false);
    // std::cout << "博弈算法时间: " << gameTime << "秒\n";
    // std::cout << "冲突表算法时间: " << tableTime << "秒\n";
    // std::cout << "时间减少: " << (tableTime - gameTime) << "秒 (" 
    //           << std::fixed << std::setprecision(1) 
    //           << ((tableTime - gameTime) / tableTime * 100) << "%)\n";
    // return 0;

}