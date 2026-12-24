#include "narrow_road_decision.h"
#include "../task_manager/task_manager.h"
#include <string.h>
#include <typeinfo>
#include "../task/task_factory.h"
#include "../task_base/task_base.h"
#include "../task/standby.h"
#include "../task/ui_track_task.h"
#include "../task/dispatch_task.h"
#include "../share_data/share_data.h"
#include "../gci/datastream_gci.h"

namespace zpollo
{
    namespace decider
    {
        Narrow_road_decision *Narrow_road_decision::m_pInstance = new Narrow_road_decision();

        Narrow_road_decision *Narrow_road_decision::GetInstance()
        {
            if (NULL == m_pInstance)
            {
                if (NULL == m_pInstance)
                {
                    m_pInstance = new Narrow_road_decision();
                }
            }
            return m_pInstance;
        }

        void Narrow_road_decision::Action()
        {
            ShareData::GetInstance()->SetNarrowInputData();
            IntersectionGameModel gameModel;
            ShareData::GetInstance()->GetInputData(state_input_data_);
            ShareData::GetInstance()->GetOutputData(state_output_data_);
            ShareData::GetInstance()->GetInputData(narrow_input_data_);
            ShareData::GetInstance()->SetOutputData(narrow_output_data_);

            Paras para = ShareData::GetParaInputData();
            std::vector<VehicleData> Vehicles;

            narrow_output_data_.is_narrow = false;
            narrow_output_data_.is_conflict = false;
            narrow_output_data_.is_start_game = false;

            VehicleData vehicle_data;
            vehicle_data.id = "mqtt_miningtruck-05";
            vehicle_data.position_x = narrow_input_data_.gps_info.e;
            vehicle_data.position_y = narrow_input_data_.gps_info.n;
            vehicle_data.position_z = narrow_input_data_.gps_info.Altitude;
            vehicle_data.speed = 3.14*narrow_input_data_.gps_info.vel;
            vehicle_data.accel = narrow_input_data_.gps_info.acc_x;
            vehicle_data.length = para.vehicle.length;
            vehicle_data.width = para.vehicle.width;
            vehicle_data.type = DriverType::CONSERVATIVE;
            Vehicles.push_back(vehicle_data);

            for (int i = 0; i < narrow_input_data_.trucksInfo.sub_vehicle.size(); i++)
            {
                const auto &sub_vehicle = narrow_input_data_.trucksInfo.sub_vehicle[i];
                VehicleData other_vehicle_data;
                other_vehicle_data.id = narrow_input_data_.trucksInfo.sub_vehicle[i].frame_id;
                other_vehicle_data.position_x = sub_vehicle.vehicle_pose.position_x;
                other_vehicle_data.position_y = sub_vehicle.vehicle_pose.position_y;
                other_vehicle_data.position_z = sub_vehicle.vehicle_pose.heading;
                // other_vehicle_data.is_conflict = sub_vehicle.is_conflict;
                // other_vehicle_data.is_start_game = sub_vehicle.is_start_game;
                other_vehicle_data.speed = 3.14*sub_vehicle.vel;
                other_vehicle_data.accel = sub_vehicle.acc;
                other_vehicle_data.length = para.vehicle.length;
                other_vehicle_data.width = para.vehicle.width;
                other_vehicle_data.type = DriverType::CONSERVATIVE;

                Vehicles.push_back(other_vehicle_data);
            }

            std::vector<std::pair<DriverType, DriverType>> two_testCases = {
                {DriverType::CONSERVATIVE, DriverType::CONSERVATIVE},
                // {DriverType::CONSERVATIVE, DriverType::NORMAL},
                // {DriverType::NORMAL, DriverType::CONSERVATIVE},
                // {DriverType::NORMAL, DriverType::NORMAL},
                // {DriverType::AGGRESSIVE, DriverType::CONSERVATIVE},
                // {DriverType::AGGRESSIVE, DriverType::NORMAL},
            };

            std::vector<std::tuple<DriverType, DriverType, DriverType>> three_testCases = {
                {DriverType::CONSERVATIVE, DriverType::CONSERVATIVE, DriverType::CONSERVATIVE},
                {DriverType::CONSERVATIVE, DriverType::NORMAL, DriverType::NORMAL},
                // {DriverType::CONSERVATIVE, DriverType::AGGRESSIVE},
                {DriverType::NORMAL, DriverType::CONSERVATIVE, DriverType::CONSERVATIVE},
                {DriverType::NORMAL, DriverType::NORMAL, DriverType::NORMAL},
                {DriverType::AGGRESSIVE, DriverType::CONSERVATIVE, DriverType::CONSERVATIVE},
                {DriverType::AGGRESSIVE, DriverType::NORMAL, DriverType::NORMAL},
            };

            if (Vehicles.size() == 2)
            {
                // double gameModel = simulate_two(Vehicles[0], Vehicles[1],true);
                // for (const auto& [CarAType, CarBType]:two_testCases){
                for (const auto &testCases : two_testCases)
                {
                    VehicleData car1 = Vehicles[0];
                    VehicleData car2 = Vehicles[1];
                    car1.type = testCases.first;
                    car2.type = testCases.second;
                    double gameModel = simulate_two(car1, car2, true);
                }
            }

            if (Vehicles.size() == 3)
            {
                for (const auto &[CarAType, CarBType, CarCType] : three_testCases)
                {
                    double gameModel = simulate_three(Vehicles[0], Vehicles[1], Vehicles[2], true);
                }
            }
        }

        double Narrow_road_decision::calculateSafetyUtility(const VehicleData& car, const VehicleData& other_car, double car_accel, double other_car_accel ,double car_L, double other_car_L, double car_T, double other_car_T) const 
        {
            double safety_util = 10*exp(-std::abs(car_T - other_car_T) / 10) * car_L / (car_L+other_car_L);
            // double safety_util = 30*( 1 / ( 1 + (std::abs(car_T + other_car_T) / 2 ) * (std::abs(car_T + other_car_T) / 2 )));
            // double safety_util = 0.5* log10(std::abs(car_T + other_car_T)/2);
            // 根据驾驶员类型调整
            double factor = 1.0;
            switch (car.type) 
            {
                case DriverType::CONSERVATIVE: factor = 1.2; break;
                case DriverType::AGGRESSIVE: factor = 0.8; break;
                default: factor = 1.0;
            }
            return -safety_util * factor;
        }

        double Narrow_road_decision::calculateEfficiencyUtility(const VehicleData &car, const VehicleData& other_car, double accel, double car_L, double other_car_L, double car_T, double other_car_T) const
        {
            double t_i = 0.0;
            if (std::abs(accel) < 1e-6)
            {
                if (car.speed < 1e-6)
                {
                    return -10;
                }
                else
                {
                    t_i = 0;
                    return t_i;
                }   
            }
            if (std::abs(car.speed) < 1e-6)
            {
                t_i = 50 * accel;
                return t_i;
            }
            else
            {
                t_i = -0.1*(car_T - (car_L / car.speed));
                return t_i;
            }
                
        }


        double Narrow_road_decision::calculatesafetyutility_A(const VehicleData &CarA, const VehicleData &CarB, double CarA_accels,double CarB_accels) const
        {
            Paras para = ShareData::GetParaInputData();
            double delta_t = calculateTTCWithAccel(CarA, CarB,CarA_accels,CarB_accels);
            double lamba = getDriverTypeFactor(CarA.type, CarB.type);
            double L_i = 0;
            if (std::abs(CarA.position_y - para.narrow_road.over_narrow_point_y) > std::abs(CarA.position_y - para.narrow_road.start_narrow_point_y))
            {
                L_i = std::abs(para.narrow_road.start_narrow_point_y - CarA.position_y);
            }
            else
            {
                L_i = std::abs(CarA.position_y - para.narrow_road.over_narrow_point_y);
            }
            // std::cout << "\n L_i" <<  L_i << "\n";
            // std::cout << "\n delta_t" <<  delta_t << "\n";
            
            double L_max = 100.0;
            // std::cout << "\n safty" <<  -lamba /* exp(-delta_t / 10) * L_i / L_max << "\n";
            return -lamba * exp(-delta_t /100 ) * L_i / L_max;
        }

        double Narrow_road_decision::calculatesafetyutility_B(const VehicleData &CarA, const VehicleData &CarB, double CarA_accels,double CarB_accels) const
        {
            Paras para = ShareData::GetParaInputData();
            double delta_t = calculateTTCWithAccel(CarA, CarB,CarA_accels,CarB_accels);
            double lamba = getDriverTypeFactor(CarA.type, CarB.type);
            double L_i = 0;
            if (std::abs(CarB.position_y - para.narrow_road.over_narrow_point_y) > std::abs(CarB.position_y - para.narrow_road.start_narrow_point_y))
            {
                L_i = std::abs(para.narrow_road.start_narrow_point_y - CarB.position_y);
            }
            else
            {
                L_i = std::abs(CarB.position_y - para.narrow_road.over_narrow_point_y);
            }
            // std::cout << "\n L_i" <<  L_i << "\n";
            double L_max = 100.0;
            return -lamba * exp(-delta_t/100) * L_i / L_max;
        }

        double Narrow_road_decision::calculateEfficiencyUtility_A(const VehicleData &vehicle, double CarA_accels) const
        {
            Paras para = ShareData::GetParaInputData();
            if (vehicle.speed == 0)
                return 0;
            double vehicle_accel = CarA_accels;
            double L_i = 0;

            if (std::abs(vehicle.position_y - para.narrow_road.over_narrow_point_y) > std::abs(vehicle.position_y - para.narrow_road.start_narrow_point_y))
            {
                L_i = std::abs(para.narrow_road.start_narrow_point_y - vehicle.position_y);
            }
            else
            {
                L_i = std::abs(vehicle.position_y - para.narrow_road.over_narrow_point_y);
            }

            double t_i = sqrt(std::abs(pow(vehicle.speed / vehicle_accel, 2) + 2 * L_i / vehicle_accel)) - vehicle.speed / vehicle_accel;
            return -(t_i - (L_i / vehicle.speed)) ;
        }

        double Narrow_road_decision::calculateEfficiencyUtility_B(const VehicleData &vehicle, double CarB_accels) const
        {
            Paras para = ShareData::GetParaInputData();
            if (vehicle.speed == 0)
                return 0;
            double vehicle_accel = CarB_accels;
            double L_i = 0;

            if (std::abs(vehicle.position_y - para.narrow_road.over_narrow_point_y) > std::abs(vehicle.position_y - para.narrow_road.start_narrow_point_y))
            {
                L_i = std::abs(para.narrow_road.start_narrow_point_y - vehicle.position_y);
            }
            else
            {
                L_i = std::abs(vehicle.position_y - para.narrow_road.over_narrow_point_y);
            }

            double t_i = sqrt(std::abs(pow(vehicle.speed / vehicle_accel, 2) + 2 * L_i / vehicle_accel)) - vehicle.speed / vehicle_accel;
            return -(t_i - (L_i / vehicle.speed)) ;
        }

        double Narrow_road_decision::calculateComfortUtility(double prev_accel, double curr_accel) const
        {
            return std::abs(curr_accel - prev_accel) / 4;
        }

        double Narrow_road_decision::getDriverTypeFactor(DriverType CarAType, DriverType CarBType) const
        {
            if (CarAType == DriverType::CONSERVATIVE)
                return 0.8;
            if (CarAType == DriverType::NORMAL)
                return 1.0;
            if (CarAType == DriverType::AGGRESSIVE)
                return 1.2;
            if (CarBType == DriverType::CONSERVATIVE)
                return 0.8;
            if (CarBType == DriverType::NORMAL)
                return 1.0;
            return 1.0;
        }

        std::vector<double> Narrow_road_decision::getPossibleAccelerations(DriverType type) const
        {
            switch (type)
            {
            case DriverType::CONSERVATIVE:
                return {0.5, -0.5};
            case DriverType::NORMAL:
                return {1.0, -1.0};
            case DriverType::AGGRESSIVE:
                return {1.5, -1.5};
            default:
                return {0.0};
            }
        }

        double Narrow_road_decision::calculateTimeToConflict(const VehicleData& car, double car_accel, double distance) const 
        {
            // 二次方程：0.5*a*t² + v*t - distance = 0

            // ROS_INFO("car_accel= %.4f, distance= %.4f, car.speed= %.4f", car_accel, distance, car.speed);
            double a = 0.5 * car_accel;
            double b = car.speed;
            double c = -distance;
            double discriminant = b * b - 4 * a * c;

            if (discriminant < 0) 
            {
                // 无实数解，使用匀速近似
                if (std::abs(car.speed) > 1e-6) 
                {
                    return distance / car.speed;
                }
                return 500;

            }
            double t1 = (-b + std::sqrt(discriminant)) / (2 * a);
            double t2 = (-b - std::sqrt(discriminant)) / (2 * a);
            
            // ROS_INFO("t1= %.4f, t2= %.4f", t1, t2);
            

            // 返回最小的正实数解
            double valid_time = std::numeric_limits<double>::max();

            if (t1 > 1e-6 && t1 < valid_time) valid_time = t1;
            if (t2 > 1e-6 && t2 < valid_time) valid_time = t2;
            if (valid_time == std::numeric_limits<double>::max()) {
                // 没有正实数解，使用匀速近似
                if (std::abs(car.speed) > 1e-6)
                {
                    valid_time = distance / car.speed;
                }else
                {
                    valid_time = 500;
                }
            }
            // ROS_INFO("valid_time= %.4f", valid_time);

            return valid_time;
        }


        std::pair<double, double> Narrow_road_decision::findNashEquilibrium(const VehicleData &CarA, const VehicleData &CarB, double conflict_pos1, double conflict_pos2)
        {
            // auto CarA_accels = getPossibleAccelerations(CarA.type);
            // auto CarB_accels = getPossibleAccelerations(CarB.type);
            // /* 存储所有策略组合的收益 */
            // std::vector<std::vector<double>> utilities(CarA_accels.size(), std::vector<double>(CarB_accels.size(), 0.0));
            // std::vector<std::vector<double>> CarA_utilities(CarA_accels.size(), std::vector<double>(CarB_accels.size(), 0.0));
            // std::vector<std::vector<double>> CarB_utilities(CarA_accels.size(), std::vector<double>(CarB_accels.size(), 0.0));
            // std::vector<std::vector<double>> resutls_safety(CarA_accels.size(), std::vector<double>(CarB_accels.size(), 0.0));
            // std::vector<std::vector<double>> resutls_CarA_efficiency(CarA_accels.size(), std::vector<double>(CarB_accels.size(), 0.0));
            // std::vector<std::vector<double>> resutls_CarB_efficiency(CarA_accels.size(), std::vector<double>(CarB_accels.size(), 0.0));
            // std::vector<std::vector<double>> resutls_CarA_comfort(CarA_accels.size(), std::vector<double>(CarB_accels.size(), 0.0));
            // std::vector<std::vector<double>> resutls_CarB_comfort(CarA_accels.size(), std::vector<double>(CarB_accels.size(), 0.0));
            // std::vector<std::vector<double>> resutls_norm_CarA_eff(CarA_accels.size(), std::vector<double>(CarB_accels.size(), 0.0));
            // std::vector<std::vector<double>> resutls_norm_CarB_eff(CarA_accels.size(), std::vector<double>(CarB_accels.size(), 0.0));
            // // std::cout << "CarA加速度选项: ";
            // // for (auto accel : CarA_accels) std::cout << accel << " ";
            // // std::cout << "\nCarB加速度选项: ";
            // // for (auto accel : CarB_accels) std::cout << accel << " ";
            // // std::cout << std::endl;
            // /* 计算所有策略组合的收益 */
            // std::cout << "\n┌────────────┬────────────┬────────────┬────────────┬──────────┬────────────┬────────────┬────────────┬────────────┬──────────┬──────────┬────────────┐\n";
            // std::cout << "│ CarA Accel │ CarA Speed │ CarB Accel │ CarB Speed │  Safety  │  CarA Com  │  CarB Com  │  CarA Eff  │  CarB Eff  │  CarA U  │  CarB U  │ Total Util │\n";
            // std::cout << "├────────────┼────────────┼────────────┼────────────┼──────────┼────────────┼────────────┼────────────┼────────────┼──────────┼──────────┼────────────┤\n";
            // for (size_t i = 0; i < CarA_accels.size(); ++i)
            // {
            //     for (size_t j = 0; j < CarB_accels.size(); ++j)
            //     {
            //         VehicleData temp_CarA = CarA;
            //         VehicleData temp_CarB = CarB;
            //         temp_CarA.accel = CarA_accels[i];
            //         temp_CarB.accel = CarB_accels[j];
            //         double CarA_safety = calculatesafetyutility_A(CarA, CarB, CarA_accels[i], CarB_accels[j]);
            //         double CarB_safety = calculatesafetyutility_B(CarA, CarB, CarA_accels[i], CarB_accels[j]);
            //         double CarA_efficiency = calculateEfficiencyUtility_A(CarA, CarA_accels[i]);
            //         double CarB_efficiency = calculateEfficiencyUtility_B(CarB, CarB_accels[j]);
            //         double CarA_comfort = calculateComfortUtility(CarA.accel, temp_CarA.accel);
            //         double CarB_comfort = calculateComfortUtility(CarB.accel, temp_CarB.accel);
            //         // double norm_CarA_eff = (CarA_efficiency + 1) / 2;
            //         // double norm_CarB_eff = (CarB_efficiency + 1) / 2;
            //         double CarA_utility = 20 * CarA_safety + 0.05 * CarA_efficiency + 10 * CarA_comfort;
            //         double CarB_utility = 20 * CarB_safety + 0.05 * CarB_efficiency + 10 * CarB_comfort;
            //         double total_utility = (CarA_utility + CarB_utility) / 2;
            //         utilities[i][j] = total_utility;
            //         CarA_utilities[i][j] = CarA_utility;
            //         CarB_utilities[i][j] = CarB_utility;
            //         resutls_safety[i][j] = 20*CarA_safety;
            //         resutls_CarA_efficiency[i][j] = 0.05*CarA_efficiency;
            //         resutls_CarB_efficiency[i][j] = 0.05*CarB_efficiency;
            //         resutls_safety[i][j] = 20*CarA_safety;
            //         resutls_CarA_comfort[i][j] = 100*CarA_comfort;
            //         resutls_CarB_comfort[i][j] = 100*CarB_comfort;
            //         resutls_norm_CarA_eff[i][j] = (resutls_CarA_efficiency[i][j] + 1) / 2;
            //         resutls_norm_CarB_eff[i][j] = (resutls_CarB_efficiency[i][j] + 1) / 2;
            //         std::cout << "| " << std::setw(11) << std::fixed << std::setprecision(4) << CarA_accels[i] << "|"
            //                   << std::setw(12) << std::fixed << std::setprecision(4) << CarA.speed << "|"
            //                   << std::setw(12) << std::fixed << std::setprecision(4) << CarB_accels[j] << "|"
            //                   << std::setw(12) << std::fixed << std::setprecision(4) << CarB.speed << "|"
            //                   << std::setw(10) << std::fixed << std::setprecision(4) << resutls_safety[i][j] << "|"
            //                   << std::setw(12) << std::fixed << std::setprecision(4) << resutls_CarA_comfort[i][j] << "|"
            //                   << std::setw(12) << std::fixed << std::setprecision(4) << resutls_CarB_comfort[i][j] << "|"
            //                   << std::setw(12) << std::fixed << std::setprecision(4) << resutls_CarA_efficiency[i][j] << "|"
            //                   << std::setw(12) << std::fixed << std::setprecision(4) << resutls_CarB_efficiency[i][j] << "|"
            //                   << std::setw(10) << std::fixed << std::setprecision(4) << CarA_utilities[i][j] << "|"
            //                   << std::setw(10) << std::fixed << std::setprecision(4) << CarB_utilities[i][j] << "|"
            //                   << std::setw(12) << std::fixed << std::setprecision(4) << utilities[i][j] << "|\n";
            //     }
            // }
            // std::cout << "└────────────┴────────────┴────────────┴────────────┴──────────┴────────────┴────────────┴────────────┴────────────┴──────────┴──────────┴────────────┘\n";
            // /*纳什均衡*/
            // double best_CarA_accel = 0.0;
            // double best_CarB_accel = 0.0;
            // double max_utility = -std::numeric_limits<double>::max();
            // double carA_safety = 0.0;
            // double carB_safety = 0.0;
            // double CarA_eff = 0.0;
            // double CarB_eff = 0.0;
            // double CarA_com = 0.0;
            // double CarB_com = 0.0;
            // double CarA_U = 0.0;
            // double CarB_U = 0.0;
            // for (size_t i = 0; i < CarA_accels.size(); ++i)
            // {
            //     for (size_t j = 0; j < CarB_accels.size(); ++j)
            //     {
            //         bool is_nash = true;
            //         for (size_t k = 0; k < CarA_accels.size(); ++k)
            //         {
            //             if (utilities[k][j] > utilities[i][j])
            //             {
            //                 is_nash = false;
            //                 break;
            //             }
            //         }
            //         if (is_nash)
            //         {
            //             for (size_t l = 0; l < CarB_accels.size(); ++l)
            //             {
            //                 if (utilities[i][l] > utilities[i][j])
            //                 {
            //                     is_nash = false;
            //                     break;
            //                 }
            //             }
            //         }
            //         /*如果是纳什均衡且收益更高*/
            //         if (is_nash && utilities[i][j] > max_utility)
            //         {
            //             max_utility = utilities[i][j];
            //             carA_safety = resutls_safety[i][j];
            //             carB_safety = resutls_safety[i][j];
            //             CarA_eff = resutls_CarA_efficiency[i][j];
            //             CarB_eff = resutls_CarB_efficiency[i][j];
            //             CarA_com = resutls_CarA_comfort[i][j];
            //             CarB_com = resutls_CarB_comfort[i][j];
            //             CarA_U = CarA_utilities[i][j];
            //             CarB_U = CarB_utilities[i][j];
            //             best_CarA_accel = CarA_accels[i];
            //             best_CarB_accel = CarB_accels[j];
            //         }
            //     }
            // }
            // // narrow_output_data_.max_utility = max_utility;
            // narrow_output_data_.carA_safety = carA_safety;
            // narrow_output_data_.carB_safety = carB_safety;
            // narrow_output_data_.CarA_eff = CarA_eff;
            // narrow_output_data_.CarB_eff = CarB_eff;
            // narrow_output_data_.CarA_com = CarA_com;
            // narrow_output_data_.CarB_com = CarB_com;
            // narrow_output_data_.CarA_U = CarA_U;
            // narrow_output_data_.CarB_U = CarB_U;
            // narrow_output_data_.best_CarA_accel = best_CarA_accel;
            // narrow_output_data_.best_CarB_accel = best_CarB_accel;
            // std::cout << "\n最佳策略组合:\n";
            // std::cout << "CarA加速度:" << best_CarA_accel << "\t CarB加速度:" << best_CarB_accel
            //           << "\t最大效益值:" << max_utility << "\n";
            // return std::make_pair(best_CarA_accel, best_CarB_accel);


            auto car1_accels = getPossibleAccelerations(CarA.type);
            auto car2_accels = getPossibleAccelerations(CarB.type);
            double best_utility = -1e9; 
            double best_accel1 = 0.0;
            double best_accel2 = 0.0;
            double car1_load_util = 0.0;
            double car2_load_util = 0.0;
            ROS_INFO("=== State ===");
            ROS_INFO("CarA pos:[%6.2f, %6.2f] vel:%6.4f conflict:%6.2f", CarA.position_x, CarA.position_y, CarA.speed, conflict_pos1);
            ROS_INFO("CarB pos:[%6.2f, %6.2f] vel:%6.4f conflict:%6.2f", CarB.position_x, CarB.position_y, CarB.speed, conflict_pos2);
            ROS_INFO("=== Nash ===");
            // ROS_INFO("type1: %s, type2: %s", CarA.id.c_str(), CarB.id.c_str());
            // ROS_INFO("car1accel: [%.3f, %.3f, %.3f]", car1_accels[0], car1_accels[1], car1_accels[2]);
            // ROS_INFO("car2accel: [%.3f, %.3f, %.3f]", car2_accels[0], car2_accels[1], car2_accels[2]);
            // ROS_INFO("car1accel: [%.3f, %.3f]", car1_accels[0], car1_accels[1]);
            // ROS_INFO("car2accel: [%.3f, %.3f]", car2_accels[0], car2_accels[1]);
            ROS_INFO("------------------------------------------------------------");
            ROS_INFO("accel1 | accel2 | speed1 | speed2 |   ttc1  |  ttc2   | safety1 | safety2 | effic1 | effic2 | comfor1 | comfor2 | total_utility");
            ROS_INFO("------------------------------------------------------------");

            int combination_count = 0;
            for (double accel1 : car1_accels) 
            {
                for (double accel2 : car2_accels) 
                {
                    // if (CarA.load && (accel1 > 0))
                    // {
                    //     car1_load_util = 15;
                    // }
                    // if (CarB.load && (accel2 > 0))
                    // {
                    //     car2_load_util = 15;
                    // }
                    double car1_distance =std::abs(CarA.position_x - conflict_pos1);
                    double car2_distance =std::abs(CarB.position_x - conflict_pos2);

                    double car1_ttc = calculateTimeToConflict(CarA,accel1,car1_distance);
                    double car2_ttc = calculateTimeToConflict(CarB,accel2,car2_distance);
                    
                    double safety_util1 = calculateSafetyUtility(CarA, CarB, accel1, accel2, car1_distance, car2_distance, car1_ttc, car2_ttc);
                    double safety_util2 = calculateSafetyUtility(CarB, CarA, accel2, accel1, car2_distance, car1_distance, car2_ttc, car1_ttc);

                    // double efficiency_util1 = calculateEfficiencyUtility(CarA, accel1);
                    // double efficiency_util2 = calculateEfficiencyUtility(CarB, accel2);
                    double efficiency_util1 = calculateEfficiencyUtility(CarA, CarB, accel1, car1_distance, car2_distance, car1_ttc, car2_ttc);
                    double efficiency_util2 = calculateEfficiencyUtility(CarB, CarA, accel2, car2_distance, car1_distance, car2_ttc, car1_ttc);

                    double comfort_util1 = calculateComfortUtility(CarA.accel, accel1);
                    double comfort_util2 = calculateComfortUtility(CarB.accel, accel2);

                    double total_utility1 = 0.6 * safety_util1 + 0.3 * efficiency_util1 + 0.1 * comfort_util1 + car1_load_util ;
                    double total_utility2 = 0.6 * safety_util2 + 0.3 * efficiency_util2 + 0.1 * comfort_util2 + car2_load_util ;
                    double total_utility = total_utility1 + total_utility2;

                    ROS_INFO("%6.3f | %6.3f | %6.3f | %6.3f | %7.3f | %7.3f | %7.3f | %7.3f | %6.3f | %6.3f | %7.3f | %7.3f | %12.3f",
                            accel1, accel2, CarA.speed, CarB.speed, car1_ttc, car2_ttc, safety_util1, safety_util2, 
                            efficiency_util1, efficiency_util2, comfort_util1, comfort_util2, total_utility);
                    if (total_utility > best_utility) 
                    {
                        best_utility = total_utility;
                        best_accel1 = accel1;
                        best_accel2 = accel2;
                        // ROS_INFO(">>> update: accel1=%.1f, accel2=%.1f, utility=%.2f",best_accel1, best_accel2, best_utility);
                    }
                    combination_count++;
                }
            }

            ROS_INFO("------------------------------------------------------------");
            ROS_INFO(" %d accel", combination_count);
            ROS_INFO("=== result ===");
            ROS_INFO("best_accel1: %.3f", best_accel1);
            ROS_INFO("best_accel2: %.3f", best_accel2);
            ROS_INFO("best_utility: %.3f", best_utility);
            ROS_INFO("============================================================");

            return {best_accel1, best_accel2};
        }

        /*执行博弈决策*/
        void Narrow_road_decision::makeGameDecision(VehicleData &CarA, VehicleData &CarB, double conflict_pos1, double conflict_pos2, bool CarA_in_narrow_first, bool CarB_in_narrow_first)
        {
            // auto [CarA_in_narrow, CarB_in_narrow, conflict_pos1, conflict_pos2,CarA_in_narrow_first,CarB_in_narrow_first] = identifyConflictPosition(CarA, CarB);
            auto [CarA_accel, CarB_accel] = findNashEquilibrium(CarA, CarB, conflict_pos1, conflict_pos2);
            CarA.accel = CarA_accel;
            CarB.accel = CarB_accel;
            if(CarA_in_narrow_first)
            {
                CarA_accel = 0.08;
                // accel2 = 0.00;
            }
            if(CarB_in_narrow_first)
            {
                // accel1 = 0.00;
                CarB_accel = 0.08;
            }
            if(conflict_pos1 == 0 or conflict_pos2 == 0)
            {  
                CarA_accel = 0.05;
                CarB_accel = 0.05;
            }
            narrow_output_data_.CarA_accel = CarA_accel;
            narrow_output_data_.CarB_accel = CarB_accel;
            narrow_output_data_.CarA_speed = CarA.speed + CarA_accel * 0.1;
            LOG(info) << " 博弈决策的速度" << narrow_output_data_.CarA_speed << "\n";
            state_output_data_.current_plan_command = PlanCommand::TEMP_SPEED_LIMIT;
            Cdecision_GCI::GetInstance()->PublishDecision2PlanCommandTriggerMsg(ShareData::GetInstance()->PackDecision2PlanCommandTriggerMsg());
        }

        /*基于冲突表的协作算法（论文对比算法）*/
        void Narrow_road_decision::makeConflictTableDecision(VehicleData &CarA, VehicleData &CarB) const
        {
            if (CarA.distance < CarB.distance)
            {
                CarB.accel = -1.0;
                CarA.accel = 0.0;
            }
            else
            {
                CarA.accel = -1.0;
                CarB.accel = 0.0;
            }
        }

        /* 计算冲突时间(TTC)*/
        double Narrow_road_decision::calculateTTC(const VehicleData &CarA, const VehicleData &CarB) const
        {
            double relative_speed = std::abs(CarA.speed - CarB.speed);
            if (relative_speed < 1e-5)
                return 1000.0;
            return std::abs(CarA.distance - CarB.distance) / relative_speed;
        }

        /*计算两车是否进入冲突区域*/
        // double Narrow_road_decision::calculateconflictarea(const VehicleData &CarA)
        // {
        //     Paras para = ShareData::GetParaInputData();
        //     if (std::abs(CarA.position_y - para.narrow_road.over_narrow_point_y) > std::abs(CarA.position_y - para.narrow_road.start_narrow_point_y))
        //     {
        //         if ((para.narrow_road.start_conflict_point_y < CarA.position_y) && (CarA.position_y < para.narrow_road.start_narrow_point_y))
        //         {
        //             is_conflictarea = true;
        //         }
        //     }
        //     else
        //     {
        //         if ((para.narrow_road.over_conflict_point_x < CarA.position_x) && (CarA.position_x < para.narrow_road.over_narrow_point_x))
        //         {
        //             is_conflictarea = true;
        //         }
        //     }
        //     return is_conflictarea;
        // }

        double Narrow_road_decision::calculateconflictarea(const VehicleData &CarA)
        {
            Paras para = ShareData::GetParaInputData();
            if ((para.narrow_road.start_conflict_point_x < CarA.position_x) && (CarA.position_x < para.narrow_road.over_conflict_point_x))
            {
                if ((para.narrow_road.start_conflict_point_y < CarA.position_y) && (CarA.position_y < para.narrow_road.over_conflict_point_y))
                {
                    is_conflictarea = true;
                }
            }
        }

        /*计算两车考虑加速度后的冲突时间(TTC)*/
        double Narrow_road_decision::calculateTTCWithAccel(const VehicleData &CarA, const VehicleData &CarB,double CarA_accels,double CarB_accels) const
        {
            Paras para = ShareData::GetParaInputData();
            double a_rel = CarA.accel - CarB.accel;
            double v_rel = (CarA.speed + CarB.speed);
            // if ((CarA.position_y < para.narrow_road.start_narrow_point_y) && (CarB.position_y < para.narrow_road.start_narrow_point_y))
            // {

            // }
            // std::cout << "\nv_rel\n"<<v_rel;
            // std::cout << "\n CarA.speed\n"<<CarA.speed;
            // std::cout << "\n CarA.speed\n"<<CarA.speed;
            double AL_i = 0;
            double BL_i = 0;

            if (std::abs(CarA.position_y - para.narrow_road.over_narrow_point_y) > std::abs(CarA.position_y - para.narrow_road.start_narrow_point_y))
            {
                AL_i = std::abs(para.narrow_road.start_narrow_point_y - CarA.position_y);
            }
            else
            {
                AL_i = std::abs(CarA.position_y - para.narrow_road.over_narrow_point_y);
            }

            if (std::abs(CarB.position_y - para.narrow_road.over_narrow_point_y) > std::abs(CarB.position_y - para.narrow_road.start_narrow_point_y))
            {
                BL_i = std::abs(para.narrow_road.start_narrow_point_y - CarB.position_y);
            }
            else
            {
                BL_i = std::abs(CarB.position_y - para.narrow_road.over_narrow_point_y);
            }
            double At_i = sqrt(std::abs(pow(CarB.speed / CarA_accels, 2) + 2 * AL_i / CarA_accels)) - CarA.speed / CarA_accels;
            double Bt_i = sqrt(std::abs(pow(CarB.speed / CarB_accels, 2) + 2 * BL_i / CarB_accels)) - CarB.speed / CarB_accels;

            double distance_rel = std::abs(CarA.position_y - CarB.position_y - CarA.length / 2 - CarB.length / 2);
            double speed_rel = std::abs(CarA.speed + CarB.speed);
            // double ttc = distance_rel / speed_rel;
            double ttc = std::abs(At_i- Bt_i);
            return ttc;
            // double Adistance = 0;
            // double Bdistance = 0;
            // if (std::abs(CarA.position_x-para.narrow_road.over_narrow_point_x) > std::abs(CarA.position_x-para.narrow_road.start_narrow_point_x)){
            //     Adistance = std::sqrt(pow(CarA.position_x-para.narrow_road.over_narrow_point_x, 2)
            //     + pow(CarA.position_y-para.narrow_road.over_narrow_point_y, 2));
            //     Bdistance = std::sqrt(pow(CarB.position_x-para.narrow_road.start_narrow_point_x, 2)
            //     + pow(CarB.position_y- para.narrow_road.start_narrow_point_y, 2));
            // }
            // else {
            //     Adistance = std::sqrt(pow(CarA.position_x-para.narrow_road.start_narrow_point_x, 2)
            //     + pow(CarA.position_y- para.narrow_road.start_narrow_point_y, 2));
            //     Bdistance = std::sqrt(pow(CarB.position_x-para.narrow_road.over_narrow_point_x, 2)
            //     + pow(CarB.position_y-para.narrow_road.over_narrow_point_y,2));
            // }
            // double d_rel = std::abs(Adistance - Bdistance);
            //     if (std::abs(d_rel) < 1e-5){
            //         return 0.0;
            //         }
            //     if (std::abs(a_rel) < 1e-5){
            //         if (std::abs(v_rel) < 1e-5) return INFINITY;
            //         return std::abs(Adistance / CarA.speed - Bdistance / CarB.speed);
            //     } else {
            //         // double Adiscriminant = CarA.speed * CarA.speed + 2 * CarA.accel * Adistance;
            //         // double Bdiscriminant = CarB.speed * CarB.speed + 2 * CarB.accel * Bdistance;
            //         double Adiscriminant = CarA.speed * CarA.speed - 2 * CarA.accel * CarA.accel;
            //         double Bdiscriminant = CarB.speed * CarB.speed - 2 * CarB.accel * CarB.accel;
            //         if (Adiscriminant < 0 && Bdiscriminant < 0) return INFINITY;
            //         double A_t1 = (-CarA.speed + std::sqrt(Adiscriminant)) / CarA.accel;
            //         double A_t2 = (-CarA.speed - std::sqrt(Adiscriminant)) / CarA.accel;
            //         double B_t1 = (-CarB.speed + std::sqrt(Bdiscriminant)) / CarB.accel;
            //         double B_t2 = (-CarB.speed - std::sqrt(Bdiscriminant)) / CarB.accel;
            //         if (A_t1> 0 && A_t2 > 0 && B_t1 > 0 && B_t2>0)
            //         return std::abs(std::min(A_t1, A_t2) - std::min(B_t1, B_t2));
            //         else if (A_t1 > 0 && B_t1 > 0) return std::abs(A_t1 - B_t1);
            //         else if (A_t2 > 0 && B_t1 > 0) return std::abs(A_t2 - B_t1);
            //         else if (A_t1 > 0 && B_t2 > 0) return std::abs(A_t1 - B_t2);
            //         else if (A_t2 > 0 && B_t2 > 0) return std::abs(A_t2 - B_t2);
            //         else return INFINITY;
            //     }
        }

        bool Narrow_road_decision::isInNarrowRoad(double x, double y) const
        {
            Paras para = ShareData::GetParaInputData();
            return (y >= para.narrow_road.start_narrow_point_y && y <= para.narrow_road.over_narrow_point_y);
        }

        ConflictInfo Narrow_road_decision::identifyConflictPosition(const VehicleData &CarA, const VehicleData &CarB)
        {
            Paras para = ShareData::GetParaInputData();
            double conflict_pos1,conflict_pos2 = 0.0;
            bool CarA_in_narrow = isInNarrowRoad(CarA.position_x, CarA.position_y);
            bool CarB_in_narrow = isInNarrowRoad(CarB.position_x, CarB.position_y);
            bool CarA_in_narrow_first = false;
            bool CarB_in_narrow_first = false;
            
            if (CarA_in_narrow && (!CarB_in_narrow) && (CarA.position_y < CarB.position_y))
            {
                CarA_in_narrow_first = true;
            }
            else
            {
                CarA_in_narrow_first = false;
            }

            if (CarB_in_narrow && (!CarA_in_narrow) && (CarA.position_y < CarB.position_y))
            {
                CarB_in_narrow_first = true;
            }
            else
            {
                CarB_in_narrow_first = false;
            }

            
            if(CarA_in_narrow && CarB_in_narrow)
            {
                if(CarA.position_y <= CarB.position_y)
                {
                    conflict_pos1 = 0.5*(CarA.position_y + CarB.position_y);
                    conflict_pos2 = 0.5*(CarA.position_y + CarB.position_y);
                }else
                {
                    conflict_pos1 = 0;
                    conflict_pos2 = 0;
                }
            }
            else
            {
                if(CarA.position_y < para.narrow_road.start_narrow_point_y)
                {
                    conflict_pos1 = para.narrow_road.start_narrow_point_y;
                }
                else if (CarA.position_y < para.narrow_road.over_narrow_point_y)
                {
                    conflict_pos1 = para.narrow_road.over_narrow_point_y;
                }
                else
                {
                    conflict_pos1 = 0;
                }
            
                if(CarB.position_y < para.narrow_road.start_narrow_point_y)
                {
                    conflict_pos2 = 0;
                }
                else if (CarB.position_y < para.narrow_road.over_narrow_point_y)
                {
                    conflict_pos2 = para.narrow_road.start_narrow_point_y;
                }
                else
                {
                    conflict_pos2 = para.narrow_road.over_narrow_point_y;
                }
            }

            return ConflictInfo{CarA_in_narrow, CarB_in_narrow, conflict_pos1, conflict_pos2,CarA_in_narrow_first,CarB_in_narrow_first};
        }

        /*检查约束条件*/
        bool Narrow_road_decision::check_constraints(const VehicleData &CarA, const VehicleData &CarB) const
        {
            if (CarA.speed < 0 || CarA.speed > v_max ||
                CarB.speed < 0 || CarB.speed > v_max)
            {
                return false;
            }
            if (CarA.accel < a_min || CarA.accel > a_max ||
                CarB.accel < a_min || CarB.accel > a_max)
            {
                return false;
            }
            return true;
        }

        /*检查是否存在冲突风险*/
        bool Narrow_road_decision::needGame(const VehicleData &CarA, const VehicleData &CarB)
        {
            Paras para = ShareData::GetParaInputData();
            // if ((calculateTTCWithAccel(CarA, CarB) < para.narrow_road.t_th) || (calculateTTCWithAccel(CarA, CarB) == para.narrow_road.t_th))
            // {
            //     is_start_game = true;
            // }
            // else
            // {
            //     is_start_game = false;
            // }

            is_start_game = false;
            return is_start_game;
        }

        /* 模拟车辆通过交叉口*/
        double Narrow_road_decision::simulate_two(VehicleData &CarA, VehicleData &CarB, bool useGameTheory)
        {
            Paras para = ShareData::GetParaInputData();
            m_acc_limit = para.controller.StartAcc;
            double CarA_prev_accel = CarA.accel;
            double CarB_prev_accel = CarB.accel;
            auto [CarA_in_narrow, CarB_in_narrow, conflict_pos1, conflict_pos2,CarA_in_narrow_first,CarB_in_narrow_first] = identifyConflictPosition(CarA, CarB);
            // ROS_INFO("Vehicles %s and %s are in conflict situation!", CarA.id.c_str(), CarB.id.c_str());
            // ROS_INFO("CarA conflict_pos= %f and CarB conflict_pos= %f", conflict_pos1, conflict_pos2);
            is_conflictarea = calculateconflictarea(CarA);
            narrow_output_data_.is_conflict = is_conflictarea;
            // LOG(info) <<"is_conflictarea=" << is_conflictarea << "\n";
            // LOG(info) <<"CarB.is_conflict=" << CarB.is_conflict << "\n";
            // LOG(info) <<"is_start_game=" << is_start_game << "\n";
            if (is_conflictarea  && CarB.is_conflict ){
                std::cout <<"进入冲突区域!!!!!!!!!" << std::endl;
                is_start_game = needGame(CarA, CarB);
                narrow_output_data_.is_start_game= is_start_game;
                while (is_start_game){
                    std::cout <<"冲突!!!!!!!!!" << std::endl;
                    time_points.push_back(time);
                    CarA_Accel.push_back(CarA.accel);
                    CarB_Accel.push_back(CarB.accel);
                    if (fmod(time, 0.5) < 1e-5){
                        if (useGameTheory){
                            makeGameDecision(CarA, CarB, conflict_pos1, conflict_pos2,CarA_in_narrow_first,CarB_in_narrow_first);
                        }else {
                            makeConflictTableDecision(CarA, CarB);
                        }
                    }
                    CarA_prev_accel = CarA.accel;
                    CarB_prev_accel = CarB.accel;
                    if ( is_start_game != 0){
                        break;
                    }
                }
            }

            // std::cout << "冲突!!!!!!!!!" << std::endl;
            // time_points.push_back(time);
            // CarA_Accel.push_back(CarA.accel);
            // CarB_Accel.push_back(CarB.accel);
            // if (fmod(time, 0.5) < 1e-5)
            // {
            //     if (useGameTheory)
            //     {
            //         makeGameDecision(CarA, CarB, conflict_pos1, conflict_pos2,CarA_in_narrow_first,CarB_in_narrow_first);
            //     }
            //     else
            //     {
            //         makeConflictTableDecision(CarA, CarB);
            //     }
            // }
            // CarA_prev_accel = CarA.accel;
            // CarB_prev_accel = CarB.accel;
        }

        double Narrow_road_decision::simulate_three(VehicleData &CarA, VehicleData &CarB, VehicleData &CarC, bool useGameTheory)
        {
            Paras para = ShareData::GetParaInputData();
            
            m_acc_limit = para.controller.StartAcc;
            double CarA_prev_accel = CarA.accel;
            double CarB_prev_accel = CarB.accel;
            double CarC_prev_accel = CarC.accel;

            is_start_game = needGame(CarA, CarB);
            is_conflictarea = calculateconflictarea(CarA);
            narrow_output_data_.is_start_game = is_start_game;
            narrow_output_data_.is_conflict = is_conflictarea;
            if (is_conflictarea && CarB.is_conflict)
            {
                auto [CarA_in_narrow, CarB_in_narrow, conflict_pos1, conflict_pos2,CarA_in_narrow_first,CarB_in_narrow_first] = identifyConflictPosition(CarA, CarB);
                if (CarC.is_conflict)
                {
                    // narrow_output_data_.CarC_speed = 0;
                    std::cout << "C车暂停!!!!!!!!!" << std::endl;
                }
                std::cout << "两车进入冲突区域!!!!!!!!!" << std::endl;
                while (is_start_game)
                {
                    std::cout << "开始博弈!!!!!!!!!" << std::endl;
                    time_points.push_back(time);
                    CarA_Accel.push_back(CarA.accel);
                    CarB_Accel.push_back(CarB.accel);
                    if (fmod(time, 0.5) < 1e-5)
                    {
                        if (useGameTheory)
                        {
                            makeGameDecision(CarA, CarB, conflict_pos1, conflict_pos2,CarA_in_narrow_first,CarB_in_narrow_first);
                        }
                        else
                        {
                            makeConflictTableDecision(CarA, CarB);
                        }
                    }
                    CarA_prev_accel = CarA.accel;
                    CarB_prev_accel = CarB.accel;
                    if (is_start_game != 0)
                    {
                        break;
                    }
                }
            }

            if (is_conflictarea && CarC.is_conflict)
            {
                auto [CarA_in_narrow, CarB_in_narrow, conflict_pos1, conflict_pos2,CarA_in_narrow_first,CarB_in_narrow_first] = identifyConflictPosition(CarA, CarC);
                if (CarB.is_conflict)
                {
                    // narrow_output_data_.CarB_speed = 0;
                    std::cout << "B车暂停!!!!!!!!!" << std::endl;
                }
                std::cout << "进入冲突区域!!!!!!!!!" << std::endl;
                while (is_start_game)
                {
                    std::cout << "冲突!!!!!!!!!" << std::endl;
                    time_points.push_back(time);
                    CarA_Accel.push_back(CarA.accel);
                    CarC_Accel.push_back(CarC.accel);
                    if (fmod(time, 0.5) < 1e-5)
                    {
                        if (useGameTheory)
                        {
                            makeGameDecision(CarA, CarC, conflict_pos1, conflict_pos2,CarA_in_narrow_first,CarB_in_narrow_first);
                        }
                        else
                        {
                            makeConflictTableDecision(CarA, CarC);
                        }
                    }
                    CarA_prev_accel = CarA.accel;
                    CarC_prev_accel = CarC.accel;
                    if (is_start_game != 0)
                    {
                        break;
                    }
                }
            }

            return time;
        }

    }
}
