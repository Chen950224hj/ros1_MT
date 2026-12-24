#ifndef NARROW_ROAD_DECISION_H
#define NARROW_ROAD_DECISION_H
#include "../share_data/common_interface_data.h"
#include <mutex>
#include <thread>
#include <atomic>
#include <memory>
#include <mutex>
#include "../util/fifo.h"
#include "../fsm/fsmtype.h"

namespace zpollo
{
    namespace decider
    {

        struct ConflictInfo {
            bool CarA_in_narrow;
            bool CarB_in_narrow;
            double conflict_pos1;
            double conflict_pos2;
            bool CarA_in_narrow_first;
            bool CarB_in_narrow_first;
        };

        class Narrow_road_decision
        {


        public:
            static Narrow_road_decision *m_pInstance;
            static Narrow_road_decision *GetInstance();

            std::string CarA_id, CarB_id;
            double initialCarADistance, initialCarBDistance;
            double CarA_position_x, CarA_position_y, CarA_position_z, 
            CarB_position_x, CarB_position_y, CarB_position_z;
            double initialCarASpeed, initialCarBSpeed;
            double initialCarA_ACC_x, initialCarA_ACC_y, initialCarA_ACC_z, 
            initialCarB_ACC_x, initialCarB_ACC_y, initialCarB_ACC_z;
            double CarA_length, CarA_width, CarB_length, CarB_width;
            
            const double v_max = 15.0;
            double m_acc_limit = 0.0;
            const double dt = 0.1;
            double time = 0.0;
            std::vector<double> CarA_Accel;
            std::vector<double> CarB_Accel;
            std::vector<double> CarC_Accel;
            std::vector<double> time_points;
            
            bool is_conflictarea = false;
            bool is_start_game = false;
            const double a_min = -2.0, a_max = 2.0;
            

            class Vehicle {
                public:
                std::string id;
                double distance;
                double x, y, z;
                double speed;
                double accel;
                DriverType type;
                double length;
                double width;

                Vehicle(std::string id, double d, double dx, double dy, double dz, double v, double a, DriverType t, double l, double w)
                    : id(id), distance(d), x(dx), y(dy), z(dz), speed(v), accel(a), type(t), length(l), width(w) {}

                void update(double dt){
                    speed += accel * dt;
                    if(speed < 0) speed = 0;
                    distance -= speed * dt;
                    if(distance < 0) distance = 0;
                }
            };

            struct VehicleData {
                std::string id;
                double distance;
                float64 position_x = 0;
                float64 position_y = 0;
                float64 position_z = 0;
                bool is_conflict = false;
                bool is_start_game = false;
                float64 speed = 0;
                float64 accel = 0;
                DriverType type;
                double length;
                double width;
            };

            


            class IntersectionGameModel{

                private: 

                    const double t_th = 10.0;
                    const double a_max = 2.0;
                    const double a_min = -2.0;
                    const double alpha = 0.5;
                    const double beta = 0.3;
                    const double gamma = 0.2;
                    std::pair<float64,float64> start_narrow_point;
                    std::pair<float64,float64> over_narrow_point;
                    std::vector<double> time_points;
                    std::vector<float64> CarA_Accel;
                    std::vector<float64> CarB_Accel;
            
                public:

                    struct UtilityResult 
                    {
                        double total_utility;
                        double CarA_utility;
                        double CarB_utility;
                        double safety;
                        double CarA_efficiency;
                        double CarB_efficiency;
                        double CarA_comfort;
                        double CarB_comfort;
                    };
            };

            std::string driverTypeToString(DriverType type) const {
                switch (type){
                    case DriverType::CONSERVATIVE: return "保守型";
                    case DriverType::NORMAL: return "普通型";
                    case DriverType::AGGRESSIVE: return "冲动型";
                }
            }


            void Action();

            static Paras GetParaInputData();

            double simulate_two(VehicleData& CarA, VehicleData& CarB, bool useGameTheory = true);
            double simulate_three(VehicleData& CarA, VehicleData& CarB, VehicleData& CarC, bool useGameTheory = true);
            double calculatesafetyutility_A(const VehicleData& CarA, const VehicleData& CarB, double CarA_accels,double CarB_accels)const;
            double calculatesafetyutility_B(const VehicleData& CarA, const VehicleData& CarB, double CarA_accels,double CarB_accels)const;
            double calculateEfficiencyUtility_A(const VehicleData& vehicle ,double CarA_accels)const;
            double calculateEfficiencyUtility_B(const VehicleData& vehicle ,double CarB_accels)const;
            double calculateSafetyUtility(const VehicleData& car, const VehicleData& other_car, double car_accel, double other_car_accel, double car_L, double other_car_L, double car_T, double other_car_T) const;
            double calculateEfficiencyUtility(const VehicleData &car, const VehicleData& other_car, double accel, double car_L, double other_car_L, double car_T, double other_car_T) const;
            double calculateComfortUtility(double prev_accel, double curr_accel)const;
            void makeGameDecision( VehicleData& CarA, VehicleData& CarB,double conflict_pos1, double conflict_pos2, bool CarA_in_narrow_first, bool CarB_in_narrow_first);
            double calculateTimeToConflict(const VehicleData& car, double car_accel, double distance) const ;
            ConflictInfo identifyConflictPosition(const VehicleData& car1, const VehicleData& car2);
            void makeConflictTableDecision(VehicleData& CarA, VehicleData& CarB)const;
            double calculateTTC(const VehicleData& CarA, const VehicleData& CarB)const;
            double calculateTTCWithAccel(const VehicleData& CarA, const VehicleData& CarB,double CarA_accels,double CarB_accels)const;
            double calculateconflictarea(const VehicleData& CarA);
            bool check_constraints(const VehicleData& CarA, const VehicleData& CarB)const ;
            bool needGame(const VehicleData& CarA, const VehicleData& CarB);
            std::pair<double, double> findNashEquilibrium(const VehicleData& CarA, const VehicleData& CarB,double conflict_pos1, double conflict_pos2) ;
            std::vector<double> getPossibleAccelerations(DriverType type) const;
            double getDriverTypeFactor(DriverType CarAType, DriverType carBType) const;
            // 检查是否在窄路段
            bool isInNarrowRoad(double x, double y) const;
        
        private:

            Narrow_road_decision() {}
            ~Narrow_road_decision();

            /*删除拷贝构造函数，禁止对象拷贝*/
            Narrow_road_decision(const Narrow_road_decision &rNarrow_road_decision) = delete;
            /*删除赋值运算符重载，禁止对象赋值*/
            Narrow_road_decision &operator=(const Narrow_road_decision &rNarrow_road_decision) = delete;

            StateInputData state_input_data_;
            StateOutputData state_output_data_;
            NarrowInputData narrow_input_data_;
            NarrowOutputData narrow_output_data_;

            static Paras Kparas;
        };

    }
}

#endif // SHAREDATA_H
