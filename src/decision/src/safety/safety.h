#ifndef SAFETY_PROTECTION_H
#define SAFETY_PROTECTION_H
#include <mutex>
#include <string>
#include <ros/ros.h>
#include <unordered_map>
#include <vector>
#include <thread>
#include <atomic>
#include <std_srvs/Empty.h>
#include "../share_data/share_data.h"
#include "fault_upload_utils.h"
#include "region_check.h"
#include <decision/SingleFault.h>
#include <decision/BatchFault.h>

namespace zpollo
{
    namespace decider
    {
        struct FaultInfo {
            std::string faultCode;
            FaultLevel faultLevel;
            std::string faultName;
            std::string faultDesc;
            ros::Time faultTime;
            std::string moduleName;
        };
        
        struct ModuleFaults {
            std::string moduleName;
            std::vector<FaultInfo> faults;
        };


        class Safety
        {
        private:
            ros::NodeHandle nh_;
            ros::Publisher batch_pub_;
            ros::ServiceServer reload_srv_;
            std::vector<ModuleFaults> moduleFaultList;
            std::thread recycle_thread_;
            std::atomic<bool> thread_running_{false};
            std::mutex cache_mutex_;

            SafetyInputData safety_input_data_;
            SafetyOutputData safety_output_data_;

            // 内部常量
            static constexpr uint16 EXCEED_SPEED_THRESHOLD_CNT = 200;
            static constexpr float ROLL_ALARM_THRESHOLD = 10.0f;
            static constexpr uint16 DEFAULT_DEBOUNCE_TIMES = 5;
            static constexpr uint16 GRID_HEARTBEAT_MULTIPLE = 15;
            static constexpr float CPU_USAGE_HIGH_THRESHOLD = 95.0f;
            static constexpr float CPU_TEMP_HIGH_THRESHOLD = 85.0f;
            static constexpr float DISK_FREE_LOW_THRESHOLD = 10.0f;

            inline bool IsCarApplyParkBrake() const
            {
                return (1 == safety_input_data_.vehicle_base_info.park_status);
            }

            void memoryRecycleWorker();
            void publishBatch(const std::vector<ModuleFaults>& tempList);
            bool reloadConfigCb(std_srvs::Empty::Request& req, std_srvs::Empty::Response& res);

            // 数据流程
            void PrepareInputData();
            void InitOutputData();
            void PersistOutputData();
            // 主流程控制
            void CheckFaultState();
            void ShieldFaultInStartDelay(uint16& start_delay_count);

            void SetAccDecLimitInAutoMode();
            void DebounceVehicleStates();

            void CheckDecisionFaults();
            void CheckCansensorFaults();
            void CheckControlFaults();
            void CheckMqttFaults();
            void CheckPlanFaults();
            void CheckPerceptFaults();
            void CheckVehicleFaults();
            // void TriggerAckAndSetFault(AckType ack_type, uint8 ack_code, uint64 fault_code);
            void TriggerAckAndSetFault(AckType ack_type, uint8 ack_code);

            bool CheckContinuousExceedSpeedFault();



            // 通用心跳模板
            template<typename T>
            static bool CheckNodeAliveTemplate(T curr, T& last, uint32& cnt, uint32 thresh, const std::string& nodeName);

            // 节点在线检测接口
            bool IsGuiNodeOnline(const uint32 life_count);
            bool IsGridNodeOnline(const uint32 life_count);
            bool IsMqttNodeOnline(const uint32 life_count);
            bool IsAdcuNodeOnline(const uint32 life_count);
            bool IsCansensorNodeOnline(const uint32 life_count);
            bool IsCtrlCmdOnline(const uint32 life_count);
            bool IsCostmapNodeOnline(const uint32 life_count);
            bool IsBehaviorNodeOnline(const uint32 life_count);
            bool IsPerceptNodeOnline(const uint32 life_count);
            bool IsSafeNodeOnline(const uint32 life_count);
            bool IsGpsNodeOnline(const uint32 life_count);

            // GPS状态校验
            bool IsGpsInitSt();
            bool IsGpsCombineMode();
            bool IsGpsStableSolution();
            // 速度校验
            bool IsSpeedNormal(float64 gps_speed, float64 v_speed);
            // 加减速限值
            float32 GetDecLimit();
            float32 GetAccLimit();

            // 通用防抖模板
            template<typename T>
            T GeneralDebounce(T raw, T& stable, uint16& cnt, uint32 thresh, const std::string& tag);

            // 对外防抖接口
            uint16 DebounceProc1(uint16 rawData);
            uint16 DebounceProc2(uint16 rawData);
            uint16 DebounceProc3(uint16 rawData);

            // 路网/任务解析
            bool RoadSqeChk();
            int GetLane(const std::string &str);
            bool TaskStateChk();
            bool IsTrajEnd();
            bool IsVehMotionless() const;
            bool IsGpsInLoadArea();  /* 判断当前GPS位置是否在装载区内 */

            /* 故障检测函数 */
            int CheckWallSafety(const uint8 type, const float value);
            int CheckBrakeFaultType();
            float32 CalculateSafeSpeedFromDecel(const float32 actual_decel);
            float CalculateDecelFromWheelSpeed(float64 fl_wheel, float64 fr_wheel, float64 rl_wheel, float64 rr_wheel);
            int IsDumpAbnormal(int8 wagon_status, int8 wagon_position, float64 vehicle_speed, int32 actual_gear, bool is_dump_request);
            int CheckGearNoResponse();
            int CheckFrequentBrakeSimple();
            int CheckParkingFault();
            int CheckSpeedFault();
            int CheckRollingFault();
            int CheckWheelFault();
            int CheckThrottleResponseFault();
        public:
            Safety();
            ~Safety();
            void addFaultByCode(const std::string& moduleName, const std::string& faultCode);
            void PersistFaultListToShareData();
            void uploadAllFaults();
            void startRecycleThread();
            static Safety *GetInstance();
            void Action();

            bool CheckAEB();
            float GetMinObstacleDistance(int gear);
            bool UpdateAEBState();

            const float maxMotionlessSpeed = 7.2; /*单位 km/h*/
            bool aeb_active_ = false;
            int aeb_trigger_gear_ = 0;
            int aeb_hold_counter_ = 0;
            float aeb_hold_distance_ = 999.0f;
            int aeb_clear_counter_ = 0;
            
            const int aeb_hold_frames_ = 100;         // 最大保持帧数
            const int aeb_clear_confirm_frames_ = 10; // 消失确认帧数
            const float aeb_distance_margin_ = 5.0f;  // 远离系数

            // const float maxMotionlessSpeed = 2f; /*单位 km/h*/
            std::mutex dispatch_task_mtx;
        };
    }
}
#endif // SAFETY_PROTECTION_H