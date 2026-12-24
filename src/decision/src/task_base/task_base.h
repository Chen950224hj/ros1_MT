#pragma once

#include <memory>
#include <string>
#include "../fsm/fsmtype.h"
#include "../share_data/share_data.h"
#include "../decider_constant/decider_constant.h"

namespace zpollo
{
    namespace decider
    {

        class Task : public std::enable_shared_from_this<Task>
        {
        public:
            // static TaskSharedPtr MakeTask(int type);
            // Task();
            Task();

            virtual ~Task() = default;

            const std::string &Name() const;
            void setName(const std::string &value);
            void setTaskState(int arg);

            virtual bool Init(const std::string &config_dir, const std::string &name_);
            virtual int getTaskType();

            // virtual int Execute();
            int getTaskId() const;

            virtual void SwitchTaskState() = 0;
            virtual bool IsFinishTask() = 0;

            static int MINING_TRUCK_LOADING;        // 矿卡装载
            static int MINING_TRUCK_DUMPING;        // 矿卡排土
            static int MINING_TRUCK_REFUEL;         // 矿卡加油
            static int MINING_TRUCK_RETURN_PARKING; // 矿卡回停车位

            ActionState getCurrentActionState() const
            {
                return currentActionState;
            }

            void setActionState(const ActionState &actionState_)
            {
                previousActionState = currentActionState;
                currentActionState = actionState_;
            }

            void ReturnActionState()
            {
                currentActionState = previousActionState;
            }

            inline uint32_t   encodeState(ParentState p, uint32_t sub) { 
                return uint32_t(p)*1000u + sub; }
                

        protected:
            template <typename T>
            bool LoadConfig(T *config);
            std::string name;
            int taskId;
            //  int type=-1;

            bool is_finish_task = false;
            StateOutputData state_output_data_;
            StateInputData stateInputData;

            ActionState previousActionState;
            ActionState currentActionState;

            // 文件类型配置数据预留路径数据
            std::string config_path_;
            std::string default_config_path_;

            // TaskStateSharedPtr taskStateSharedPtr;
        };

        template <typename T>
        bool Task::LoadConfig(T *config)
        {
            // 文件类型配置数据读取保留接口
            return true;
        }

    } // namespace planning
} // namespace zpollo