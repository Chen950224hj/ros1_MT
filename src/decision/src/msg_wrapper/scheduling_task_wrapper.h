#ifndef SCHEDULING_TASK_WRAPPER_H
#define SCHEDULING_TASK_WRAPPER_H
#include <mqtt/BrainTask.h>
// #include <mqtt/TruckAck.h>
// 调度任务包裹类
// struct StateOutputData;

namespace zpollo
{
    namespace decider
    {
        class SchedulingTaskWrapper
        {
        public:
            SchedulingTaskWrapper();
            SchedulingTaskWrapper(const mqtt::BrainTask &value, bool isUsed_ = false);

            mqtt::BrainTask getSchedulingTask() const;
            void setSchedulingTask(const mqtt::BrainTask &value);

            bool getIsUsed() const;
            void setIsUsed(bool value);

            //    mqtt::TruckAck PackTruckAckMsg(const StateOutputData& stateOutputData);

        private:
            mqtt::BrainTask schedulingTask;
            bool isUsed = false; //
        };
    }
}

#endif // SCHEDULING_TASK_WRAPPER_H
