#include "scheduling_task_wrapper.h"

namespace zpollo
{
    namespace decider
    {

        SchedulingTaskWrapper::SchedulingTaskWrapper()
        {
        }

        SchedulingTaskWrapper::SchedulingTaskWrapper(const mqtt::BrainTask &value, bool isUsed_) : schedulingTask(value), isUsed(isUsed_)
        {
        }

        mqtt::BrainTask SchedulingTaskWrapper::getSchedulingTask() const
        {
            return schedulingTask;
        }

        void SchedulingTaskWrapper::setSchedulingTask(const mqtt::BrainTask &value)
        {
            schedulingTask = value;
        }

        bool SchedulingTaskWrapper::getIsUsed() const
        {
            return isUsed;
        }

        void SchedulingTaskWrapper::setIsUsed(bool value)
        {
            isUsed = value;
        }

    }
}
