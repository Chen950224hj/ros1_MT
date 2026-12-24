#include "task_base.h"
#include <atomic>

namespace zpollo
{
    namespace decider
    {

        static std::atomic<int> kTaskIdGenarator(0);

        Task::Task() : taskId(++kTaskIdGenarator), name("")
        {
        }

        bool Task::Init(const std::string &config_dir, const std::string &name_)
        {
            name = name_;
            config_path_ =
                config_dir + "/" + "ConfigUtil::TransformToPathName(name)" + ".txt";
            // ConfigUtil::TransformToPathName 后面实现
            return true;
        }

        const std::string &Task::Name() const { return name; }

        void Task::setName(const std::string &value)
        {
            name = value;
        }

        // int Task::Execute() {

        //  return 1;
        //}

        int Task::getTaskId() const
        {
            return taskId;
        }

        int Task::getTaskType()
        {
            return 0;
        }

        void Task::setTaskState(int arg)
        {
            // 切换任务状态
        }

    } // namespace planning
} // namespace zpollo
