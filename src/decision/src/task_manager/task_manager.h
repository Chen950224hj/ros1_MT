#ifndef TASK_MANAGER_H
#define TASK_MANAGER_H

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

        class TaskManager : public std::enable_shared_from_this<TaskManager>
        {
            TaskManager();
            // 将其拷贝构造和赋值构造成为私有函数, 禁止外部拷贝和赋值
            TaskManager(const TaskManager &rTaskManager) = delete;
            TaskManager &operator=(const TaskManager &rTaskManager) = delete;

        public:
            ~TaskManager();

            //    void UpdateTask(pCurrentTask->SwitchTaskState());

            void Enqueue(TaskSharedPtr task);

            void Process(TaskSharedPtr task);

            void Action();

            void StartBackground(unsigned int sleep_ms);
            void StopBackground();

            static TaskManagerSharedPtr &GetInstance();
            //    static void DeleteInstance();

            TaskSharedPtr getPCurrentTask() const;
            void setPCurrentTask(const TaskSharedPtr &value);

            bool IsStandbyTask();
            bool IsUITrackTask();
            bool IsDispatchTask();

            std::mutex mutex_;

        private:
            Fifo<TaskSharedPtr> task_fifo_;

            TaskSharedPtr pCurrentTask;
            TaskSharedPtr pPreviousTask;

            std::thread::id owner_thread_id_;

            std::atomic<bool> background_thread_stop_flag_;
            std::unique_ptr<std::thread> background_thread_;

            static TaskManagerSharedPtr m_pInstance;

            std::mutex mutex;

            static std::mutex s_mutex;
            // static std::mutex task_mutex;
        };

    }
}

#endif // TASK_MANAGER_H
