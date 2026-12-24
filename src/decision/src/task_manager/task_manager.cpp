#include "task_manager.h"
#include <string.h>
#include <typeinfo>
#include "../task/task_factory.h"
#include "../task_base/task_base.h"
#include "../task/standby.h"
#include "../task/ui_track_task.h"
#include "../task/dispatch_task.h"

namespace zpollo
{
    namespace decider
    {

        std::mutex TaskManager::s_mutex;
        TaskManagerSharedPtr TaskManager::m_pInstance;

        TaskManager::TaskManager()
        {
        }

        TaskManager::~TaskManager()
        {
        }

        TaskManagerSharedPtr &TaskManager::GetInstance()
        {
            if (nullptr != m_pInstance)
            {
                return m_pInstance;
            }

            std::lock_guard<std::mutex> lk(s_mutex);
            if (nullptr != m_pInstance)
            {
                return m_pInstance;
            }
            m_pInstance = TaskManagerSharedPtr(new TaskManager());

            return m_pInstance;
        }

        TaskSharedPtr TaskManager::getPCurrentTask() const
        {
            return pCurrentTask;
        }

        void TaskManager::setPCurrentTask(const TaskSharedPtr &value)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            pCurrentTask = value;
        }

        void TaskManager::Enqueue(TaskSharedPtr task)
        {
            task_fifo_.Add(task);
        }

        void TaskManager::StartBackground(unsigned int sleep_ms)
        {
            if (!background_thread_)
            {
                background_thread_.reset(new std::thread([&, sleep_ms]()
                                                         {
                        while (!background_thread_stop_flag_.load()) {
                            TaskSharedPtr task = task_fifo_.GetNext();
                            if (task) {
                                Process(task);
                            }
                        } }));
            }
        }

        void TaskManager::StopBackground()
        {
            if (background_thread_ &&
                !background_thread_stop_flag_.load())
            {
                background_thread_stop_flag_.store(true);
                background_thread_->join();
            }
        }

        void TaskManager::Process(TaskSharedPtr task)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            pCurrentTask = task;
        }

        void TaskManager::Action()
        {
            if (pCurrentTask)
            {   
                std::lock_guard<std::mutex> lock(mutex_);
                pCurrentTask->SwitchTaskState();

                if (pCurrentTask->IsFinishTask())
                {
                    pPreviousTask = pCurrentTask;

                    pCurrentTask = TaskFactory::CreateTask(0);
                }
            }
            else
            {
                pCurrentTask = TaskFactory::CreateTask(0);
            }
        }

        bool TaskManager::IsStandbyTask()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return (pCurrentTask && !strcmp(typeid(*pCurrentTask).name(), typeid(Standby).name()));
        }

        bool TaskManager::IsUITrackTask()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return (pCurrentTask && !strcmp(typeid(*pCurrentTask).name(), typeid(UITrackTask).name()));
        }

        bool TaskManager::IsDispatchTask()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return (pCurrentTask && !strcmp(typeid(*pCurrentTask).name(), typeid(DispatchTask).name()));
        }

    }
}
