#include "task_factory.h"
#include <exception>
#include "../decider_constant/decider_constant.h"
#include "../task_base/task_base.h"
#include "../task/standby.h"
#include "../task/dispatch_task.h"
#include "../task/ui_track_task.h"


namespace zpollo
{
    namespace decider
    {

        TaskSharedPtr TaskFactory::CreateTask(int taskType)
        {
            switch (taskType)
            {
            case 0:
                return std::make_shared<Standby>();
            case 1:
                return std::make_shared<DispatchTask>();
            case 2:
                return std::make_shared<UITrackTask>();
            default:
                throw std::invalid_argument("Incorrect type code value!");
            }
        }

    }
}
