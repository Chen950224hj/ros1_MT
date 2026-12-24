#ifndef TASK_FACTORY_H
#define TASK_FACTORY_H
#include "../fsm/fsmtype.h"

namespace zpollo
{
    namespace decider
    {

        class TaskFactory
        {
        public:
            static TaskSharedPtr CreateTask(int taskType = 0);

        private:
        };

    }
}
#endif // TASK_FACTORY_H
