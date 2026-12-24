#ifndef STANDBY_H
#define STANDBY_H

#include "../task_base/task_base.h"

namespace zpollo
{
    namespace decider
    {

        class Standby : public Task
        {
        public:
            Standby();
            virtual int getTaskType() override;

            virtual void SwitchTaskState() override;
            virtual bool IsFinishTask() override;

        private:
            //--矿卡待机任务 特有数据预留
        };

    }
}

#endif // STANDBY_H
