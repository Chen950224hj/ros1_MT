#ifndef UITRACKTASK_H
#define UITRACKTASK_H

#include "../task_base/task_base.h"

namespace zpollo
{
    namespace decider
    {

        class UITrackTask : public Task
        {
        public:
            UITrackTask();
            virtual int getTaskType() override;

            virtual void SwitchTaskState() override;
            virtual bool IsFinishTask() override;

            bool is_UIstart_task = true;
            bool is_detouring = false;
            bool m_detour_confirm = false;

            uint16 m_subtask_index = 0;

        private:
            PlanCommand m_cur_plan_cmd; /*当前规划指令*/
            TruckState m_cur;           /*当前状态*/
            TruckState m_saved;         /*进入异常/行为前保存的上下文*/

            bool m_in_abnormal = false;
            bool m_severe_fault_stop_flag = true;
            bool m_general_fault_stop_flag = true;
            bool m_obstacle_stop_flag = true;
            bool m_aeb_stop_flag = true;

            bool startUITask();
            bool checkSafetyAbnormal();   /*安全类异常(可无条件抢占)*/
            bool stateResume();           /*异常消除后状态复位*/
            void safetyAbnormalResume();  /*异常标志位恢复*/
            void taskOverResume();        /*UI任务结束*/
            void currentOutput();         /*通知输出层*/
        };

    }
}

#endif // UITRACKTASK_H