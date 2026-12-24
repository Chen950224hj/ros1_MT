#ifndef DISPATCH_TASK_H
#define DISPATCH_TASK_H

#include "../task_base/task_base.h"

namespace zpollo
{
    namespace decider
    {

        class DispatchTask : public Task
        {
        public:
            DispatchTask();
            
            // ---------- 检测入口1：直接给出目标复合状态 ----------
            // 返回 true=判定合法并已更新；false=非法跳转被拒绝
            bool detect(const TruckState& target);
            virtual int getTaskType() override;
            virtual bool IsFinishTask() override;
            virtual void SwitchTaskState() override;
            
        private:
            bool is_reply_ack = true; 

            PlanCommand m_cur_plan_cmd; /*当前规划指令*/
            TruckState m_cur;      /*当前状态*/
            TruckState m_saved;    /*进入异常/暂停/行为前保存的上下文*/
            uint16     m_sub_task_seq = 0;    /*子任务计数值*/

            uint16 m_seq_cnt = 0;
            bool m_send_task_flag = true;
            bool m_task_pause_flag = true;
            bool m_emerg_stop_flag = true;
            bool m_severe_fault_stop_flag = true;
            bool m_general_fault_stop_flag = true;
            bool m_obstacle_stop_flag = true;
            bool m_aeb_stop_flag = true;
            bool m_has_sent_true = false;
            bool m_has_sent_false = false;
            bool m_pending_detour = false;
            bool m_pending_overtake = false;
            bool m_is_detouring = false;
            bool m_detour_confirm = false;
            bool m_in_abnormal = false;
            bool m_has_sent_false_1 = false;
            bool m_has_sent_true_3 = false;
            bool m_has_sent_false_3 = false;
            bool is_start_dump = false;

            
            bool IsAutoDriveMode();
            bool checkDriveTaskState();
            bool checkLoadTaskState();
            bool checkSafetyAbnormal();   /*安全类异常(可无条件抢占)/*/
            bool checkDispatchCommand();  /*调度类(任务废止/暂停)*/
            bool checkMultiVehicleBehavior();   /*行为类(超车/绕障/跟车/避让)*/
            // bool checkMultiVehicleBehavior(const TruckState& s);   /*行为类(超车/绕障/跟车/避让)*/
            bool checkDumpOpState();  /*卸载作业*/
            bool stateResume();    
        
            void currentOutput();   /*通知输出层*/
            void safetyAbnormalResume(); 
            void taskOverResume(); 
        };

    }
}

#endif // DISPATCH_TASK_H