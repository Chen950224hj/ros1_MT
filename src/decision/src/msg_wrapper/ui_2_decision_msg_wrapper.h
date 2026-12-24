#ifndef UI_2_DECISION_MSG_WRAPPER_H
#define UI_2_DECISION_MSG_WRAPPER_H
#include <decision/msg_UI2Decision.h>
#include <common/TriggerDes2PlanTask.h>
#include <decision/msg_Decision2UI.h>

namespace zpollo
{
    namespace decider
    {

        class UI2DecisionMsgWrapper
        {
        public:
            UI2DecisionMsgWrapper();
            UI2DecisionMsgWrapper(const decision::msg_UI2Decision &msg);
            decision::msg_UI2Decision getUICmd() const;
            void setSubUICmd(const decision::msg_UI2Decision &subUICmd);
            void FillMsgDecisionUI(decision::msg_Decision2UI &value);

            void FillDecision2PlanTriggerMsg(common::TriggerDes2PlanTask &pub_decision2plan_task_msg);

            // UI控制驾驶模式信号
            inline int UIControllDriveModeSign()
            {
                return mSubUICmd.drive_mode_cmd;
            }

        private:
            decision::msg_UI2Decision mSubUICmd; //
        };

    }
}

#endif // UI_2_DECISION_MSG_WRAPPER_H
