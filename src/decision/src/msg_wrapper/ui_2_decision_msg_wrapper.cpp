#include "ui_2_decision_msg_wrapper.h"
// #include <common/TriggerDes2PlanTask.h>

namespace zpollo
{
    namespace decider
    {
        UI2DecisionMsgWrapper::UI2DecisionMsgWrapper()
        {
        }

        UI2DecisionMsgWrapper::UI2DecisionMsgWrapper(const decision::msg_UI2Decision &msg) : mSubUICmd(msg)
        {
        }

        decision::msg_UI2Decision UI2DecisionMsgWrapper::getUICmd() const
        {
            return mSubUICmd;
        }

        void UI2DecisionMsgWrapper::setSubUICmd(const decision::msg_UI2Decision &subUICmd)
        {
            mSubUICmd = subUICmd;
        }

        void UI2DecisionMsgWrapper::FillMsgDecisionUI(decision::msg_Decision2UI &value)
        {
            value.collect_traj_state = mSubUICmd.collect_traj_cmd;
            value.trace_traj_state = mSubUICmd.trace_traj_cmd;
        }

        void UI2DecisionMsgWrapper::FillDecision2PlanTriggerMsg(common::TriggerDes2PlanTask &pub_decision2plan_task_msg)
        {
            // /*人工采集路点*/
            // pub_decision2plan_task_msg.collect_traj_cmd = mSubUICmd.collect_traj_cmd;
            // pub_decision2plan_task_msg.collect_traj_name = mSubUICmd.collect_traj_name;

            // pub_decision2plan_task_msg.ui_traj_name = mSubUICmd.local_traj_name;

            // pub_decision2plan_task_msg.traj_speed = mSubUICmd.traj_speed;
        }

    }
}
