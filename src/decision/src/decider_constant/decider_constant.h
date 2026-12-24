#ifndef DECIDER_CONSTANT_H
#define DECIDER_CONSTANT_H

namespace zpollo
{
    namespace decider
    {

        class DeciderConstant
        {
        public:
            DeciderConstant();

            // 矿卡状态相关常量
            static int BRAKING;          // #1-制动踏板踩下
            static int MANUALTAKEOVER;   // #EHI操作状态  17-人工接管状态，支持进入自动驾驶
            static int AUTOMATEDDRIVING; // 1-自动驾驶

            /*UI指令：本地人工驾驶
            UI指令：本地自动驾驶
            UI指令：远程人工驾驶
            UI指令：远程自动驾驶
            UI指令：仿真模式驾驶*/
            static int UI_LOCAL_MANUAL_DRIVING; //
            static int UI_LOCAL_AUTO_DRING;
            static int UI_REMOTE_MANUAL_DRIVING;
            static int UI_REMOTE_AUTO_DRIVING;
            static int UI_SIMULATION_DRIVING;

            // 矿卡任务类型
            static int STANDBY;
            static int DISPATCH_TASK;  // 调度系统任务
            static int UI_TRACK_TASK;  // 调度轨迹跟踪任务
            static int TASKSTATEGUARD; // 任务状态阈值
        };
    }
}

#endif // DECIDER_CONSTANT_H
