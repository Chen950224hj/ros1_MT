# 决策 -> 规划: 与动作互补的行驶参数
# 与 TriggerDes2PlanCommand 的区别:
#   TriggerDes2PlanCommand 是互斥动作, 变化时发布, 规划侧按"新命令"事件处理;
#   本消息是连续量, 按变化或周期发布, 规划侧每周期读取, 不参与"新命令"判定。
# <=0 或 NaN 表示该项参数不生效(不限速 / 使用规划侧默认跟车距离), 不要用魔法上限值。
std_msgs/Header header               # 消息头, 包含时间戳

float64 limit_vel                    # 临时限速值, 单位:km/h; <=0 表示不限速
float64 follow_distance              # 实时跟车距离, 单位:m; <=0 表示使用规划侧默认跟车距离
