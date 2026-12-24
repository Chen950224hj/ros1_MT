/*!
 * @file topic_record_processor.h
 * @brief 话题记录流程
 * @author HuPeiLin
 * @date 2025-09-17
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#pragma once

#include "../planning_base/common/frame.h"
#include "planning_data/topic_record.h"


#define kRecordTime 5.0
#define kStopDistance 40.0

namespace zpollo {
namespace planning {

class TopicProcessor {
public:
    TopicProcessor();

    bool Init();

    bool Process(std::shared_ptr<Frame>& frame);
    
private:
    std::unique_ptr<RosbagController> rosbag_controller_;
    double obs_dis_ = 0.0;
    double obs_bag_dis_ = 0.0;
    bool isRecording_ = false;
    std::chrono::time_point<std::chrono::steady_clock> recordingStartTime_;
};
} // namespace planning
} // namespace zpollo
