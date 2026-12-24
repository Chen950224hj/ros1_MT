#include "bag_recorder.h"

#include <dirent.h>
#include <signal.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <iomanip>
#include <sstream>

namespace map_pkg {
namespace {

// 沿用 planning 原录制参数
constexpr double kStopDistance = 40.0;   ///< 障碍距离进入该范围开始关注
constexpr double kRecordTimeSec = 5.0;   ///< 单次录制时长
constexpr double kBagStaleSec = 2.0;     ///< 监控数据超过该时间未更新视为无效
constexpr double kRestartDist = 1.0;     ///< 距上次录制起点变化阈值

}  // namespace

BagRecorder::BagRecorder(ros::NodeHandle& nh) : nh_(nh) {
    ros::NodeHandle private_nh("~");
    private_nh.param<std::string>("bag_dir", bag_dir_, "./logs/plan/bag/");
    // rosbag 内置压缩：bz2 比 lz4 更小，但 CPU 更高；高带宽场景可改 lz4
    private_nh.param<std::string>("bag_compression", bag_compression_, "bz2");
    if (bag_compression_ != "lz4" && bag_compression_ != "bz2" &&
        bag_compression_ != "none") {
        bag_compression_ = "bz2";
    }
    if (!bag_dir_.empty() && bag_dir_.back() != '/') {
        bag_dir_.push_back('/');
    }
    ensureDir(bag_dir_);

    // 精简后的录制话题：
    // 去掉 /chassis_state、/mpc_control、/obstacle_cloud_cluster、
    // /xsj/obstacle/vehicle_obstacles
    topics_ = {
        "/global_obstacles",
        "/gps_data",
        "/truck1_pos",
        "/truck2_pos",
        "/truck3_pos",
        "/plan_info_ctrl",
        "/xsj/planning/dynamic_waypoints_vis"
    };

    sub_monitor_ = nh_.subscribe("/planning_monitor_info", 10,
                                 &BagRecorder::monitorCallback, this);
    private_nh.param<int>("bag_cleanup_days", bag_cleanup_days_, 3);
    private_nh.param<double>("bag_max_size_gb", bag_max_size_gb_, 5.0);
    private_nh.param<double>("bag_cleanup_interval_sec", bag_cleanup_interval_sec_, 600.0);

    last_cleanup_ = std::chrono::steady_clock::now();
    cleanupBags();

    ROS_INFO("[map_bag] recorder initialized, dir=%s compression=%s cleanup_days=%d max_size=%.1fGB",
             bag_dir_.c_str(), bag_compression_.c_str(),
             bag_cleanup_days_, bag_max_size_gb_);
}

BagRecorder::~BagRecorder() {
    stopRecording();
}

void BagRecorder::monitorCallback(const common::Planning2Monitor& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_ = msg;
    has_latest_ = true;
    latest_stamp_ = ros::Time::now();
}

void BagRecorder::run() {
    ros::Rate rate(10.0);
    while (ros::ok()) {
        common::Planning2Monitor msg;
        bool has_msg = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (has_latest_ &&
                (ros::Time::now() - latest_stamp_).toSec() <= kBagStaleSec) {
                msg = latest_;
                has_msg = true;
            }
        }

        if (has_msg) {
            const double obs_dis = std::min(msg.per_start_s, msg.mqtt_start_s);
            if (obs_dis >= kStopDistance) {
                obs_bag_dis_ = obs_dis + 100.0;
            }

            const bool is_record =
                (obs_dis < kStopDistance &&
                 std::abs(obs_dis - obs_bag_dis_) >= kRestartDist) ||
                msg.primary_fault == 19 ||
                msg.detour_flag ||
                msg.overtaking_flag;

            if (!recording_ && is_record) {
                startRecording(msg, obs_dis);
            } else if (recording_) {
                // 绕障/超车期间保持录制，不按 5s 超时停止
                if (!msg.detour_flag && !msg.overtaking_flag) {
                    const double elapsed = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - recording_start_).count();
                    if (elapsed >= kRecordTimeSec) {
                        stopRecording();
                    }
                }
            }
        } else if (recording_) {
            // 监控数据中断：按超时停止，避免一直录
            const double elapsed = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - recording_start_).count();
            if (elapsed >= kRecordTimeSec) {
                stopRecording();
            }
        }

        // 周期清理旧 bag（启动时已清一次）
        if (bag_cleanup_interval_sec_ > 0.0) {
            const double since_cleanup = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - last_cleanup_).count();
            if (since_cleanup >= bag_cleanup_interval_sec_) {
                cleanupBags();
                last_cleanup_ = std::chrono::steady_clock::now();
            }
        }

        rate.sleep();
    }

    stopRecording();
}

void BagRecorder::startRecording(const common::Planning2Monitor& msg, double obs_dis) {
    if (record_pid_ > 0) {
        return;
    }
    ensureDir(bag_dir_);

    const auto now = std::chrono::system_clock::now();
    const std::time_t now_time_t = std::chrono::system_clock::to_time_t(now);
    std::tm now_tm;
    localtime_r(&now_time_t, &now_tm);

    // 文件名带上开始录制时的车态（x、y 米，heading 度），
    // 后续仿真回放时可以直接按该位姿还原起点；无效值回退 0。
    const double start_x = std::isfinite(msg.position_x) ? msg.position_x : 0.0;
    const double start_y = std::isfinite(msg.position_y) ? msg.position_y : 0.0;
    const double start_heading = std::isfinite(msg.heading) ? msg.heading : 0.0;

    std::ostringstream filename;
    filename << bag_dir_ << "status:" << msg.primary_fault << "_"
             << std::put_time(&now_tm, "%Y-%m-%d-%H-%M-%S")
             << "_x" << std::fixed << std::setprecision(2) << start_x
             << "_y" << start_y
             << "_h" << start_heading << ".bag";
    const std::string output_path = filename.str();

    pid_t pid = fork();
    if (pid == 0) {
        // 子进程：rosbag record
        std::vector<std::string> args = {
            "rosbag", "record", "-O", output_path,
            "--split", "--size=300", "--duration=150"
        };
        // 录制时直接压缩：只保留一个（内部压缩的）.bag 文件，无需事后生成/删除副本
        if (bag_compression_ == "lz4") {
            args.push_back("--lz4");
        } else if (bag_compression_ == "bz2") {
            args.push_back("--bz2");
        }
        args.insert(args.end(), topics_.begin(), topics_.end());

        std::vector<char*> argv;
        argv.reserve(args.size() + 1);
        for (auto& arg : args) {
            argv.push_back(const_cast<char*>(arg.c_str()));
        }
        argv.push_back(nullptr);

        execvp("rosbag", argv.data());
        perror("[map_bag] exec rosbag failed");
        _exit(1);
    } else if (pid > 0) {
        record_pid_ = pid;
        recording_ = true;
        recording_start_ = std::chrono::steady_clock::now();
        obs_bag_dis_ = obs_dis;
        ROS_INFO("[map_bag] start recording, status=%d obs_dis=%.2f x=%.2f y=%.2f h=%.2f file=%s",
                 msg.primary_fault, obs_dis, start_x, start_y, start_heading,
                 output_path.c_str());
    } else {
        perror("[map_bag] fork failed");
    }
}

void BagRecorder::stopRecording() {
    if (record_pid_ > 0) {
        kill(record_pid_, SIGINT);
        waitpid(record_pid_, nullptr, 0);
        record_pid_ = -1;
        ROS_INFO("[map_bag] recording stopped");
    }
    recording_ = false;
}

void BagRecorder::ensureDir(const std::string& dir) const {
    if (dir.empty()) {
        return;
    }
    std::string current;
    for (size_t i = 0; i < dir.size(); ++i) {
        current.push_back(dir[i]);
        if (dir[i] == '/' && current.size() > 1) {
            mkdir(current.c_str(), 0777);
        }
    }
    if (dir.back() != '/') {
        mkdir(dir.c_str(), 0777);
    }
}

void BagRecorder::cleanupBags() {
    if (bag_dir_.empty()) {
        return;
    }
    DIR* dir = opendir(bag_dir_.c_str());
    if (dir == nullptr) {
        return;
    }

    struct BagFile {
        std::string path;
        std::time_t mtime;
        uint64_t size;
    };
    std::vector<BagFile> bags;
    const std::time_t now = std::time(nullptr);

    struct dirent* entry = nullptr;
    while ((entry = readdir(dir)) != nullptr) {
        const std::string name = entry->d_name;
        if (name == "." || name == "..") {
            continue;
        }
        if (name.find(".bag") == std::string::npos) {
            continue;
        }
        // 正在写入的分片不要删
        if (name.find(".active") != std::string::npos) {
            continue;
        }
        const std::string path = bag_dir_ + name;
        struct stat st;
        if (stat(path.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) {
            continue;
        }
        BagFile file;
        file.path = path;
        file.mtime = st.st_mtime;
        file.size = static_cast<uint64_t>(st.st_size);
        bags.push_back(file);
    }
    closedir(dir);

    // 1) 超过保留天数的删除
    std::vector<BagFile> remain;
    if (bag_cleanup_days_ > 0) {
        const std::time_t max_age =
            static_cast<std::time_t>(bag_cleanup_days_) * 24 * 3600;
        for (const auto& file : bags) {
            if (now - file.mtime > max_age) {
                if (::remove(file.path.c_str()) == 0) {
                    ROS_INFO("[map_bag] cleanup old bag: %s", file.path.c_str());
                }
            } else {
                remain.push_back(file);
            }
        }
    } else {
        remain = bags;
    }

    // 2) 目录总大小超上限时，从最旧的开始删
    if (bag_max_size_gb_ > 0.0 && !remain.empty()) {
        const uint64_t max_bytes = static_cast<uint64_t>(
            bag_max_size_gb_ * 1024.0 * 1024.0 * 1024.0);
        uint64_t total = 0;
        for (const auto& file : remain) {
            total += file.size;
        }
        if (total > max_bytes) {
            std::sort(remain.begin(), remain.end(),
                      [](const BagFile& a, const BagFile& b) {
                          return a.mtime < b.mtime;
                      });
            for (const auto& file : remain) {
                if (total <= max_bytes) {
                    break;
                }
                if (::remove(file.path.c_str()) == 0) {
                    total = (total >= file.size) ? total - file.size : 0;
                    ROS_INFO("[map_bag] cleanup by size: %s", file.path.c_str());
                }
            }
        }
    }
}

}  // namespace map_pkg
