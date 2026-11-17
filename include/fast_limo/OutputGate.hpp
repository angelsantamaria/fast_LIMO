#pragma once

#include <cmath>
#include <mutex>
#include <sstream>
#include <string>

namespace fast_limo {
// Thread-safe health shared by the LiDAR, IMU and watchdog callbacks.
class OutputGate {
public:
    void record(bool corrected, double stamp, double steady_now) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!corrected || !std::isfinite(stamp) || stamp <= stamp_) {
            consecutive_ = 0;
            last_issue_ = !corrected ? "LiDAR correction unsuccessful (scan matching or IMU propagation)" :
                (!std::isfinite(stamp) ? "Invalid correction timestamp" : "Non-increasing correction timestamp");
            return;
        }
        if (steady_now - received_ > timeout || stamp - stamp_ > timeout) consecutive_ = 0;
        stamp_ = stamp;
        received_ = steady_now;
        if (consecutive_ < 3) ++consecutive_;
        if (consecutive_ == 3) last_issue_.clear();
    }

    void reject_input(const std::string& reason) {
        std::lock_guard<std::mutex> lock(mutex_);
        consecutive_ = 0;
        last_issue_ = reason;
    }

    std::string describe(bool calibrated, double now, double steady_now) {
        std::lock_guard<std::mutex> lock(mutex_);
        return describe_unlocked(calibrated, now, steady_now);
    }

    bool ready(bool calibrated, double now, double steady_now, std::string* reason = nullptr) {
        std::lock_guard<std::mutex> lock(mutex_);
        const double age = now - stamp_;
        if (!calibrated || !std::isfinite(now) || age < -0.05 || age > timeout ||
            steady_now - received_ > timeout) {
            consecutive_ = 0;
            if (reason) *reason = describe_unlocked(calibrated, now, steady_now);
            return false;
        }
        if (reason) *reason = describe_unlocked(calibrated, now, steady_now);
        return consecutive_ >= 3;
    }

    static constexpr double timeout = 0.5;

private:
    std::string describe_unlocked(bool calibrated, double now, double steady_now) {
        if (!calibrated) return "IMU calibration incomplete";
        if (!std::isfinite(now)) return "Invalid ROS time";
        if (stamp_ <= 0.0) return "No valid LiDAR correction received; " + last_issue_;
        std::ostringstream reason;
        const double age = now - stamp_;
        if (age < -0.05) reason << "Correction timestamp is in the future (age " << age << " s)";
        else if (age > timeout) reason << "Correction timestamp stale (age " << age << " ROS s; limit " << timeout << " s)";
        else if (steady_now - received_ > timeout)
            reason << "No successful correction for " << steady_now - received_
                   << " wall s (limit " << timeout << " s)";
        else if (consecutive_ < 3)
            reason << "Only " << consecutive_ << "/3 consecutive successful corrections; " << last_issue_;
        else return "healthy";
        return reason.str();
    }

    std::mutex mutex_;
    double stamp_ = 0.0;
    double received_ = 0.0;
    int consecutive_ = 0;
    std::string last_issue_;
};
}  // namespace fast_limo
