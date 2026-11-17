#ifndef M20_HARDWARE_INTERFACE_HPP_
#define M20_HARDWARE_INTERFACE_HPP_

#include "drdds/core/drdds_core.h"
#include <Eigen/Core>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>

namespace interface {
// 只订阅本体状态，不发送电机命令。
class M20HardwareInterface final {
public:
    struct Snapshot {
        Eigen::Matrix<float, 16, 1> position = Eigen::Matrix<float, 16, 1>::Zero();
        std::chrono::steady_clock::time_point received{};
        bool valid = false;
    };

    M20HardwareInterface() {
        subscriber_ = std::make_unique<ChannelJointsData>(std::bind(&M20HardwareInterface::OnJoints, this, std::placeholders::_1), "/JOINTS_DATA", 0);
    }

    ~M20HardwareInterface() {
        shutting_down_ = true;
        subscriber_.reset();
    }

    Snapshot GetSnapshot() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return latest_;
    }

private:
    void OnJoints(const drdds::msg::JointsData* message) {
        if (shutting_down_ || !message) return;
        const auto& joints = message->data().joints_data();
        if (joints.size() < 16) return;
        constexpr float offsets[] = {
            -25, -131, -160, 0, 
            25, 131, 160, 0, 
            25, 131, 160, 0, 
            -25, -131, -160, 0
        };
        constexpr float directions[] = {
            1, 1, -1, 1, 
            1, -1, 1, -1, 
            -1, 1, -1, 1, 
            -1, -1, 1, -1
        };
        std::lock_guard<std::mutex> lock(mutex_);
        if (shutting_down_) return;
        for (int i = 0; i < 16; ++i)
            latest_.position[i] = (joints[i].position() + offsets[i] * float(M_PI / 180)) * directions[i];
        latest_.received = std::chrono::steady_clock::now();
        latest_.valid = true;
    }

    mutable std::mutex mutex_;
    Snapshot latest_;
    std::atomic<bool> shutting_down_{false};
    std::unique_ptr<ChannelJointsData> subscriber_;
};
}  // namespace interface

#endif  // M20_HARDWARE_INTERFACE_HPP_
