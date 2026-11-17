#ifndef CAMERA_INTERFACE_HPP_
#define CAMERA_INTERFACE_HPP_

#include "drdds/core/drdds_core.h"
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

namespace interface {
class CameraInterface final {
public:
    using Image = sensor_msgs::msg::Image;
    struct Snapshot {
        std::shared_ptr<const Image> image;
        std::chrono::steady_clock::time_point received{};
    };

    explicit CameraInterface(std::string topic) : topic_(std::move(topic)) {
        subscriber_ = std::make_shared<ChannelImage>(std::bind(&CameraInterface::OnImage, this, std::placeholders::_1), topic_, 0);
    }

    ~CameraInterface() {
        shutting_down_ = true;
        subscriber_.reset();
    }

    const std::string& Topic() const { return topic_; }

    Snapshot GetSnapshot() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return latest_;
    }

private:
    void OnImage(const Image* image) {
        if (shutting_down_ || !image) return;
        const auto received = std::chrono::steady_clock::now();
        auto owned = std::make_shared<Image>(*image);
        std::lock_guard<std::mutex> lock(mutex_);
        if (shutting_down_) return;
        // 保留原消息时间戳，接收时间用于新鲜度和同步检查。
        latest_ = {std::move(owned), received};
    }

    std::string topic_;
    mutable std::mutex mutex_;
    Snapshot latest_;
    std::atomic<bool> shutting_down_{false};
    std::shared_ptr<ChannelImage> subscriber_;
};
}  // namespace interface

#endif  // CAMERA_INTERFACE_HPP_
