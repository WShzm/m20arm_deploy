#include "vla_observation.hpp"
#include "camera/camera_interface.hpp"
#include "hardware/m20_hardware_interface.hpp"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <climits>
#include <utility>

namespace manipulator {
namespace {
using Clock = std::chrono::steady_clock;
using Image = sensor_msgs::msg::Image;

cv::Mat ToRgb(const Image& image) {
    const auto& encoding = image.encoding();
    const int channels = encoding == "rgb8" || encoding == "bgr8" ? 3 :
                         encoding == "rgba8" || encoding == "bgra8" ? 4 : encoding == "mono8" ? 1 : 0;
    if (!channels || !image.width() || !image.height() ||
        image.width() > INT_MAX / channels || image.height() > INT_MAX ||
        image.step() < uint64_t(image.width()) * channels ||
        image.data().size() < uint64_t(image.height()) * image.step())
        throw VlaObservationUnavailable("图像尺寸、步长或编码无效：编码=" + encoding);
    cv::Mat raw(image.height(), image.width(), CV_MAKETYPE(CV_8U, channels),
                const_cast<uint8_t*>(image.data().data()), image.step());
    if (encoding == "rgb8") return raw;
    cv::Mat rgb;
    const int conversion = encoding == "bgr8" ? cv::COLOR_BGR2RGB :
                           encoding == "rgba8" ? cv::COLOR_RGBA2RGB :
                           encoding == "bgra8" ? cv::COLOR_BGRA2RGB : cv::COLOR_GRAY2RGB;
    cv::cvtColor(raw, rgb, conversion);
    return rgb;
}

struct Weights {
    int start;
    std::vector<int> values;
};

// 与 PIL bilinear 一致：缩小时抗混叠，两次 uint8 舍入，权重为 22 位定点数。
std::vector<Weights> BilinearWeights(int input, int output) {
    std::vector<Weights> result(output);
    const double scale = double(input) / output, support = std::max(1.0, scale);
    for (int i = 0; i < output; ++i) {
        const double center = (i + 0.5) * scale;
        auto& weights = result[i];
        weights.start = std::max(0, int(center - support + 0.5));
        const int end = std::min(input, int(center + support + 0.5));
        std::vector<double> values(end - weights.start);
        double sum = 0;
        for (int j = 0; j < int(values.size()); ++j) {
            values[j] = std::max(0.0, 1.0 - std::abs((j + weights.start - center + 0.5) / support));
            sum += values[j];
        }
        for (double value : values) weights.values.push_back(int(value / sum * (1 << 22) + 0.5));
    }
    return result;
}

std::vector<uint8_t> ResizeWithPad(const cv::Mat& rgb) {
    const double ratio = std::max(rgb.cols / 224.0, rgb.rows / 224.0);
    const int width = std::max(1, int(rgb.cols / ratio)), height = std::max(1, int(rgb.rows / ratio));
    const auto horizontal = BilinearWeights(rgb.cols, width);
    const auto vertical = BilinearWeights(rgb.rows, height);
    cv::Mat intermediate(rgb.rows, width, CV_8UC3);
    for (int y = 0; y < rgb.rows; ++y) {
        const auto* source = rgb.ptr<uint8_t>(y);
        auto* target = intermediate.ptr<uint8_t>(y);
        for (int x = 0; x < width; ++x) {
            const auto& weights = horizontal[x];
            for (int c = 0; c < 3; ++c) {
                int64_t value = 1 << 21;
                for (int j = 0; j < int(weights.values.size()); ++j)
                    value += int64_t(source[(weights.start + j) * 3 + c]) * weights.values[j];
                target[x * 3 + c] = std::clamp<int64_t>(value >> 22, 0, 255);
            }
        }
    }
    std::vector<uint8_t> result(224 * 224 * 3, 0);
    const int left = (224 - width) / 2, top = (224 - height) / 2;
    for (int y = 0; y < height; ++y) {
        const auto& weights = vertical[y];
        auto* target = result.data() + ((y + top) * 224 + left) * 3;
        for (int x = 0; x < width * 3; ++x) {
            int64_t value = 1 << 21;
            for (int j = 0; j < int(weights.values.size()); ++j)
                value += int64_t(intermediate.ptr<uint8_t>(weights.start + j)[x]) * weights.values[j];
            target[x] = std::clamp<int64_t>(value >> 22, 0, 255);
        }
    }
    return result;
}
}  // namespace

class VlaObservationAssembler::Impl {
public:
    Impl(VlaObservationConfig config, VlaObservationSources sources)
        : config_(std::move(config)), sources_(std::move(sources)) {
        if (!sources_.body || std::any_of(sources_.cameras.begin(), sources_.cameras.end(),
            [](const auto& camera) { return !camera; }))
            throw std::invalid_argument("VLA 观测接口未初始化");
    }
    VlaObservation Build(const VlaChunkRequest& request) const {
        std::array<interface::CameraInterface::Snapshot, 3> frames;
        const auto now = Clock::now();
        auto earliest = Clock::time_point::max(), latest = Clock::time_point::min();
        for (size_t i = 0; i < frames.size(); ++i) {
            frames[i] = sources_.cameras[i]->GetSnapshot();
            if (!frames[i].image)
                throw VlaObservationUnavailable("等待图像：" + sources_.cameras[i]->Topic());
            const double age_s = std::chrono::duration<double>(now - frames[i].received).count();
            if (age_s > config_.max_image_age_s)
                throw VlaObservationUnavailable("图像已过期：" + sources_.cameras[i]->Topic() +
                    " 年龄(秒)=" + std::to_string(age_s) + " 阈值(秒)=" + std::to_string(config_.max_image_age_s));
            earliest = std::min(earliest, frames[i].received);
            latest = std::max(latest, frames[i].received);
        }
        // 只比较三路图像的接收时间。
        const double sync_s = std::chrono::duration<double>(latest - earliest).count();
        if (sync_s > config_.max_sync_s)
            throw VlaObservationUnavailable("三路图像接收时间不同步：" + std::to_string(int(sync_s * 1000)) +
                " 毫秒，阈值=" + std::to_string(int(config_.max_sync_s * 1000)) + " ms");
        VlaObservation observation;
        observation.arm_gripper = request.measured;
        observation.arm_torque = request.arm_torque;
        observation.control_tick = request.control_tick;
        observation.timestamp_ms = std::chrono::duration<double, std::milli>(
            std::chrono::system_clock::now().time_since_epoch()).count() -
            std::chrono::duration<double, std::milli>(Clock::now() - request.sampled_at).count();
        const auto body = sources_.body->GetSnapshot();
        if (body.valid && std::chrono::duration<double>(now - body.received).count() <= 0.5)
            observation.wheel_leg_joints = body.position;
        for (size_t i = 0; i < frames.size(); ++i)
            observation.images[i] = ResizeWithPad(ToRgb(*frames[i].image));
        return observation;
    }
private:
    VlaObservationConfig config_;
    VlaObservationSources sources_;
};

VlaObservationAssembler::VlaObservationAssembler(VlaObservationConfig config, VlaObservationSources sources)
    : impl_(std::make_unique<Impl>(std::move(config), std::move(sources))) {}
VlaObservationAssembler::~VlaObservationAssembler() = default;
VlaObservation VlaObservationAssembler::BuildObservation(const VlaChunkRequest& request) const {
    return impl_->Build(request);
}
}  // namespace manipulator
