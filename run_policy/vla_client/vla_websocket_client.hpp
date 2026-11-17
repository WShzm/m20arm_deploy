#pragma once
#include "../vla_data.h"
#include "custom_types.h"
#include <array>
#include <memory>
#include <optional>

namespace interface {
class CameraInterface;
class M20HardwareInterface;
}

namespace manipulator {
struct VlaClientConfig {
    std::string host = "127.0.0.1";  // 当前使用数字 IP
    uint16_t port = 8001;
    int action_code = static_cast<int>(types::TaskId::kVlaTask64);
    int request_timeout_ms = 8000;
    double max_observation_age_s = 1.2;
    std::string prompt;  // 为空时采用服务端训练提示词
};

struct VlaObservationConfig {
    double max_image_age_s = 0.25;
    double max_sync_s = 0.08;
};

struct VlaObservationSources {
    std::array<std::shared_ptr<interface::CameraInterface>, 3> cameras;
    std::shared_ptr<interface::M20HardwareInterface> body;
};

// 只交换数据快照，后台观测、邮箱和网络实现均隐藏。
class VlaWebSocketClient final {
public:
    VlaWebSocketClient(VlaClientConfig config, VlaObservationConfig observation_config,
                       VlaObservationSources sources);
    ~VlaWebSocketClient();
    void OpenSession(uint64_t id);
    void CloseSession();
    std::optional<VlaChunk> TakeChunk();
    void SubmitRequest(VlaChunkRequest request);
private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace manipulator
