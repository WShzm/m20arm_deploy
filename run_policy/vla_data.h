#pragma once
#include <Eigen/Core>
#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

namespace manipulator {
// 六关节弧度；夹爪统一为 1 开、0 关。
using VlaAction = Eigen::Matrix<float, 7, 1>;

struct VlaChunk {
    std::vector<VlaAction> actions;
    uint64_t session_id = 0;
    uint64_t request_id = 0;
    int64_t obs_control_tick = 0;
    std::chrono::steady_clock::time_point received_at{};
    double roundtrip_ms = 0.0;
    double server_infer_ms = 0.0;
    bool fatal_error = false;
    std::string error;
};

struct VlaChunkRequest {
    uint64_t session_id = 0;
    int action_code = 0;  // 0 使用客户端配置；仅校验策略码，不选择策略。
    int64_t control_tick = 0;
    VlaAction measured = VlaAction::Zero();
    Eigen::Matrix<float, 6, 1> arm_torque = Eigen::Matrix<float, 6, 1>::Zero();
    std::chrono::steady_clock::time_point sampled_at = std::chrono::steady_clock::now();
};
}  // namespace manipulator
