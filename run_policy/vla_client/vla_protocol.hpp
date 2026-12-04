#pragma once
#include "../vla_data.h"
#include <array>
#include <stdexcept>

namespace manipulator {
class VlaProtocolError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};
struct VlaObservation {
    VlaAction arm_gripper = VlaAction::Zero();
    Eigen::Matrix<float, 16, 1> wheel_leg_joints = Eigen::Matrix<float, 16, 1>::Zero();
    Eigen::Matrix<float, 6, 1> arm_torque = Eigen::Matrix<float, 6, 1>::Zero();
    // 顺序为全局、腕部、前方，均为 224×224 RGB HWC。
    std::array<std::vector<uint8_t>, 3> images;
    double timestamp_ms = 0;
    int64_t control_tick = 0;
    std::string prompt;
};
struct VlaServerInfo {
    int action_horizon = 0;
    bool invert_action_gripper = false;
    std::string prompt;
};
struct VlaActionResponse {
    std::vector<VlaAction> actions;
    double server_infer_ms = 0.0;
};
std::vector<uint8_t> EncodeVlaObservation(const VlaObservation& observation);
VlaServerInfo DecodeVlaMetadata(const std::vector<uint8_t>& payload,
                                int action_code, const std::string& prompt);
VlaActionResponse DecodeVlaActions(const std::vector<uint8_t>& payload,
                                   const VlaServerInfo& server);
}  // namespace manipulator
