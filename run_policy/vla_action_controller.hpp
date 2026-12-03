#pragma once
#include "vla_chunk_executor.hpp"
#include "vla_gripper_controller.hpp"
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>

namespace manipulator {
struct VlaControlConfig {
    float velocity_limit = 1.25f;
    float acceleration_limit = 1.70f;
    float gripper_open = -1.1868f, gripper_closed = 0.f;
};
enum class VlaControlStatus { 
    kWaiting,   // 暂时没有动作
    kReady,     // 已生成关节参考
    kFault      // 无法继续执行
};
struct VlaControlResult {
    VlaControlStatus status = VlaControlStatus::kWaiting;
    bool chunk_received = false;    // 本周期收到当前会话的响应
    bool chunk_accepted = false;    // 新 chunk 成功合并
    VlaAction position = VlaAction::Zero();
    VlaAction velocity = VlaAction::Zero();
    float gripper_kp = 0.f;
    float gripper_kd = 0.f;
    float gripper_feedforward_torque = 0.f;
    bool gripper_contact_hold = false;
    std::string error;
};

class VlaActionController {
private:
    VlaChunkExecutor executor_;
    types::VecXf lower_, upper_;
    VlaAction reference_ = VlaAction::Zero();
    VlaAction velocity_ = VlaAction::Zero();
    VlaControlConfig config_;
    VlaDatasetMatchedGripperController gripper_;
    float gripper_target_position_ = 0.f;
    double last_update_time_ = 0;
    std::string fault_;
public:
    VlaActionController(const types::VecXf& lower, const types::VecXf& upper,
                        double step_timeout_s, float gripper_open,
                        float gripper_closed, float gripper_kp, float gripper_kd)
        : executor_(lower, upper, step_timeout_s), lower_(lower), upper_(upper),
          gripper_(VlaGripperConfig{gripper_open, gripper_closed,
                                    gripper_kp, gripper_kd}) {
        config_.gripper_open = gripper_open;
        config_.gripper_closed = gripper_closed;
        if (config_.gripper_open < lower[6] || config_.gripper_open > upper[6] ||
            config_.gripper_closed < lower[6] || config_.gripper_closed > upper[6])
            throw std::invalid_argument("VLA 夹爪限位配置无效");
    }
    void BeginSession(uint64_t id, double now,
                      const Eigen::Ref<const VlaAction>& measured,
                      const Eigen::Ref<const VlaAction>& measured_torque,
                      bool gripper_feedback_valid) {
        executor_.ResetPlan(id, now, NormalizeAction(measured));
        ResetArmReference(measured);
        gripper_.Reset(measured[6], measured_torque[6], gripper_feedback_valid);
        gripper_target_position_ = measured[6];
        ApplyGripperCommand(gripper_.command(), reference_, velocity_);
        last_update_time_ = now;
    }
    void EndSession() { executor_.ClearPlan(); }
    bool NeedsChunk() const { return executor_.NeedsChunk(); }
    int64_t CurrentTick() const { return executor_.CurrentTick(); }
    VlaAction NormalizeAction(const Eigen::Ref<const VlaAction>& measured) const {
        VlaAction action = measured;
        action[6] = std::clamp((config_.gripper_closed - action[6]) / (config_.gripper_closed - config_.gripper_open), 0.f, 1.f);
        return action;
    }

    // chunk合并 插值 运动约束
    void ResetGripperFeedback(double now, float measured_position,
                              float measured_torque, bool feedback_valid) {
        gripper_.Reset(measured_position, measured_torque, feedback_valid);
        gripper_target_position_ = measured_position;
        last_update_time_ = now;
    }
    VlaGripperCommand UpdateGripperTarget(double now, float target_position,
                                           float measured_position,
                                           float measured_velocity,
                                           float measured_torque) {
        float dt = static_cast<float>(now - last_update_time_);
        last_update_time_ = now;
        if (!std::isfinite(dt) || dt <= 0.f) dt = 1.0e-3f;
        gripper_target_position_ = target_position;
        return gripper_.Update(target_position, measured_position,
                               measured_velocity, measured_torque, dt);
    }

    VlaControlResult Update(double now,
                            const Eigen::Ref<const VlaAction>& measured,
                            const Eigen::Ref<const VlaAction>& measured_velocity,
                            const Eigen::Ref<const VlaAction>& measured_torque,
                            const std::optional<VlaChunk>& chunk) {
        const float dt = static_cast<float>(now - last_update_time_);
        last_update_time_ = now;

        // 执行器负责具体 chunk 校验、合并、时间轴推进和插值
        const auto execution = executor_.Update(now, NormalizeAction(measured), chunk);

        VlaControlResult result;
        if (execution.fatal_error || execution.timed_out) {
            result.status = VlaControlStatus::kFault;
            result.error = execution.error.empty() ? "等待动作 chunk 超时" : execution.error;
        } else if (execution.has_action) {
            // 生成关节参考
            result = Step(execution.action, measured, measured_velocity,
                          measured_torque, dt);
        } else {
            ResetArmReference(measured);
            result.position = reference_;
            result.velocity = velocity_;
            const auto command = gripper_.Update(
                gripper_target_position_, measured[6], measured_velocity[6],
                measured_torque[6], dt);
            ApplyGripperCommand(command, result);
        }
        result.chunk_received = execution.chunk_received;
        result.chunk_accepted = execution.chunk_accepted;
        if (result.error.empty()) result.error = execution.error;
        return result;
    }
private:
    void ResetArmReference(const Eigen::Ref<const VlaAction>& measured) {
        reference_.head<6>() = measured.head<6>();
        velocity_.head<6>().setZero();
        fault_.clear();
    }
    static void ApplyGripperCommand(const VlaGripperCommand& command,
                                    VlaAction& position, VlaAction& velocity) {
        position[6] = command.position;
        velocity[6] = command.velocity;
    }
    static void ApplyGripperCommand(const VlaGripperCommand& command,
                                    VlaControlResult& result) {
        ApplyGripperCommand(command, result.position, result.velocity);
        result.gripper_kp = command.kp;
        result.gripper_kd = command.kd;
        result.gripper_feedforward_torque = command.feedforward_torque;
        result.gripper_contact_hold = command.contact_hold;
    }
    // 限速、限加速度、限位，转换夹爪物理位置。
    VlaControlResult Step(const VlaAction& target,
                          const Eigen::Ref<const VlaAction>& measured,
                          const Eigen::Ref<const VlaAction>& measured_velocity,
                          const Eigen::Ref<const VlaAction>& measured_torque,
                          float dt) {
        VlaControlResult result;
        result.status = VlaControlStatus::kFault;

        if (!std::isfinite(dt) || dt < 0.f || dt > 0.05f)
            fault_ = "控制周期异常：dt(秒)=" + std::to_string(dt) + " 允许范围=[0,0.05]";
        for (int j = 0; j < 7 && fault_.empty(); ++j) {
            if (!std::isfinite(target[j]) || !std::isfinite(measured[j]) || !std::isfinite(reference_[j]))
                fault_ = "动作数据包含非有限值：J" + std::to_string(j + 1) +
                    " 目标=" + std::to_string(target[j]) + " 实测=" + std::to_string(measured[j]) +
                    " 参考=" + std::to_string(reference_[j]);
        }
        if (!fault_.empty()) { 
            result.error = fault_; 
            return result; 
        }

        // 沿用原控制积分步长范围，长周期保护使用上面的原始 dt。
        dt = std::clamp(dt, 1.0e-3f, 0.02f);
        Eigen::Matrix<float, 6, 1> wanted;
        float max_speed = 0.f;
        for (size_t j = 0; j < 6; ++j) {
            // 目标先限位；距离相对于上一周期的命令参考计算。
            const float goal = std::clamp(target[j], lower_[j], upper_[j]);
            const float distance = goal - reference_[j];
            // 取单周期到达速度与制动速度 sqrt(2ad) 的较小值，并保留方向。
            wanted[j] = std::copysign(
                std::min(std::abs(distance) / dt, std::sqrt(2.f * config_.acceleration_limit * std::abs(distance))), 
                distance);
            max_speed = std::max(max_speed, std::abs(wanted[j]));
        }
        // 六关节统一缩放期望速度，保留关节间的速度比例。
        const float speed_scale = max_speed > config_.velocity_limit ? config_.velocity_limit / max_speed : 1.f;
        const Eigen::Matrix<float, 6, 1> delta = wanted * speed_scale - velocity_.head<6>();
        const float max_delta = delta.cwiseAbs().maxCoeff();
        // 每周期速度变化不超过 a_max * dt，统一缩放加减速变化量。
        const float accel_step = config_.acceleration_limit * dt;
        const float accel_scale = max_delta > accel_step ? accel_step / max_delta : 1.f;
        velocity_.head<6>() += delta * accel_scale;
        // 用受限速度积分，得到本周期的位置参考。
        for (int j = 0; j < 6; ++j) {
            const float goal = std::clamp(target[j], lower_[j], upper_[j]);
            const float distance = goal - reference_[j];
            const float step = velocity_[j] * dt;
            float next = reference_[j] + step;
            // 到达目标或积分碰到限位时截住参考，不因数值越界退出。
            if (step * distance >= 0.f && std::abs(step) >= std::abs(distance)) {
                next = goal;
                velocity_[j] = 0.f;
            }
            reference_[j] = std::clamp(next, lower_[j], upper_[j]);
            if (reference_[j] != next) velocity_[j] = 0.f;
        }
        // 夹爪使用与参考工程数据采集一致的接触/保持控制。
        const float gripper = config_.gripper_closed + std::clamp(target[6], 0.f, 1.f) * (config_.gripper_open - config_.gripper_closed);
        gripper_target_position_ = gripper;
        const auto gripper_command = gripper_.Update(
            gripper, measured[6], measured_velocity[6], measured_torque[6], dt);
        ApplyGripperCommand(gripper_command, reference_, velocity_);
        result.position = reference_;
        result.velocity = velocity_;
        ApplyGripperCommand(gripper_command, result);
        result.status = VlaControlStatus::kReady;
        return result;
    }
};
}  // namespace manipulator
