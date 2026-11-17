#pragma once
#include "vla_chunk_executor.hpp"
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>

namespace manipulator {
struct VlaControlConfig {
    float velocity_limit = 1.25f;
    float acceleration_limit = 1.70f;
    float gripper_velocity_limit = 0.8f;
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
    std::string error;
};

class VlaActionController {
private:
    VlaChunkExecutor executor_;
    types::VecXf lower_, upper_;
    VlaAction reference_ = VlaAction::Zero();
    VlaAction velocity_ = VlaAction::Zero();
    VlaControlConfig config_;
    double last_update_time_ = 0;
    std::string fault_;
public:
    VlaActionController(const types::VecXf& lower, const types::VecXf& upper, double step_timeout_s)
        : executor_(lower, upper, step_timeout_s), lower_(lower), upper_(upper) {
        if (config_.gripper_open < lower[6] || config_.gripper_open > upper[6] ||
            config_.gripper_closed < lower[6] || config_.gripper_closed > upper[6])
            throw std::invalid_argument("VLA 夹爪限位配置无效");
    }
    void BeginSession(uint64_t id, double now, const Eigen::Ref<const VlaAction>& measured) {
        executor_.ResetPlan(id, now, NormalizeAction(measured));
        ResetReference(measured);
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
    VlaControlResult Update(double now, const Eigen::Ref<const VlaAction>& measured, const std::optional<VlaChunk>& chunk) {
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
            result = Step(execution.action, measured, dt);
        } else {
            ResetReference(measured);
        }
        result.chunk_received = execution.chunk_received;
        result.chunk_accepted = execution.chunk_accepted;
        if (result.error.empty()) result.error = execution.error;
        return result;
    }
private:
    void ResetReference(const Eigen::Ref<const VlaAction>& measured) {
        reference_ = measured;
        velocity_.setZero();
        fault_.clear();
    }
    // 限速、限加速度、限位，转换夹爪物理位置。
    VlaControlResult Step(const VlaAction& target, const Eigen::Ref<const VlaAction>& measured, float dt) {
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
        // 夹爪单独处理：1 开、0 关映射为物理弧度，再限速、限位。
        // 夹爪不施加加速度约束或跟踪误差检查。
        const float gripper = config_.gripper_closed + std::clamp(target[6], 0.f, 1.f) * (config_.gripper_open - config_.gripper_closed);
        const float step = std::clamp(gripper - reference_[6], -config_.gripper_velocity_limit * dt, config_.gripper_velocity_limit * dt);
        reference_[6] = std::clamp(reference_[6] + step, lower_[6], upper_[6]);
        velocity_[6] = step / dt;
        result.position = reference_;
        result.velocity = velocity_;
        result.status = VlaControlStatus::kReady;
        return result;
    }
};
}  // namespace manipulator
