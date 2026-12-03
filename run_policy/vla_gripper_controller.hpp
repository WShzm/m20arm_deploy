#pragma once

#include <algorithm>
#include <cmath>
#include <iostream>

namespace manipulator {

struct VlaGripperConfig {
    float open_position = -1.1868f;
    float closed_position = 0.f;
    float nominal_kp = 1.5f;
    float nominal_kd = 0.08f;
};

struct VlaGripperCommand {
    float position = 0.f;
    float velocity = 0.f;
    float kp = 0.f;
    float kd = 0.f;
    float feedforward_torque = 0.f;
    bool contact_hold = false;
};

// Matches the gripper controller used while collecting the reference
// demonstrations. The policy target is continuous; contact and release are
// therefore inferred from target direction, measured motion and measured torque.
class VlaDatasetMatchedGripperController {
public:
    explicit VlaDatasetMatchedGripperController(VlaGripperConfig config)
        : config_(config) {}

    void Reset(float measured_position, float measured_torque, bool feedback_valid) {
        feedback_valid_ = feedback_valid;
        const float position = std::isfinite(measured_position) ? measured_position : 0.f;
        command_.position = feedback_valid_ ? ClampPosition(position) : position;
        command_.velocity = 0.f;
        command_.feedforward_torque = 0.f;
        command_.kp = feedback_valid_ ? config_.nominal_kp : 0.f;
        command_.kd = feedback_valid_ ? config_.nominal_kd : 0.f;
        command_.contact_hold = false;
        hold_position_ = command_.position;
        hold_contact_position_ = command_.position;
        hold_effort_target_ = 0.f;
        hold_feedforward_torque_ = 0.f;
        contact_candidate_time_ = 0.f;
        close_progress_position_ = command_.position;
        open_request_active_ = Normalize(command_.position) >= 0.5f;
        open_stall_ = false;
        open_stall_position_ = command_.position;
        open_stall_candidate_time_ = 0.f;
        open_progress_position_ = command_.position;
        filtered_torque_ = std::isfinite(measured_torque) ? measured_torque : 0.f;
    }

    VlaGripperCommand Update(float target_position, float measured_position,
                             float measured_velocity, float measured_torque,
                             float dt) {
        constexpr float kCloseVelocityMax = 3.0f;
        constexpr float kOpenVelocityMax = 5.0f;
        constexpr float kCloseFeedforward = 0.6f;
        constexpr float kFeedforwardMax = 0.8f;
        constexpr float kCloseTorqueLimit = 8.0f;
        constexpr float kOpenTorqueLimit = 6.0f;
        constexpr float kMotionDeadband = 0.005f;
        constexpr float kContactMaxVelocity = 0.30f;
        constexpr float kContactConfirmTime = 0.08f;
        constexpr float kContactFilterTime = 0.03f;
        constexpr float kContactMinCloseTravel = 0.08f;
        constexpr float kContactMinTrackingError = 0.03f;
        constexpr float kContactProgressEpsilon = 0.01f;
        constexpr float kContactMinFilteredTorque = 1.5f;
        constexpr float kHoldReleaseMargin = 0.03f;
        constexpr float kHoldEffort = 8.0f;
        constexpr float kHoldInitialPreload = 0.06f;
        constexpr float kHoldCloseReferenceRate = 0.30f;
        constexpr float kHoldMaxExtraCloseTravel = 0.15f;
        constexpr float kHoldRegraspOpenTravel = 0.03f;
        constexpr float kHoldForceRampRate = 30.0f;
        constexpr float kHoldKd = 1.0f;
        constexpr float kOpenStallTorqueThreshold = 5.0f;
        constexpr float kOpenProgressEpsilon = 0.01f;
        constexpr float kOpenStallConfirmTime = 0.25f;
        constexpr float kOpenStallKd = 1.5f;

        if (!feedback_valid_ || !std::isfinite(measured_position) ||
            !std::isfinite(measured_velocity) || !std::isfinite(measured_torque) ||
            !std::isfinite(target_position)) {
            if (std::isfinite(measured_position)) command_.position = measured_position;
            command_.velocity = 0.f;
            command_.feedforward_torque = 0.f;
            command_.kp = 0.f;
            command_.kd = 0.f;
            command_.contact_hold = false;
            return command_;
        }

        dt = std::clamp(dt, 1.0e-3f, 0.02f);
        const float position = ClampPosition(measured_position);
        const float close_direction = CloseDirection();
        const float raw_target = ClampPosition(target_position);
        const float directional_error = close_direction * (raw_target - position);
        const bool closing_requested = directional_error > kMotionDeadband;
        const bool opening_requested = directional_error < -kMotionDeadband;
        const bool opening_started = opening_requested && !open_request_active_;
        const bool closing_started = closing_requested && open_request_active_;
        if (opening_requested) open_request_active_ = true;
        else if (closing_requested) open_request_active_ = false;

        const float filter_alpha = dt / (kContactFilterTime + dt);
        filtered_torque_ += filter_alpha * (measured_torque - filtered_torque_);
        const float filtered_torque_magnitude = std::abs(filtered_torque_);

        auto limit_effort = [&](float command_position, float command_velocity,
                                float& kp, float& kd, float feedforward) {
            const float pd_effort = kp * (command_position - position) +
                                    kd * (command_velocity - measured_velocity);
            const float predicted_effort = pd_effort + feedforward;
            const float directional_effort = std::clamp(
                close_direction * predicted_effort, -kOpenTorqueLimit,
                kCloseTorqueLimit);
            const float limited_effort = close_direction * directional_effort;
            if (std::abs(limited_effort - predicted_effort) > 1.0e-4f &&
                std::abs(pd_effort) > 1.0e-4f) {
                const float gain_scale = std::clamp(
                    (limited_effort - feedforward) / pd_effort, 0.f, 1.f);
                kp *= gain_scale;
                kd *= gain_scale;
            }
        };

        if (command_.contact_hold) {
            const bool release_requested =
                close_direction * (raw_target - hold_contact_position_) <
                -kHoldReleaseMargin;
            if (release_requested) {
                command_.contact_hold = false;
                hold_effort_target_ = 0.f;
                hold_feedforward_torque_ = 0.f;
                contact_candidate_time_ = 0.f;
                close_progress_position_ = position;
                std::cout << "[VLA GRIPPER] release requested, leave contact hold.\n";
            }
        }

        if (!command_.contact_hold && opening_requested) {
            hold_effort_target_ = 0.f;
            hold_feedforward_torque_ = 0.f;
            contact_candidate_time_ = 0.f;
            close_progress_position_ = position;
            if (opening_started) {
                open_stall_ = false;
                open_stall_candidate_time_ = 0.f;
                open_progress_position_ = position;
            }
        } else if (!command_.contact_hold && closing_started) {
            hold_effort_target_ = 0.f;
            hold_feedforward_torque_ = 0.f;
            contact_candidate_time_ = 0.f;
            close_progress_position_ = position;
            open_stall_ = false;
            open_stall_candidate_time_ = 0.f;
            open_progress_position_ = position;
        }

        const float close_travel_from_open =
            close_direction * (position - config_.open_position);
        const float close_tracking_error = close_direction * (raw_target - position);
        if (!command_.contact_hold && closing_requested) {
            const float close_progress =
                close_direction * (position - close_progress_position_);
            if (close_progress >= kContactProgressEpsilon) {
                close_progress_position_ = position;
                contact_candidate_time_ = 0.f;
            } else if (close_travel_from_open > kContactMinCloseTravel &&
                       close_tracking_error > kContactMinTrackingError &&
                       std::abs(measured_velocity) < kContactMaxVelocity &&
                       filtered_torque_magnitude >= kContactMinFilteredTorque) {
                contact_candidate_time_ += dt;
            } else {
                contact_candidate_time_ = 0.f;
            }
        } else if (!command_.contact_hold) {
            contact_candidate_time_ = 0.f;
            close_progress_position_ = position;
        }

        if (!command_.contact_hold &&
            contact_candidate_time_ >= kContactConfirmTime) {
            command_.contact_hold = true;
            hold_contact_position_ = position;
            hold_position_ = ClampPosition(
                position + close_direction * kHoldInitialPreload);
            hold_effort_target_ = kHoldEffort;
            hold_feedforward_torque_ = 0.f;
            contact_candidate_time_ = 0.f;
            close_progress_position_ = position;
            std::cout << "[VLA GRIPPER] contact confirmed, torque="
                      << measured_torque << ", filtered_abs_torque="
                      << filtered_torque_magnitude << ", hold_position="
                      << hold_position_ << ".\n";
        }

        if (command_.contact_hold) {
            const float hold_travel =
                close_direction * (hold_position_ - hold_contact_position_);
            const float open_drift =
                -close_direction * (position - hold_contact_position_);
            if (open_drift > kHoldRegraspOpenTravel &&
                hold_travel < kHoldMaxExtraCloseTravel) {
                hold_position_ = ClampPosition(
                    hold_position_ + close_direction * kHoldCloseReferenceRate * dt);
            }
            const float limited_hold_travel = std::clamp(
                close_direction * (hold_position_ - hold_contact_position_), 0.f,
                kHoldMaxExtraCloseTravel);
            hold_position_ = ClampPosition(
                hold_contact_position_ + close_direction * limited_hold_travel);
            command_.position = hold_position_;
            command_.velocity = 0.f;
            command_.kp = config_.nominal_kp;
            command_.kd = kHoldKd;
            const float target_feedforward =
                close_direction * hold_effort_target_;
            const float max_feedforward_step = kHoldForceRampRate * dt;
            hold_feedforward_torque_ += std::clamp(
                target_feedforward - hold_feedforward_torque_,
                -max_feedforward_step, max_feedforward_step);
            command_.feedforward_torque = hold_feedforward_torque_;
            limit_effort(command_.position, command_.velocity, command_.kp,
                         command_.kd, command_.feedforward_torque);
            return command_;
        }

        float target = raw_target;
        const bool opening_motion =
            opening_requested && !open_stall_ &&
            close_direction * (target - position) < -kHoldReleaseMargin;
        if (!opening_motion) {
            open_stall_candidate_time_ = 0.f;
            open_progress_position_ = position;
        } else {
            const float open_progress =
                -close_direction * (position - open_progress_position_);
            if (open_progress >= kOpenProgressEpsilon) {
                open_progress_position_ = position;
                open_stall_candidate_time_ = 0.f;
            } else if (filtered_torque_magnitude > kOpenStallTorqueThreshold) {
                open_stall_candidate_time_ += dt;
            } else {
                open_stall_candidate_time_ = 0.f;
            }
        }

        if (!open_stall_ &&
            open_stall_candidate_time_ >= kOpenStallConfirmTime) {
            open_stall_ = true;
            open_stall_position_ = position;
            open_stall_candidate_time_ = 0.f;
            target = open_stall_position_;
            command_.position = open_stall_position_;
            command_.velocity = 0.f;
            std::cout << "[VLA GRIPPER] opening made no progress, torque="
                      << measured_torque << ", unload at position="
                      << open_stall_position_ << ".\n";
        }

        if (open_stall_) {
            if (closing_requested &&
                close_direction * (raw_target - open_stall_position_) >
                    kHoldReleaseMargin) {
                open_stall_ = false;
                open_stall_candidate_time_ = 0.f;
                open_progress_position_ = position;
                target = raw_target;
                std::cout << "[VLA GRIPPER] close retry requested, clear open stall.\n";
            } else {
                command_.position = open_stall_position_;
                command_.velocity = 0.f;
                command_.kp = 0.f;
                command_.kd = kOpenStallKd;
                command_.feedforward_torque = 0.f;
                return command_;
            }
        }

        const float previous_position = command_.position;
        const bool target_closing = IsClosing(target, command_.position);
        const float velocity_limit = target_closing ? kCloseVelocityMax
                                                    : kOpenVelocityMax;
        const float max_step = std::max(1.0e-6f, velocity_limit * dt);
        const float delta = std::clamp(
            target - command_.position, -max_step, max_step);
        command_.position = ClampPosition(command_.position + delta);
        command_.velocity = std::clamp(
            (command_.position - previous_position) / std::max(dt, 1.0e-3f),
            -velocity_limit, velocity_limit);
        command_.kp = config_.nominal_kp;
        command_.kd = config_.nominal_kd;
        command_.feedforward_torque =
            IsClosing(command_.position, position)
                ? close_direction * kCloseFeedforward
                : 0.f;
        command_.feedforward_torque = std::clamp(
            command_.feedforward_torque, -kFeedforwardMax, kFeedforwardMax);
        limit_effort(command_.position, command_.velocity, command_.kp,
                     command_.kd, command_.feedforward_torque);
        return command_;
    }

    const VlaGripperCommand& command() const { return command_; }

private:
    float LowerLimit() const {
        return std::min(config_.open_position, config_.closed_position);
    }
    float UpperLimit() const {
        return std::max(config_.open_position, config_.closed_position);
    }
    float ClampPosition(float value) const {
        return std::clamp(value, LowerLimit(), UpperLimit());
    }
    float CloseDirection() const {
        return config_.closed_position >= config_.open_position ? 1.f : -1.f;
    }
    float Normalize(float value) const {
        const float range = config_.open_position - config_.closed_position;
        return std::abs(range) > 1.0e-6f
                   ? std::clamp((value - config_.closed_position) / range, 0.f, 1.f)
                   : 0.f;
    }
    bool IsClosing(float target, float current) const {
        constexpr float kDeadband = 0.005f;
        return CloseDirection() *
                   (ClampPosition(target) - ClampPosition(current)) >
               kDeadband;
    }

    VlaGripperConfig config_;
    VlaGripperCommand command_;
    bool feedback_valid_ = false;
    bool open_request_active_ = false;
    bool open_stall_ = false;
    float hold_position_ = 0.f;
    float hold_contact_position_ = 0.f;
    float hold_effort_target_ = 0.f;
    float hold_feedforward_torque_ = 0.f;
    float contact_candidate_time_ = 0.f;
    float close_progress_position_ = 0.f;
    float open_stall_position_ = 0.f;
    float open_stall_candidate_time_ = 0.f;
    float open_progress_position_ = 0.f;
    float filtered_torque_ = 0.f;
};

}  // namespace manipulator
