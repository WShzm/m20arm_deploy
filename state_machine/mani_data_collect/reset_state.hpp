#ifndef RESET_STATE_HPP_
#define RESET_STATE_HPP_

#include "state_base.h"
#include "arm_control.h"
#include <chrono>

namespace manipulator {
class ResetState : public StateBase {
private:
    std::chrono::steady_clock::time_point enter_time_;
    float init_duration_;
    float run_time_;  // kept for cubic spline (uses ri_ts_)
    float state_enter_time_;  // kept but unused for timing
    float hold_duration_;

    VecXf kp_, kd_, joint_pos_, joint_vel_, joint_pos_init_, joint_vel_init_, joint_pos_goal_;
    MatXf joint_cmd_;
    std::shared_ptr<ArmControl> arm_ptr_;

    static constexpr float kResetGripperCloseKp = 1.0f;
    static constexpr float kResetGripperCloseKd = 0.05f;
    static constexpr float kResetGripperClosedPos = 0.0f;

public:
    ResetState(const RobotName& robot_name, const std::string& state_name, std::shared_ptr<ControllerData> data_ptr)
    : StateBase(robot_name, state_name, data_ptr) {
        init_duration_ = 2.5;
        hold_duration_ = 0.25f;
        kp_ = VecXf::Zero(7);
        kd_ = VecXf::Zero(7);
        kp_ = 0.6f * cp_ptr_->arm_kp;
        kd_ = 0.8f * cp_ptr_->arm_kd;
        kp_(6) = 0.f;
        kd_(6) = 0.f;
        joint_pos_goal_ = VecXf::Zero(7);
        // joint_pos_goal_(1) = -35./57.3;
        joint_cmd_ = MatXf::Zero(7, 5);
        joint_cmd_.col(0) = kp_;
        joint_cmd_.col(2) = kd_;
        arm_ptr_ = std::make_shared<ArmControl>();
    }

    ~ResetState() {}

    void OnEnter() {
        GetProprioceptiveData();
        RecordProprioceptiveData();
        enter_time_ = std::chrono::steady_clock::now();
        // 消费进入命令：uc_ptr_->Start() 的 memset 会将 target_mode 置0（WaitingForStand）切回 Idle。
        if (uc_ptr_ && uc_ptr_->GetUserCommand()) {
            uc_ptr_->GetUserCommand()->target_mode = uint8_t(RobotMotionState::Reset);
        }
        StateBase::msfb_.UpdateCurrentState(RobotMotionState::Reset);
    };

    void OnExit() {}

    void Run() {
        GetProprioceptiveData();
        VecXf joint_pos_plan = joint_pos_;
        VecXf joint_vel_plan = VecXf::Zero(7);
        VecXf joint_tor_plan = VecXf::Zero(7);
        if (arm_ptr_ && joint_pos_.rows() >= 7 && joint_vel_.rows() >= 7) {
            arm_ptr_->Update(joint_pos_.segment(0, 6), joint_vel_.segment(0, 6));
            joint_tor_plan.segment(0, 6) = arm_ptr_->GetTorPlan();
        }

        float t = float(std::chrono::duration<double>(std::chrono::steady_clock::now() - enter_time_).count());
        if (t <= hold_duration_) {
            joint_pos_plan = joint_pos_init_;
            joint_vel_plan.setZero();
        } else if (t <= hold_duration_ + init_duration_) {
            const float rt = std::clamp(t - hold_duration_, 0.0f, init_duration_);
            for (int i = 0; i < 7; ++i) {
                joint_pos_plan(i) = GetCubicSplinePos(joint_pos_init_(i), 0., joint_pos_goal_(i), 0, rt, init_duration_);
                joint_vel_plan(i) = GetCubicSplineVel(joint_pos_init_(i), 0., joint_pos_goal_(i), 0, rt, init_duration_);
            }
        } else {
            joint_pos_plan = joint_pos_goal_;
            joint_vel_plan.setZero();
        }
        const bool arm_retract_done = t > hold_duration_ + init_duration_;
        joint_pos_plan(6) = arm_retract_done ? kResetGripperClosedPos : joint_pos_(6);
        joint_vel_plan(6) = 0.f;
        joint_tor_plan(6) = 0.f;
        joint_cmd_.col(0) = kp_;
        joint_cmd_.col(1) = joint_pos_plan;
        joint_cmd_.col(2) = kd_;
        joint_cmd_.col(3) = joint_vel_plan;
        joint_cmd_.col(4) = joint_tor_plan;
        if (arm_retract_done) {
            joint_cmd_(6, 0) = kResetGripperCloseKp;
            joint_cmd_(6, 2) = kResetGripperCloseKd;
        } else {
            joint_cmd_(6, 0) = 0.f;
            joint_cmd_(6, 2) = 0.f;
        }
        // std::cout << "Joint CMD:\n" << joint_cmd_.transpose() << std::endl;
        ri_ptr_->SetJointCommand(joint_cmd_);
    }

    bool LoseControlJudge() {
        if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::JointDamping)) {
            return true;
        }
        return false;
    }

    StateName GetNextStateName() {
        if (uc_ptr_->GetUserCommand()->safe_control_mode != 0) {
            return StateName::kJointDamping;
        }
        double elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - enter_time_).count();
        // if (elapsed < hold_duration_ + init_duration_ + 1.0) {
        //  return StateName::kReset;
        // }
        // return StateName::kIdle;
        const uint8_t mode = uc_ptr_->GetUserCommand()->target_mode;
        if (mode == uint8_t(RobotMotionState::StandingUp)) return StateName::kStandUp;
        if (mode == uint8_t(RobotMotionState::WaitingForStand)) return StateName::kIdle;
        return StateName::kReset;

    }

private:
    void GetProprioceptiveData() {
        run_time_ = ri_ptr_->GetInterfaceTimeStamp();
        joint_pos_ = ri_ptr_->GetJointPosition();
        joint_vel_ = ri_ptr_->GetJointVelocity();
    }

    void RecordProprioceptiveData() {
        state_enter_time_ = run_time_;
        joint_pos_init_ = joint_pos_;
        joint_vel_init_ = joint_vel_;
    }
};

};  // namespace manipulator

#endif  // RESET_STATE_HPP_
