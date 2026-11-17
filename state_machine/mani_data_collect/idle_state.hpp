#ifndef IDLE_STATE_HPP_
#define IDLE_STATE_HPP_

#include "state_base.h"
#include "arm_control.h"
#include <iostream>
#include <memory>
#include <string>

namespace manipulator {
class IdleState : public StateBase {
private:
    VecXf joint_pos_, joint_vel_, joint_tau_;
    MatXf joint_cmd_;
    std::shared_ptr<ArmControl> arm_ptr_;
    float last_print_time_ = 0.f;

public:
    IdleState(const RobotName &robot_name, const std::string &state_name, std::shared_ptr<ControllerData> data_ptr)
    : StateBase(robot_name, state_name, data_ptr) {
        joint_cmd_ = MatXf::Zero(7, 5);
        arm_ptr_ = std::make_shared<ArmControl>();
    }

    ~IdleState() {}

    void OnEnter() {
        StateBase::msfb_.UpdateCurrentState(RobotMotionState::WaitingForStand);
        last_print_time_ = ri_ptr_->GetInterfaceTimeStamp();
    }

    void OnExit() {}

    void Run() {
        joint_pos_ = ri_ptr_->GetJointPosition();
        joint_vel_ = ri_ptr_->GetJointVelocity();
        joint_tau_ = ri_ptr_->GetJointTorque();

        arm_ptr_->Update(joint_pos_.segment(0, 6), joint_vel_.segment(0, 6));
        Eigen::Matrix<float, 6, 1> six_dof_tor = arm_ptr_->GetTorPlan();
        six_dof_tor(2) *= 1.05f;
        joint_cmd_.col(4).segment(0, 6) = six_dof_tor;

        ri_ptr_->SetJointCommand(joint_cmd_);

        const float now = ri_ptr_->GetInterfaceTimeStamp();
        if (now - last_print_time_ >= 1.f) {
            last_print_time_ = now;
            std::cout << "[Idle] pos: " << joint_pos_.transpose() << std::endl;
            std::cout << "[Idle] vel: " << joint_vel_.transpose() << std::endl;
            std::cout << "[Idle] tau: " << joint_tau_.transpose() << std::endl;
        }
    }

    bool LoseControlJudge() { return false; }

    StateName GetNextStateName() {
        if (uc_ptr_->GetUserCommand()->safe_control_mode != 0) {
            return StateName::kJointDamping;
        }
        if(uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::JointDamping)){
            return StateName::kJointDamping;
        }else if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::ChunkControl)) {
            return StateName::kChunkControl;
        }else if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::Reset)) {
            return StateName::kReset;
        }
        return StateName::kIdle;
    }
};
};  // namespace manipulator

#endif  // IDLE_STATE_HPP_
