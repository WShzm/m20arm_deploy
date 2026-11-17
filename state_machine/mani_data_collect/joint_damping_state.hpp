#ifndef JOINT_DAMPING_STATE_HPP_
#define JOINT_DAMPING_STATE_HPP_

#include "state_base.h"

namespace manipulator {
class JointDampingState : public StateBase {
private:
    float state_enter_time_, run_time_;
    VecXf kp_, kd_;
    MatXf joint_cmd_;

public:
    JointDampingState(const RobotName& robot_name, const std::string& state_name, std::shared_ptr<ControllerData> data_ptr)
    : StateBase(robot_name, state_name, data_ptr) {
        kd_ = VecXf::Zero(7);
        kd_ << cp_ptr_->arm_kd;
        joint_cmd_ = MatXf::Zero(7, 5);
        joint_cmd_.col(2) = kd_;
    }

    ~JointDampingState() {}

    void OnEnter() {
        run_time_ = ri_ptr_->GetInterfaceTimeStamp();
        state_enter_time_ = run_time_;
        msfb_.UpdateCurrentState(RobotMotionState::JointDamping);
    };

    void OnExit() {}

    void Run() {
        run_time_ = ri_ptr_->GetInterfaceTimeStamp();
        ri_ptr_->SetJointCommand(joint_cmd_);
    }

    bool LoseControlJudge() { return false; }

    StateName GetNextStateName() {
        if (run_time_ - state_enter_time_ < 3.) {
            return StateName::kJointDamping;
        }
        return StateName::kIdle;
    }
};
};  // namespace manipulator

#endif  // JOINT_DAMPING_STATE_HPP_
