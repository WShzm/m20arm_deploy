#ifndef JOINT_DAMPING_STATE_HPP_
#define JOINT_DAMPING_STATE_HPP_

#include "state_base.h"

namespace manipulator {
class JointDampingState : public StateBase {
private:
    float time_record_, run_time_;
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
        time_record_ = run_time_;
        msfb_.UpdateCurrentState(RobotMotionState::JointDamping);
    };

    void OnExit() {}

    void Run() {
        run_time_ = ri_ptr_->GetInterfaceTimeStamp();
        ri_ptr_->SetJointCommand(joint_cmd_);
    }

    bool LoseControlJudge() { return false; }

    StateName GetNextStateName() {
        if(uc_ptr_->GetUserCommand()->safe_control_mode != 0){
            if (run_time_ - time_record_ >= 3.) {
                time_record_ = run_time_;
                uc_ptr_->GetUserCommand()->safe_control_mode = 0;
            }
            return StateName::kJointDamping;
        }else if(uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::JointDamping)){
            if(run_time_ - time_record_ > 4.){ //保持4s的软急停状态
                uc_ptr_->GetUserCommand()->target_mode = uint8_t(RobotMotionState::WaitingForStand);
                return StateName::kIdle;
            }
            return StateName::kJointDamping;
        }else{
            uc_ptr_->GetUserCommand()->target_mode = uint8_t(RobotMotionState::WaitingForStand);
            return StateName::kIdle;
        }
    }
};
};  // namespace manipulator

#endif  // JOINT_DAMPING_STATE_HPP_
