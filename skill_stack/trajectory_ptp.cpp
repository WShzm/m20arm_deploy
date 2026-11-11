#include "trajectory_ptp.h"

namespace cm1_skill {


// TrajectoryPTP::TrajectoryPTP(ArmType arm_type) : logger_(std::string(magic_enum::enum_name(arm_type))) {
TrajectoryPTP::TrajectoryPTP(ArmType arm_type) {
  module_name_ = "TrajectoryPTPModule";
  joint_max_vel_ = 0.4;  // Radian per second
  joint_max_acc_ = 0.2;  // Radian per second squared
  joint_pos_start_.setZero();
  joint_pos_final_.setZero();
  joint_plan_.setZero();
}

TrajectoryPTP::~TrajectoryPTP() {}

bool TrajectoryPTP::Plan(MoveCommand cmd1, MoveCommand cmd2) {
  joint_pos_start_ = cmd1.joint_pos_cmd;
  joint_pos_final_ = cmd2.joint_pos_cmd;
  int leading_joint = -1;
  double max_duration = -1.0;
  for (size_t i = 0; i < joint_pos_start_.rows(); i++) {
    velocity_profiles_[i].SetMax(joint_max_vel_, joint_max_acc_);
    velocity_profiles_[i].SetProfile(joint_pos_start_(i), joint_pos_final_(i));
    if (velocity_profiles_[i].Duration() > max_duration) {
      max_duration = velocity_profiles_[i].Duration();
      leading_joint = i;
    }
  }
  for (size_t i = 0; i < joint_pos_start_.rows(); i++) {
    if (i != leading_joint) {
      velocity_profiles_[i].SetProfileDuration(joint_pos_start_(i), joint_pos_final_(i), max_duration);
      // SetProfileDuration() returns void and silently keeps the fastest profile if max_duration is infeasible,
      // so success must be verified by comparing the resulting Duration() against the requested value.
      const double synchronized_duration = velocity_profiles_[i].Duration();
      if (!std::isfinite(synchronized_duration) || std::abs(synchronized_duration - max_duration) > kDurationTolerance) {
        std::cerr << "Trajectory Generator PTP Plan Can not synchronize velocity profile of axis " << i << " with leading axis " << leading_joint
                  << ": expected duration " << max_duration << ", actual duration " << synchronized_duration << std::endl;
        return false;
      }
    }
  }
  t_traj_ = max_duration;
  // logger_.info(module_name_ + " | Plan");
  // logger_.info(std::string(CHAR_NUM, ' ') + "Move Command 1: " + vector7ToString(cmd1.joint_pos_cmd));
  // logger_.info(std::string(CHAR_NUM, ' ') + "Move Command 2: " + vector7ToString(cmd2.joint_pos_cmd));
  // logger_.info(std::string(CHAR_NUM, ' ') + "Leading Joint: " + std::to_string(leading_joint));
  // logger_.info(std::string(CHAR_NUM, ' ') + "Max Duration: " + std::to_string(max_duration));
  return true;
}

bool TrajectoryPTP::Run(double t) {
  if (t > t_traj_ + t_tail_) {
    return true;
  }
  if (t < t_traj_) {
    for (size_t i = 0; i < joint_pos_start_.rows(); i++) {
      joint_plan_(0, i) = velocity_profiles_[i].Pos(t);
      joint_plan_(1, i) = velocity_profiles_[i].Vel(t);
      joint_plan_(2, i) = velocity_profiles_[i].Acc(t);
    }
  }
  if (t >= t_traj_ && t <= t_traj_ + t_tail_) {
    joint_plan_.row(0) = joint_pos_final_.transpose();
    joint_plan_.row(1).setZero();
    joint_plan_.row(2).setZero();
  }
  return false;
}

void TrajectoryPTP::Reset() {
  t_traj_ = 0.0;
  joint_pos_start_.setZero();
  joint_pos_final_.setZero();
  joint_plan_.setZero();
  velocity_profiles_.fill(KDL::VelocityProfile_Trap());
}

Eigen::Matrix<float, 3, 7> TrajectoryPTP::Get() { return joint_plan_; }
}  // namespace cm1_skill
