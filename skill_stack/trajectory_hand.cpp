#include "trajectory_hand.h"

namespace cm1_skill {


TrajectoryHand::TrajectoryHand() {
  t_tail_ = 0.;
  module_name_ = "TrajectoryHand";
  joint_max_vel_ = 0.5;   // Radian per second
  joint_max_acc_ = 0.25;  // Radian per second squared
  joint_pos_start_.setZero();
  joint_pos_final_.setZero();
  joint_plan_.setZero();
}

TrajectoryHand::~TrajectoryHand() {}

bool TrajectoryHand::Plan(MoveCommand cmd1, MoveCommand cmd2) {
  if (!std::isfinite(cmd1.hand_pos_cmd) || !std::isfinite(cmd2.hand_pos_cmd)) return false;
  velocity_profile_.clear();
  joint_pos_start_(0) = cmd1.hand_pos_cmd;
  joint_pos_final_(0) = cmd2.hand_pos_cmd;
  int leading_joint = -1;
  double max_duration = -1.0;
  for (size_t i = 0; i < joint_pos_start_.rows(); i++) {
    velocity_profile_.emplace_back(std::make_unique<KDL::VelocityProfile_Trap>(joint_max_vel_, joint_max_acc_));
    velocity_profile_.at(i)->SetProfile(joint_pos_start_(i), joint_pos_final_(i));
    if (velocity_profile_.at(i)->Duration() > max_duration) {
      max_duration = velocity_profile_.at(i)->Duration();
      leading_joint = i;
    }
  }
  for (size_t i = 0; i < joint_pos_start_.rows(); i++) {
    if (i != leading_joint && max_duration > 0.) {
      velocity_profile_.at(i)->SetProfileDuration(joint_pos_start_(i), joint_pos_final_(i), max_duration);
      if (0) {
        std::cerr << "Trajectory Generator PTP Plan Can not synchronize velocity profile of axis " << i << " with leading axis " << leading_joint;
        return false;
      }
    }
  }
  t_traj_ = max_duration;
  return true;
}

bool TrajectoryHand::Run(double t) {
  if (t >= t_traj_) {
    joint_plan_.setZero();
    joint_plan_(0, 0) = joint_pos_final_(0);
    return true;
  }
  t = std::max(0., t);
  for (size_t i = 0; i < joint_pos_start_.rows(); i++) {
    joint_plan_(0, i) = velocity_profile_.at(i)->Pos(t);
    joint_plan_(1, i) = velocity_profile_.at(i)->Vel(t);
    joint_plan_(2, i) = velocity_profile_.at(i)->Acc(t);
  }
  return false;
}

void TrajectoryHand::Reset() {
  velocity_profile_.clear();
  t_traj_ = 0.;
  joint_pos_start_.setZero();
  joint_pos_final_.setZero();
  joint_plan_.setZero();
}

Eigen::Matrix<float, 3, 7> TrajectoryHand::Get() {
  Eigen::Matrix<float, 3, 7> output = Eigen::Matrix<float, 3, 7>::Zero();
  output.leftCols<1>() = joint_plan_;
  return output;
}

}  // namespace cm1_skill
