#include "hand_control.h"

namespace cm1_skill {


HandControl::HandControl(HandType hand_type) : logger_("Manipulation") {
  module_name_ = "HandControl";
  if (hand_type != HandType::GRIPPER)
    throw std::invalid_argument("CM1 HandControl supports the single-DOF gripper only");
  dof_num_ = 1;
  gripper_cmd_ = false;
  status_ = Status::Idle;
  q_ = Eigen::Matrix<float, -1, 1>::Zero(dof_num_);
  dq_ = Eigen::Matrix<float, -1, 1>::Zero(dof_num_);
  tor_ = Eigen::Matrix<float, -1, 1>::Zero(dof_num_);
  joint_pos_plan_ = Eigen::Matrix<float, -1, 1>::Zero(dof_num_);
  joint_vel_plan_ = Eigen::Matrix<float, -1, 1>::Zero(dof_num_);
  joint_pos_goal_ = Eigen::Matrix<float, -1, 1>::Zero(dof_num_);

  joint_pos_min_ = Eigen::Matrix<float, -1, 1>::Zero(dof_num_);
  joint_pos_max_ = Eigen::Matrix<float, -1, 1>::Zero(dof_num_);
  joint_vel_max_ = Eigen::Matrix<float, -1, 1>::Zero(dof_num_);
  joint_tor_max_ = Eigen::Matrix<float, -1, 1>::Zero(dof_num_);

  joint_pos_min_ << -1.1868f;
  joint_pos_max_ << 0.f;
  joint_vel_max_ << 0.5f;  // rad/s, CM1 J7
  joint_tor_max_ << 8.f;  // N*m, matching the CM1 simulation actuator
  joint_cmd_ = Eigen::Matrix<float, 3, -1>::Zero(3, dof_num_);
  q_(0) = 0.;
  // q_(0) = 0.82;
  joint_cmd_.row(0) = q_;
}

HandControl::~HandControl() {}

void HandControl::Update(Eigen::Matrix<float, -1, 1> q, Eigen::Matrix<float, -1, 1> dq) {
  if (q.size() != 1 || dq.size() != 1 || !q.allFinite() || !dq.allFinite())
    throw std::invalid_argument("CM1 gripper feedback must contain J7 only");
  q_ = q;
  dq_ = dq;
}

bool HandControl::Run(Eigen::Matrix<float, 3, -1> joint_plan) {
  if (joint_plan.cols() != 1 || !joint_plan.allFinite()) { status_ = Status::Error; return false; }
  joint_cmd_(0, 0) = CheckJointPos(0, joint_plan(0, 0));
  joint_cmd_(1, 0) = CheckJointVel(0, joint_plan(1, 0));
  // The third trajectory row is acceleration, not feed-forward torque.
  joint_cmd_(2, 0) = 0.f;
  status_ = Status::Work;
  return true;
}

void HandControl::Reset() {
  gripper_cmd_ = false;
  q_.setZero();
  dq_.setZero();
  joint_pos_plan_.setZero();
  joint_vel_plan_.setZero();
  joint_pos_goal_.setZero();
  joint_cmd_.setZero();
}

bool HandControl::Check() {
  float pos_threshold = 0.5;
  float tor_threshold = 10.;
  logger_.info(module_name_ + " | Check");
  logger_.info(std::string(SPACE_CHAR_NUM, ' ') + "Gripper Pos: " + std::to_string(q_(0)) + " , Tor: " + std::to_string(tor_(0)));
  if (q_(0) > pos_threshold && tor_(0) > tor_threshold) {
    logger_.info(module_name_ + " | Check");
    logger_.info(std::string(SPACE_CHAR_NUM, ' ') + "With Object Gripped");
    return true;
  }
  logger_.info(module_name_ + " | Check");
  logger_.info(std::string(SPACE_CHAR_NUM, ' ') + "No Object Gripped");
  return false;
}

Status HandControl::GetStatus() { return status_; }

Eigen::Matrix<float, 3, -1> HandControl::Get() { return joint_cmd_; }

float HandControl::GetPos() { return q_(0); }

float HandControl::GetTor() { return tor_(0); }

float HandControl::CheckJointPos(int index, float value) {
  if (value < joint_pos_min_(index)) {
    return joint_pos_min_(index);
  }
  if (value > joint_pos_max_(index)) {
    return joint_pos_max_(index);
  }
  return value;
}

float HandControl::CheckJointVel(int index, float value) {
  if (value < -joint_vel_max_(index)) {
    std::cout << "Joint " << index << " Exceeding! Vel: " << value << " | " << -joint_vel_max_(index) << std::endl;
    return -joint_vel_max_(index);
  }
  if (value > joint_vel_max_(index)) {
    std::cout << "Joint " << index << " Exceeding! Vel: " << value << " | " << joint_vel_max_(index) << std::endl;
    return joint_vel_max_(index);
  }
  return value;
}

float HandControl::CheckJointTor(int index, float value) {
  if (value < -joint_tor_max_(index)) {
    std::cout << "Joint " << index << " Exceeding the Minimum Torque!" << std::endl;
    return -joint_tor_max_(index);
  }
  if (value > joint_tor_max_(index)) {
    std::cout << "Joint " << index << " Exceeding the Maximum Torque!" << std::endl;
    return joint_tor_max_(index);
  }
  return value;
}

}  // namespace cm1_skill
