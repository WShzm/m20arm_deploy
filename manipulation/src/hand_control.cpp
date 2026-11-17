#include "hand_control.h"

HandControl::HandControl() {
  gripper_cmd_ = false;
  dof_num_ = 1;
  q_ = Eigen::VectorXf::Zero(dof_num_);
  dq_ = Eigen::VectorXf::Zero(dof_num_);
  tor_ = Eigen::VectorXf::Zero(dof_num_);
  joint_pos_plan_ = Eigen::VectorXf::Zero(dof_num_);
  joint_vel_plan_ = Eigen::VectorXf::Zero(dof_num_);
  joint_pos_goal_ = Eigen::VectorXf::Zero(dof_num_);

  joint_pos_min_ = Eigen::VectorXf::Zero(dof_num_);
  joint_pos_max_ = Eigen::VectorXf::Zero(dof_num_);
  joint_vel_max_ = Eigen::VectorXf::Zero(dof_num_);
  joint_tor_max_ = Eigen::VectorXf::Zero(dof_num_);

  joint_pos_min_ << 0.0;
  joint_pos_max_ << 0.07;
  joint_vel_max_ << 0.5;  // m/s
  joint_tor_max_ << 30.;  // N*m
  joint_cmd_.setZero();
}

HandControl::~HandControl() {}

void HandControl::Update(Eigen::VectorXf q, Eigen::VectorXf dq) {
  q_ = q;
  dq_ = dq;
}

bool HandControl::Run(Eigen::Matrix<float, 1, 3> joint_plan) {
  joint_cmd_ = joint_plan;
  SafetyCheck();
  return true;
}

void HandControl::Servo(bool gripper_cmd) {
  if (gripper_cmd_ = gripper_cmd) {
    gripper_cmd_ = gripper_cmd;
    if (gripper_cmd_) {
      joint_cmd_ << 0.07, 0., 0.;
    } else {
      joint_cmd_ << 0., 0., 30.;
    }
  }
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

Eigen::Matrix<float, 1, 3> HandControl::Get() { return joint_cmd_; }

float HandControl::GetPos() { return q_(0); }

float HandControl::GetTor() { return tor_(0); }

void HandControl::SafetyCheck() {
  for (int i = 0; i < joint_cmd_.rows(); i++) {
    joint_cmd_(i, 0) = CheckJointPos(i, joint_cmd_(i, 0));
    joint_cmd_(i, 1) = CheckJointVel(i, joint_cmd_(i, 1));
    joint_cmd_(i, 2) = CheckJointTor(i, joint_cmd_(i, 2));
  }
}

float HandControl::CheckJointPos(int index, float value) {
  if (value < joint_pos_min_(index)) {
    std::cout << "Gripper Joint " << index << " Exceeding the Minimum Position!" << std::endl;
    std::cout << "Curr Pos: " << value << ", Min Pos: " << joint_pos_min_(index) << std::endl;
    return joint_pos_min_(index);
  }
  if (value > joint_pos_max_(index)) {
    std::cout << "Gripper Joint " << index << " Exceeding the Maximum Position!" << std::endl;
    std::cout << "Curr Pos: " << value << ", Max Pos: " << joint_pos_max_(index) << std::endl;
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