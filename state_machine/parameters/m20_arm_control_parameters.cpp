#include "control_parameters.h"

void ControlParameters::GenerateM20ArmParameters() {
  body_len_x_ = 0.31225 * 2;
  body_len_y_ = 0.065 * 2;
  hip_len_ = 0.104;
  thigh_len_ = 0.25;
  shank_len_ = 0.25;
  pre_height_ = 0.12;
  stand_height_ = 0.38;
  swing_leg_kp_ << 200., 200., 200.;
  swing_leg_kd_ << 4., 4., 4.;
  arm_kp_ = Eigen::VectorXf::Zero(7);
  arm_kd_ = Eigen::VectorXf::Zero(7);
  arm_kp_ << 15.0, 20.0, 15.0, 15.0, 10.0, 5.0, 0.0;
  arm_kd_ << 0.05, 0.05, 0.05, 0.05, 0.05, 0.05, 0.0;

  fl_joint_lower_ << -0.436332, -2.2864, -2.81;
  fl_joint_upper_ << 0.610865, 2.583, 2.793;
  joint_vel_limit_.resize(3);
  joint_vel_limit_ << 51.9, 22.4, 22.4;
  torque_limit_.resize(3);
  torque_limit_ << 32.4, 76.4, 76.4;
}