#include "control_parameters.h"

void ControlParameters::GenerateM20Parameters() {
  body_len_x_ = 0.23615 * 2;
  body_len_y_ = 0.0865 * 2;
  hip_len_ = 0.10075;
  thigh_len_ = 0.25;
  shank_len_ = 0.26;
  pre_height_ = 0.12;
  stand_height_ = 0.38;
  swing_leg_kp_ << 200., 200., 200.;
  swing_leg_kd_ << 4., 4., 4.;

  fl_joint_lower_ << -0.7854 - 0.3, -3.6652 - 0.3, 0.6196 - 0.3;
  fl_joint_upper_ << 0.7854 + 0.3, 1.5708 + 0.3, 2.815 + 0.3;
  joint_vel_limit_.resize(3);
  joint_vel_limit_ << 45, 45, 24;
  torque_limit_.resize(3);
  torque_limit_ << 32.4, 32.4, 61.2;

  common_policy_path_ = GetAbsPath() + "/../policy/k1w_common.pt";
  common_policy_p_gain_ << 60.0, 60.0, 60.0;
  common_policy_d_gain_ << 1.5, 1.5, 1.5;
}