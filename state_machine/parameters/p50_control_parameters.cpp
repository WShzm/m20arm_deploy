#include "control_parameters.h"

void ControlParameters::GenerateP50Parameters(){
    body_len_x_ = 0.2955*2;
    body_len_y_ = 0.088*2;
    hip_len_ = 0.142;
    thigh_len_ = 0.35;
    shank_len_ = 0.35;
    pre_height_ = 0.17;
    stand_height_ = 0.53;
    swing_leg_kp_ << 1000., 1000., 1000.;
    swing_leg_kd_ << 10., 10., 10.;

    fl_joint_lower_ << -0.330, -2.97, 0.349;
    fl_joint_upper_ << 0.590, 0.260, 2.82;
    joint_vel_limit_ << 17.5, 17.5, 16.1;
    torque_limit_ << 84, 84, 180.;

    common_policy_path_ = GetAbsPath()+"/../policy/p50_common.pt";
    common_policy_p_gain_ << 250.0, 250.0, 480.0;
    common_policy_d_gain_ << 10., 10. , 10.;
}