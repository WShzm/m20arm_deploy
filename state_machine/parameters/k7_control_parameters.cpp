#include "control_parameters.h"

void ControlParameters::GenerateK7Parameters(){
    arm_joint_lower_ = VecXf::Zero(7);
    arm_joint_upper_ = VecXf::Zero(7);
    joint_vel_limit_ = VecXf::Zero(7);
    torque_limit_ = VecXf::Zero(7);
    arm_kp = VecXf::Zero(7);
    arm_kd = VecXf::Zero(7);
    arm_link_len_ = VecXf::Zero(6);

    // K7样机关节限位
    arm_joint_lower_ << -2.4, -3.1415, 0.0, -2.0, -1.675516081915, -2.685, -1.1868;
    arm_joint_upper_ << 3.1415, 0.0, 3.1415, 2.784, 1.675516081915, 2.754, 0.0;

    //---待核对---//
    joint_vel_limit_ << 20., 20., 20., 20., 20., 20., 20.;//待核对
    torque_limit_ << 126., 126., 126., 50., 50., 50., 8.;

    //---待核对---//
    arm_kp << 500., 500., 450., 200., 200., 150., 80.;
    arm_kd << 7., 6., 6., 3., 3., 3., 1.;
    arm_link_len_ << 0.10135, 0.1486 , 0.1164, 0.099, 0.052, 0.082;
    hand_link_len_ = 0.15;
}
