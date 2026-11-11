#include "control_parameters.h"

namespace cm1_skill {


ControlParameters::ControlParameters(RobotName robot_name) {
  if (robot_name != RobotName::CM1)
    throw std::invalid_argument("Only CM1 control parameters are supported");
  GenerateCM1Parameters();
}

void ControlParameters::GenerateCM1Parameters() {
  arm_dof_num_ = 6;
  hand_dof_num_ = 1;  // 独立控制 J7 夹爪；需同时匹配仿真模型与计算 URDF。
  robot_name_ = RobotName::CM1;
  robot_name_string_ = "CM1";
  // 仿真保留可动的 J7；六轴运动学在合并 URDF 中锁定夹爪。
  model_path_ = (std::filesystem::current_path().parent_path() /
      "model/CM1/mjcf/CM1_with_gripper.xml").string();

  dof_num_ = arm_dof_num_ + hand_dof_num_;
  for (int i = 1; i <= dof_num_; ++i) joint_name_.push_back("J" + std::to_string(i));

  // J1-J6 parameters; optional J7 parameters are configured separately below.
  joint_pos_lower_ = VecXf(dof_num_);
  joint_pos_upper_ = VecXf(dof_num_);
  joint_vel_limit_ = VecXf(dof_num_);
  joint_tor_limit_ = VecXf(dof_num_);
  joint_pos_lower_.head(arm_dof_num_) << -2.879f, -3.1416f, 0.f, -2.618f, -1.67551608f, -2.67f;
  joint_pos_upper_.head(arm_dof_num_) << 2.879f, 0.f, 3.49f, 2.618f, 1.67551608f, 2.67f;
  joint_vel_limit_.head(arm_dof_num_).setConstant(10.f);
  // Normal-operation limits use rated output torque: 60 joints 40 Nm, 52 joints 11 Nm.
  // Peak ratings (140/50 Nm) require separate overload/thermal protection.
  joint_tor_limit_.head(arm_dof_num_) << 70.f, 70.f, 70.f, 11.f, 11.f, 11.f;
  joint_pos_home_ = VecXf(dof_num_);
  // J1-J6 solution of the TCP pose taught in JointDamping.
  joint_pos_home_.head(arm_dof_num_) << 0.036884242f, -1.740056695f, 0.221446264f, -0.019594859f, 1.501309700f, -1.564735021f;
  //joint_pos_home_.head(arm_dof_num_) << 0.f, -3.14159265f, 2.87979327f, 0.f, 0.26179939f, 0.f;

  // Match K7 arm_kp/arm_kd in m20_arm_pi_rl_deploy_manager (J1-J7).
  kp_ = VecXf(dof_num_);
  kd_ = VecXf(dof_num_);
  kp_.head(arm_dof_num_) << 1400.f, 1500.f, 1500.f, 1200.f, 1500.f, 1200.f;
  kd_.head(arm_dof_num_) << 12.f, 27.f, 27.f, 6.f, 8.f, 6.f;
  if (hand_dof_num_ > 0) {
    joint_pos_lower_.tail(hand_dof_num_).setConstant(-1.1868f);
    joint_pos_upper_.tail(hand_dof_num_).setZero();
    joint_vel_limit_.tail(hand_dof_num_).setConstant(20.f);
    joint_tor_limit_.tail(hand_dof_num_).setConstant(11.f);
    joint_pos_home_.tail(hand_dof_num_).setConstant(-0.4f);
    kp_.tail(hand_dof_num_).setConstant(8.f);
    kd_.tail(hand_dof_num_).setConstant(0.3f);
  }
}

}  // namespace cm1_skill
