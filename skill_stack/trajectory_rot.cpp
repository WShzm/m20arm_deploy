#include "trajectory_rot.h"

namespace cm1_skill {


// TrajectoryROT::TrajectoryROT(ArmType arm_type) : logger_(std::string(magic_enum::enum_name(arm_type))) {
TrajectoryROT::TrajectoryROT(ArmType arm_type) {
  module_name_ = "TrajectoryROTModule";
  min_rotat_angle_ = 5.0 * kDeg2Rad;
  max_rotat_vel_ = 2.0;
  max_rotat_acc_ = 0.5;
  max_acc_scaling_factor = 0.5;
  position_.setZero();
  final_pose_.setZero();
  cartesian_plan_.setZero();

  vel_profile_ = KDL::VelocityProfile_Trap(max_rotat_vel_, max_acc_scaling_factor * max_rotat_acc_);
}

bool TrajectoryROT::Plan(MoveCommand cmd1, MoveCommand cmd2) {
  t_traj_ = 0.0;

  NormalizeQuaternion(cmd1.cart_pose_cmd);
  NormalizeQuaternion(cmd2.cart_pose_cmd);
  const Eigen::Matrix4f pose_start = Pose2TF(cmd1.cart_pose_cmd);
  Eigen::Matrix4f pose_final = Pose2TF(cmd2.cart_pose_cmd);

  KDL::Frame kdl_pose_start, kdl_pose_final;
  transformEigenToKDL(pose_start.cast<double>(), kdl_pose_start);
  transformEigenToKDL(pose_final.cast<double>(), kdl_pose_final);

  // std::cout << "Start Pose:\n" << pose_start << std::endl;
  // // Convert quaterion to rotation matrix and then to euler angles for better visualization
  // Eigen::Matrix3f R_start = pose_start.block<3, 3>(0, 0);
  // Eigen::Vector3f euler_start = R_start.eulerAngles(0, 1, 2);
  // std::cout << "Start Euler angles (roll, pitch , yaw): " << euler_start.transpose() * kRad2Deg << " degrees" << std::endl;
  // std::cout << "Final Pose:\n" << pose_final << std::endl;
  // Eigen::Matrix3f R_final = pose_final.block<3, 3>(0, 0);
  // Eigen::Vector3f euler_final = R_final.eulerAngles(0, 1, 2);
  // std::cout << "Final Euler angles (roll, pitch , yaw): " << euler_final.transpose() * kRad2Deg << " degrees" << std::endl;

  const double position_error = (kdl_pose_final.p - kdl_pose_start.p).Norm();
  if (position_error > kTcpPositionTolerance) {
    std::cout << module_name_ << " | PlanFunction" << std::endl;
    std::cout << "Ignoring target position offset of " << position_error << " m for pure rotation." << std::endl;
  }
  kdl_pose_final.p = kdl_pose_start.p;
  pose_final.block<3, 1>(0, 3) = pose_start.block<3, 1>(0, 3);

  rot_interpo_.SetStartEnd(kdl_pose_start.M, kdl_pose_final.M);
  const double rotation_angle = rot_interpo_.Angle();
  if (!std::isfinite(rotation_angle) || rotation_angle < min_rotat_angle_) {
    std::cout << module_name_ << " | PlanFunction" << std::endl;
    std::cout << "Rotation angle should be at least " << min_rotat_angle_ * kRad2Deg
              << " degree! Current rotation angle: " << rotation_angle * kRad2Deg << " degree." << std::endl;
    return false;
  }
  if (rotation_angle >= M_PI) {
    std::cout << module_name_ << " | PlanFunction" << std::endl;
    std::cout << "Rotation angle should be less than 180 degree!" << std::endl;
    return false;
  }

  vel_profile_.SetProfile(0.0, rotation_angle);
  const double duration = vel_profile_.Duration();
  if (!std::isfinite(duration) || duration <= 0.0) {
    std::cout << module_name_ << " | PlanFunction" << std::endl;
    std::cout << "Rotation trajectory duration must be finite and positive." << std::endl;
    return false;
  }

  position_ = pose_start.block<3, 1>(0, 3);
  final_pose_ = TF2Pose(pose_final);
  t_traj_ = duration;
  return true;
}

bool TrajectoryROT::Run(double t) {
  if (t > t_traj_ + t_tail_) {
    return true;
  }
  cartesian_plan_.fill(std::numeric_limits<float>::quiet_NaN());
  if (t < t_traj_) {
    Eigen::Matrix<double, 4, 4> T_plan = Eigen::Matrix<double, 4, 4>::Identity();
    Eigen::Matrix<double, 6, 1> vel_plan = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> acc_plan = Eigen::Matrix<double, 6, 1>::Zero();
    const double angle = vel_profile_.Pos(t);
    const double rot_vel = vel_profile_.Vel(t);
    const double rot_acc = vel_profile_.Acc(t);
    const KDL::Rotation rotation = rot_interpo_.Pos(angle);
    const KDL::Vector angular_velocity = rot_interpo_.Vel(angle, rot_vel);
    const KDL::Vector angular_acceleration = rot_interpo_.Acc(angle, rot_vel, rot_acc);

    Eigen::Matrix3d R_eigen;
    transformKDLToEigen(rotation, R_eigen);
    T_plan.block<3, 1>(0, 3) = position_.cast<double>();
    T_plan.block<3, 3>(0, 0) = R_eigen;
    for (int index = 0; index < 3; ++index) {
      vel_plan(index + 3) = angular_velocity[index];
      acc_plan(index + 3) = angular_acceleration[index];
    }

    cartesian_plan_.row(0) = TF2Pose(T_plan.cast<float>());
    cartesian_plan_.row(1).head(vel_plan.rows()) = vel_plan.cast<float>();
    cartesian_plan_.row(2).head(acc_plan.rows()) = acc_plan.cast<float>();
  }
  if (t >= t_traj_ && t <= t_traj_ + t_tail_) {
    cartesian_plan_.row(0) = final_pose_;
    cartesian_plan_.row(1).head(6).setZero();
    cartesian_plan_.row(2).head(6).setZero();
  }
  return false;
}

void TrajectoryROT::Reset() {
  t_traj_ = 0.0;
  position_.setZero();
  final_pose_.setZero();
  cartesian_plan_.setZero();
}

Eigen::Matrix<float, 3, 7> TrajectoryROT::Get() { return cartesian_plan_; }

}  // namespace cm1_skill
