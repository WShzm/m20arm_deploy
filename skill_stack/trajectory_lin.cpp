#include "trajectory_lin.h"

namespace cm1_skill {


// TrajectoryLIN::TrajectoryLIN(ArmType arm_type) : logger_(std::string(magic_enum::enum_name(arm_type))) {
TrajectoryLIN::TrajectoryLIN(ArmType arm_type) {
  module_name_ = "TrajectoryLIN";
  max_trans_vel_ = 1.0;
  max_rotat_vel_ = 1.0;
  max_trans_acc_ = 0.5;
  max_rotat_acc_ = 0.5;
  max_vel_scaling_factor_ = 0.2;
  max_acc_scaling_factor_ = 0.2;

  pose_start_.setIdentity();
  pose_final_.setIdentity();
  cartesian_plan_.setZero();
}

TrajectoryLIN::~TrajectoryLIN() {}

bool TrajectoryLIN::Plan(MoveCommand cmd1, MoveCommand cmd2) {
  float delta_angle = CalculateAngle(cmd1.cart_pose_cmd, cmd2.cart_pose_cmd);
  // std::cout << "Delta angle: " << delta_angle * 180. / M_PI << " Degree." << std::endl;
  pose_start_ = Pose2TF(cmd1.cart_pose_cmd);
  pose_final_ = Pose2TF(cmd2.cart_pose_cmd);

  KDL::Frame kdl_pose_start, kdl_pose_final;
  transformEigenToKDL(pose_start_.cast<double>(), kdl_pose_start);
  transformEigenToKDL(pose_final_.cast<double>(), kdl_pose_final);
  double eqradius = max_trans_vel_ / max_rotat_vel_;  // 根据最大移动速度和最大旋转速度计算等效半径
  // KDL::RotationalInterpolation* rotat_interpo = new KDL::RotationalInterpolation_SingleAxis();
  // std::unique_ptr<KDL::Path> path(new KDL::Path_Line(kdl_pose_start, kdl_pose_final, rotat_interpo, eqradius, true));
  // std::unique_ptr<KDL::VelocityProfile> vel_profile_(
  //     new KDL::VelocityProfile_Trap(max_vel_scaling_factor_ * max_trans_vel_, max_acc_scaling_factor_ * max_trans_acc_));

  double vel = max_vel_scaling_factor_ * max_trans_vel_;
  double acc = max_acc_scaling_factor_ * max_trans_acc_;
  rot_interpo_ = std::move(std::make_unique<KDL::RotationalInterpolation_SingleAxis>());
  path_ = std::move(std::make_unique<KDL::Path_Line>(kdl_pose_start, kdl_pose_final, rot_interpo_.get(), eqradius, false));
  vel_profile_ = std::move(std::make_unique<KDL::VelocityProfile_Trap>(vel, acc));
  if (path_->PathLength() > std::numeric_limits<double>::epsilon())  // avoid division by zero
  {
    vel_profile_->SetProfile(0, path_->PathLength());
  } else {
    vel_profile_->SetProfile(0, std::numeric_limits<double>::epsilon());
    // logger_.error(module_name_ + " | Plan");
    // logger_.error(std::string(CHAR_NUM, ' ') + "Path length is zero!");
    std::cout << module_name_ << " | PlanFunction" << std::endl;
    std::cout << std::string(CHAR_NUM, ' ') << "Path length is zero!" << std::endl;
    return false;
  }
  traj_ = std::move(std::make_unique<KDL::Trajectory_Segment>(path_.get(), vel_profile_.get(), false));
  if (traj_ == nullptr) {
    // logger_.error("Trajectory pointer is null!");
    std::cout << "Trajectory pointer is null!" << std::endl;
    std::exit(1);
  }
  if (std::isinf(traj_->Duration())) {
    // logger_.error(module_name_ + " | Plan");
    // logger_.error(std::string(CHAR_NUM, ' ') + "Line Trajectory Duration is Infinity!");
    // logger_.error(std::string(CHAR_NUM, ' ') + "Trajectory Path Length: " + std::to_string(path_->PathLength()));
    // logger_.error(std::string(CHAR_NUM, ' ') + "Velocity Profile Duration: " + std::to_string(vel_profile_->Duration()));
    // logger_.error(std::string(CHAR_NUM, ' ') + "Velocity Profile Max Vel: " + std::to_string(vel));
    // logger_.error(std::string(CHAR_NUM, ' ') + "Velocity Profile Max Acc: " + std::to_string(acc));
    // // traj_->Write(std::cout);
    // std::stringstream ss;
    // traj_->Write(ss);
    // logger_.error(std::string(CHAR_NUM, ' ') + ss.str());

    std::cout << module_name_ << " | PlanFunction" << std::endl;
    std::cout << std::string(CHAR_NUM, ' ') << "Line Trajectory Duration is Infinity!" << std::endl;
    std::cout << std::string(CHAR_NUM, ' ') << "Trajectory Path Length: " << path_->PathLength() << std::endl;
    std::cout << std::string(CHAR_NUM, ' ') << "Velocity Profile Duration: " << vel_profile_->Duration() << std::endl;
    std::cout << std::string(CHAR_NUM, ' ') << "Velocity Profile Max Vel: " << vel << std::endl;
    std::cout << std::string(CHAR_NUM, ' ') << "Velocity Profile Max Acc: " << acc << std::endl;
    return false;
  }
  t_traj_ = traj_->Duration();
  // logger_.info(module_name_ + " | Plan");
  // logger_.info(std::string(CHAR_NUM, ' ') + "Line Trajectory Set");
  // logger_.info(std::string(CHAR_NUM, ' ') + "Equivalent Radius: " + std::to_string(eqradius));
  // logger_.info(std::string(CHAR_NUM, ' ') + "Trajectory Duration: " + std::to_string(traj_->Duration()));
  // logger_.info(std::string(CHAR_NUM, ' ') + "Trajectory Path Length: " + std::to_string(path_->PathLength()));
  // logger_.info(std::string(CHAR_NUM, ' ') + "Pose Start: " + vector7ToString(TF2Pose(pose_start_)));
  // logger_.info(std::string(CHAR_NUM, ' ') + "Pose Final: " + vector7ToString(TF2Pose(pose_final_)));
  return true;
}

bool TrajectoryLIN::Run(double t) {
  if (t > t_traj_ + t_tail_) {
    return true;
  }
  cartesian_plan_.fill(std::numeric_limits<float>::quiet_NaN());
  if (t < t_traj_) {
    Eigen::Matrix<double, 4, 4> T_plan = Eigen::Matrix<double, 4, 4>::Identity();
    Eigen::Matrix<double, 6, 1> vel_plan = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> acc_plan = Eigen::Matrix<double, 6, 1>::Zero();

    transformKDLToEigen(traj_->Pos(t), T_plan);
    twistKDLToEigen(traj_->Vel(t), vel_plan);
    twistKDLToEigen(traj_->Acc(t), acc_plan);

    cartesian_plan_.row(0) = TF2Pose(T_plan.cast<float>());
    cartesian_plan_.row(1).head(vel_plan.rows()) = vel_plan.cast<float>();
    cartesian_plan_.row(2).head(acc_plan.rows()) = acc_plan.cast<float>();
  }
  if (t >= t_traj_ && t <= t_traj_ + t_tail_) {
    cartesian_plan_.row(0) = TF2Pose(pose_final_);
    cartesian_plan_.row(1).setZero();
    cartesian_plan_.row(2).setZero();
  }
  return false;
}

void TrajectoryLIN::Reset() {
  t_traj_ = 0.;
  pose_start_.setIdentity();
  pose_final_.setIdentity();
  cartesian_plan_.setZero();
}

Eigen::Matrix<float, 3, 7> TrajectoryLIN::Get() { return cartesian_plan_; }

float TrajectoryLIN::CalculateAngle(Eigen::Matrix<float, 7, 1> pose1, Eigen::Matrix<float, 7, 1> pose2) {
  Eigen::Quaternionf Q1(pose1(3), pose1(4), pose1(5), pose1(6));  // w, x, y, z
  Eigen::Quaternionf Q2(pose2(3), pose2(4), pose2(5), pose2(6));
  Eigen::Quaternionf Q_delta = Q2.conjugate() * Q1;
  Eigen::AngleAxisf angle_axis(Q_delta);  // The constructor implicitly normalizes the quaternion
  float angle = angle_axis.angle();
  Eigen::Vector3f axis = angle_axis.axis();
  return angle;
}
}  // namespace cm1_skill
