#include "arm_control.h"

ArmControl::ArmControl() {
  status_ = ArmStatus::Idle;
  control_peroid_ = 0.001;
  joint_pos_plan_.setZero();
  joint_vel_plan_.setZero();
  joint_tor_plan_.setZero();
  joint_cmd_.setZero();
  arm_ptr_ = std::make_shared<ArmKinematics>();

  joint_pos_ = arm_ptr_->GetJointPosZero();
  joint_pos_plan_ = joint_pos_;
  joint_cmd_.col(0) = joint_pos_;
}

ArmControl::~ArmControl() {}

void ArmControl::Update(Eigen::Matrix<float, 6, 1> q, Eigen::Matrix<float, 6, 1> dq) {
  arm_ptr_->Update(q, dq);
  joint_tor_plan_ = arm_ptr_->GetJointGravity();
}

bool ArmControl::Run(Eigen::Matrix<float, 3, 7> task_plan) {
  if (arm_ptr_->InverseKinematics(task_plan.row(0), joint_pos_plan_)) {
    joint_cmd_.col(0) = joint_pos_plan_;
    joint_cmd_.col(1) = arm_ptr_->DifferentialIK(joint_pos_plan_, task_plan.row(1).head(6), task_plan.row(2).head(6)).col(0);
  } else {
    status_ = ArmStatus::Error;
    joint_cmd_.col(0) = joint_pos_;
    joint_cmd_.col(1).setZero();
    std::cerr << arm_ptr_->GetArmName() << " Arm IK Fail!" << std::endl;
    std::cerr << "Task Plan IK Solve:\n" << Pose2TF(task_plan.row(0)) << std::endl;
    return false;
  }
  joint_cmd_.col(2) = joint_tor_plan_;
  SafetyCheck();
  return true;
}

bool ArmControl::Run(Eigen::Matrix<float, 6, 3> joint_plan) {
  joint_pos_plan_ = joint_plan.col(0);
  joint_vel_plan_ = joint_plan.col(1);
  joint_cmd_.col(0) = joint_pos_plan_;
  joint_cmd_.col(1) = joint_vel_plan_;
  SafetyCheck();
  return true;
}

void ArmControl::Servo(Eigen::VectorXf twist_cmd) {
  Eigen::Matrix<float, 6, 6> J = arm_ptr_->GetJacobian();
  float MM = std::abs(J.determinant());
  float rou = 0.0001;
  std::cout << "Manipulatility Measure: " << MM << std::endl;
  Eigen::FullPivLU<Eigen::Matrix<float, 6, 6>> LU(J);
  Eigen::Matrix<float, 6, 6> J_inv;
  if (LU.isInvertible()) {
    J_inv = J.inverse();
  } else {
    J_inv = J.transpose() * (J * J.transpose() + Eigen::Matrix<float, 6, 6>::Identity() * rou).inverse();
  }
  Eigen::Matrix<float, 6, 1> cmd_scale_;
  cmd_scale_ << 0.1, 0.1, 0.1, 0.0, 0.0, 0.0;
  joint_vel_plan_ = J_inv * cmd_scale_.asDiagonal() * twist_cmd;
  joint_pos_plan_ = joint_pos_plan_ + joint_vel_plan_ * control_peroid_;
  std::cout << "joint_vel_plan_:\n" << joint_vel_plan_.transpose() << std::endl;
  std::cout << "joint_pos_plan_:\n" << joint_pos_plan_.transpose() << std::endl;

  // // Twist Command Defined in Inertial Coordinate Frame
  // for (int i = 0; i < twist_cmd.rows(); i++) twist_cmd(i) = ClampValue(twist_cmd(i), -1., 1.);
  // float norm_tra = twist_cmd.head(3).norm();
  // float norm_rot = twist_cmd.tail(3).norm();
  // std::cout << "\n\ntwist_cmd: " << twist_cmd.transpose() << std::endl;
  // std::cout << "norm_tra: " << norm_tra << " , norm_rot: " << norm_rot << std::endl;
  // Eigen::VectorXf twist_cmd_hat = Eigen::VectorXf::Zero(6);  // Components are normalized according to the l2-norm
  // if (norm_tra <= 0.1) {
  //   twist_cmd_hat.head(3) = twist_cmd.head(3);
  // } else {
  //   for (int i = 0; i < 3; i++) twist_cmd_hat(i) = fabs(twist_cmd(i)) / norm_tra * twist_cmd(i);
  // }
  // if (norm_rot <= 0.1) {
  //   twist_cmd_hat.tail(3) = twist_cmd.tail(3);
  // } else {
  //   for (int i = 0; i < 3; i++) twist_cmd_hat(i + 3) = fabs(twist_cmd(i + 3)) / norm_rot * twist_cmd(i + 3);
  // }
  // std::cout << "twist_cmd_hat: " << twist_cmd_hat.transpose() << std::endl;
  // Eigen::VectorXf delta_x = Eigen::VectorXf::Zero(6);
  // Eigen::VectorXf delta_q = Eigen::VectorXf::Zero(6);
  // float scale_tra = 0.5;  // Scale Twist Command to linear and angular velocities
  // float scale_rot = 0.5;
  // delta_x.head(3) = scale_tra * control_peroid_ * twist_cmd_hat.head(3);  // Command without Unit, [-1:1],Command with Unit in m/s and rad/s
  // delta_x.tail(3) = scale_rot * control_peroid_ * twist_cmd_hat.tail(3);
  // std::cout << "Twist Command:\n" << delta_x.transpose() << std::endl;
  // Eigen::Matrix<float, 6, 6> J = arm_ptr_->GetJacobian();
  // Eigen::JacobiSVD<Eigen::MatrixXf> svd = Eigen::JacobiSVD<Eigen::MatrixXf>(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
  // Eigen::MatrixXf matrix_s = svd.singularValues().asDiagonal();
  // Eigen::MatrixXf pseudo_inverse = svd.matrixV() * matrix_s.inverse() * svd.matrixU().transpose();
  // delta_q = pseudo_inverse * delta_x;
  // std::cout << "delta_q:\n" << delta_q.transpose() << std::endl;
  // Eigen::VectorXf dq_cmd = Eigen::VectorXf::Zero(6);
  // dq_cmd = delta_q / control_peroid_;
  // std::cout << "dq_cmd:\n" << dq_cmd.transpose() << std::endl;
  // float vel_scale_factor = 1.0;  // Check Velocity Limit
  // for (int i = 0; i < 6; i++) {
  //   float joint_vel_max = arm_ptr_->GetJointsVelMax()(i);
  //   if (fabs(dq_cmd(i)) > joint_vel_max) {
  //     float bounded_vel = ClampValue(dq_cmd(i), -joint_vel_max, joint_vel_max);
  //     vel_scale_factor = std::min(vel_scale_factor, bounded_vel / dq_cmd(i));
  //   }
  // }
  // delta_q = vel_scale_factor * dq_cmd * control_peroid_;
  // std::cout << "After vel check delta_q:\n" << delta_q.transpose() << std::endl;
  // float singularity_scale = VelScaleFactorForSingularity(delta_x, svd, pseudo_inverse);  // Check Singularity, If close to a singularity,
  // decelerate delta_q = singularity_scale * delta_q; std::cout << "After singularity check delta_q:\n" << delta_q.transpose() << std::endl; float
  // joint_limit_margin = 0.01;  // 0.1 for (int i = 0; i < 6; i++) {
  //   Eigen::VectorXf q = arm_ptr_->GetJointsPos();
  //   Eigen::VectorXf dq = arm_ptr_->GetJointsVel();
  //   // std::cout << "Joint Pos: " << q.transpose() << std::endl;
  //   // std::cout << "Joint Vel: " << dq.transpose() << std::endl;
  //   if (dq(i) < 0 && q(i) < arm_ptr_->GetJointsPosMin()(i) - joint_limit_margin) {
  //     // if (q(i) < arm_ptr_->GetJointsPosMin()(i) + joint_limit_margin) {
  //     std::cout << "Joint " << i << " Reach Minimum Joint Limit Margin!" << std::endl;
  //     std::cout << "Joint Pos: " << q(i) << " Min: " << arm_ptr_->GetJointsPosMin()(i) << " , Max: " << arm_ptr_->GetJointsPosMax()(i) <<
  //     std::endl; std::cout << "Joint Pos Plan: " << arm_ptr_->GetJointsPosMin()(i) + joint_limit_margin << std::endl; joint_pos_plan_(i) =
  //     arm_ptr_->GetJointsPosMin()(i) + joint_limit_margin;
  //     // joint_pos_plan_(i) = 0.;
  //     joint_vel_plan_(i) = 0.;
  //   }
  //   if (dq(i) > 0 && q(i) > arm_ptr_->GetJointsPosMax()(i) + joint_limit_margin) {
  //     // if (q(i) > arm_ptr_->GetJointsPosMax()(i) - joint_limit_margin) {
  //     std::cout << "Joint " << i << " Reach Max Joint Limit Margin!" << std::endl;
  //     std::cout << "Joint Pos: " << q(i) << " Min: " << arm_ptr_->GetJointsPosMin()(i) << " , Max: " << arm_ptr_->GetJointsPosMax()(i) <<
  //     std::endl; std::cout << "Joint Pos Plan: " << arm_ptr_->GetJointsPosMin()(i) + joint_limit_margin << std::endl; joint_pos_plan_(i) =
  //     arm_ptr_->GetJointsPosMax()(i) + joint_limit_margin;
  //     // joint_pos_plan_(i) = 0.;
  //     joint_vel_plan_(i) = 0.;
  //   }
  //   if (arm_ptr_->GetJointsPosMin()(i) + joint_limit_margin < q(i) < arm_ptr_->GetJointsPosMax()(i) - joint_limit_margin) {
  //     joint_pos_plan_(i) += delta_q(i);
  //     joint_vel_plan_(i) = delta_q(i) / control_peroid_;
  //   }
  // }
  // joint_cmd_.col(0) = joint_pos_plan_;
  // joint_cmd_.col(1) = joint_vel_plan_;
  // joint_cmd_.col(2) = joint_tor_plan_;
  // for (int i = 0; i < joint_cmd_.rows(); i++) {
  //   joint_cmd_(i, 0) = arm_ptr_->CheckJointPos(i, joint_cmd_(i, 0));
  //   joint_cmd_(i, 1) = arm_ptr_->CheckJointVel(i, joint_cmd_(i, 1));
  //   joint_cmd_(i, 2) = arm_ptr_->CheckJointTor(i, joint_cmd_(i, 2));
  // }
}

float ArmControl::VelScaleFactorForSingularity(Eigen::VectorXf &dq_cmd, Eigen::JacobiSVD<Eigen::MatrixXf> &svd, Eigen::MatrixXf &pseudo_inverse) {
  float lower_singularity_threshold = 17.;
  float hard_stop_singularity_threshold = 30.;
  float scale_vel = 1.;

  // Find the direction away from nearest singularity.
  // The last column of U from the SVD of the Jacobian points directly toward or away from the singularity.
  // The sign can flip at any time, so we have to do some extra checking.
  // Look ahead to see if the Jacobian's condition will decrease.
  Eigen::VectorXf vector_toward_singularity = svd.matrixU().col(5);
  float init_condition = svd.singularValues()(0) / svd.singularValues()(svd.singularValues().size() - 1);
  std::cout << "Jacobian Condition: " << init_condition << std::endl;
  // This singular vector tends to flip direction unpredictably. See R. Bro,
  // "Resolving the Sign Ambiguity in the Singular Value Decomposition".
  // Look ahead to see if the Jacobian's condition will decrease in this
  // direction. Start with a scaled version of the singular vector
  Eigen::VectorXf delta_x(6);
  float scale = 100;
  delta_x = vector_toward_singularity / scale;

  // Calculate a small change in joints
  Eigen::VectorXf new_delta_q = pseudo_inverse * delta_x;
  Eigen::VectorXf q = arm_ptr_->GetJointsPos();
  Eigen::VectorXf new_q = q + new_delta_q;
  Eigen::MatrixXf J_new = arm_ptr_->ComputeJacobian(new_q);
  Eigen::JacobiSVD<Eigen::MatrixXf> new_svd(J_new);
  float new_condition = new_svd.singularValues()(0) / new_svd.singularValues()(new_svd.singularValues().size() - 1);
  std::cout << "New Jacobian Condition: " << new_condition << std::endl;
  // If new_condition < init_condition, the singular vector points away from the singularity. If so, flip its direction.
  if (new_condition < init_condition) {
    vector_toward_singularity *= -1;
  }
  // If this dot product is positive, we're moving toward singularity ==> decelerate
  if (vector_toward_singularity.dot(dq_cmd) > 0) {
    // Ramp velocity down linearly when the Jacobian condition is between lower_singularity_threshold and
    // hard_stop_singularity_threshold, and we're moving towards the singularity
    if (init_condition > lower_singularity_threshold && init_condition < hard_stop_singularity_threshold) {
      scale_vel = 1. - (init_condition - lower_singularity_threshold) / (hard_stop_singularity_threshold - lower_singularity_threshold);
    }
    // Very close to singularity, so halt.
    if (init_condition > hard_stop_singularity_threshold) {
      scale_vel = 0.0;
    }
  }
  return scale_vel;
}

Eigen::Matrix<float, 6, 3> ArmControl::Get() { return joint_cmd_; }
Eigen::Matrix<float, 6, 1> ArmControl::GetTorPlan() { return joint_tor_plan_; }

void ArmControl::Reset() {
  status_ = ArmStatus::Idle;
  joint_pos_plan_.setZero();
  joint_vel_plan_.setZero();
  joint_tor_plan_.setZero();
  joint_cmd_.setZero();

  joint_pos_ = arm_ptr_->GetJointPosZero();
  joint_pos_plan_ = joint_pos_;
  joint_cmd_.col(0) = joint_pos_;
}

bool ArmControl::GetStatus() { return status_; }

Eigen::Matrix4f ArmControl::GetT0E() const
{
  if (!arm_ptr_) return Eigen::Matrix4f::Zero();
    return arm_ptr_->GetT0E();
}

Eigen::Matrix<float, 7, 1> ArmControl::GetPose() { return arm_ptr_->GetTCPPose(); }

Eigen::Matrix<float, 7, 1> ArmControl::FK(Eigen::Matrix<float, 6, 1> q) { return arm_ptr_->ForwardKinematics(q); }

bool ArmControl::IK(Eigen::Matrix<float, 7, 1> pose, Eigen::Matrix<float, 6, 1> &q) {
  if (arm_ptr_->InverseKinematics(pose, q)) {
    return true;
  }
  return false;
}

void ArmControl::SafetyCheck() {
  for (int i = 0; i < joint_cmd_.rows(); i++) {
    joint_cmd_(i, 0) = arm_ptr_->CheckJointPos(i, joint_cmd_(i, 0));
    joint_cmd_(i, 1) = arm_ptr_->CheckJointVel(i, joint_cmd_(i, 1));
    joint_cmd_(i, 2) = arm_ptr_->CheckJointTor(i, joint_cmd_(i, 2));
  }
}

Eigen::Matrix<float,6,6> ArmControl::GetJacobian(const Eigen::Matrix<float,6,1>& q) const
{
  Eigen::Matrix<float, 6, 6> J = Eigen::Matrix<float, 6, 6>::Zero();
  if (!arm_ptr_) return J;

  // 你现在的 ComputeJacobian 返回 MatrixXf(6,6)
  Eigen::MatrixXf Jx = arm_ptr_->ComputeJacobian(q);

  // 保险：维度不对就返回 0
  if (Jx.rows() != 6 || Jx.cols() != 6) return J;

  J = Jx;
  return J; 
}

Eigen::Matrix4f ArmControl::FK_T0E(const Eigen::Matrix<float,6,1>& q) {
  return arm_ptr_->FK_T0E(q);
}
