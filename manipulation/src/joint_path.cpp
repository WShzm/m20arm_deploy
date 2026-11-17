#include "joint_path.h"

JointPath::JointPath() {
  path_type_ = PathType::JOIN;
  traj_type_ = TrajectoryType::Cubic;
  t_path_ = 0.;
  joint_max_vel_ = 0.5;   // Radian per second
  joint_max_acc_ = 0.25;  // Radian per second squared
  joint_max_jerk_ = 0.1;
  joint_pos_start_.setZero();
  joint_pos_final_.setZero();
  joint_pos_differ_.setZero();
  joint_plan_.setZero();
}

JointPath::~JointPath() {}

bool JointPath::Set(Eigen::Matrix<float, 6, 1> joint_pos_start, Eigen::Matrix<float, 6, 1> joint_pos_final) {
  joint_pos_start_ = joint_pos_start;
  joint_pos_final_ = joint_pos_final;
  joint_plan_.setZero();
  joint_plan_.col(0) = joint_pos_final_;
  t_path_ = 5.0;
  if (traj_type_ == TrajectoryType::Cubic) {
    for (int i = 0; i < 6; i++) {
      Eigen::Matrix<float, 6, 1> b = Eigen::Matrix<float, 6, 1>::Zero();
      b(0) = joint_pos_start_(i);
      b(1) = joint_pos_final_(i);
      coefficients_.row(i) = QuinticPolynomial(b, t_path_);
    }
  }
  if (traj_type_ == TrajectoryType::Trapezoidal) {
  }
  return true;
}

bool JointPath::Run(float t) {
  if (t > t_path_) {
    return true;
  }
  if (traj_type_ == TrajectoryType::Cubic) {
    for (int i = 0; i < 6; ++i) {
      joint_plan_.row(i) = QuinticTrajectory(coefficients_.row(i), t);
    }
  }
  if (traj_type_ == TrajectoryType::Trapezoidal) {
  }
  return false;
}

void JointPath::Reset() {
  path_type_ = PathType::JOIN;
  traj_type_ = TrajectoryType::Cubic;
  t_path_ = 0.;
  joint_pos_start_.setZero();
  joint_pos_final_.setZero();
  joint_pos_differ_.setZero();
  joint_plan_.setZero();
}

Eigen::Matrix<float, 6, 3> JointPath::Get() { return joint_plan_; }

float JointPath::GetPathTime() { return t_path_; }

Eigen::Matrix<float, 6, 1> JointPath::QuinticPolynomial(Eigen::Matrix<float, 6, 1> b, float t_f) {
  // A * x = b, b = [initial_pos, final_pos, initial_vel, final_vel, initial_acc, final_acc]
  Eigen::Matrix<float, 6, 6> A;
  Eigen::Matrix<float, 6, 1> x;
  A.setZero();
  A(0, 0) = 1;
  for (int i = 0; i < 6; i++) A(1, i) = pow(t_f, i);
  A(2, 1) = 1;
  for (int i = 1; i < 6; i++) A(3, i) = i * pow(t_f, (i - 1));
  A(4, 2) = 2;
  for (int i = 2; i < 6; i++) A(5, i) = (i - 1) * i * pow(t_f, (i - 2));
  x = A.inverse() * b;
  // std::cout << " A:\n" << A << std::endl;
  // std::cout << " b:\n" << b.transpose() << std::endl;
  // std::cout << " x:\n" << x.transpose() << std::endl;
  return x;
}

Eigen::Vector3f JointPath::QuinticTrajectory(Eigen::Matrix<float, 6, 1> a, float t) {
  Eigen::Vector3f x;
  x(0) = a(0) + a(1) * t + a(2) * pow(t, 2) + a(3) * pow(t, 3) + a(4) * pow(t, 4) + a(5) * pow(t, 5);
  x(1) = a(1) + 2 * a(2) * t + 3 * a(3) * pow(t, 2) + 4 * a(4) * pow(t, 3) + 5 * a(5) * pow(t, 4);
  x(2) = 2 * a(2) + 6 * a(3) * t + 12 * a(4) * pow(t, 2) + 20 * a(5) * pow(t, 3);
  return x;
}