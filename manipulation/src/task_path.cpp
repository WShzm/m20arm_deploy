#include "task_path.h"

TaskPath::TaskPath() {
  IsDone_ = false;
  IsCruise_ = true;
  t_path_ = 0.;
  // task_max_vel_ = 0.05;   // Meter per second 0.01;
  // task_max_acc_ = 0.025;  // Metre per second squared 0.005;
  task_max_vel_ = 0.4;  // Meter per second 0.01;
  task_max_acc_ = 0.2;  // Metre per second squared 0.005;
  task_max_jerk_ = 0.1;
  task_plan_.setZero();
  path_type_ = PathType::LINE;
  traj_type_ = TrajectoryType::Trapezoidal;

  pose_.setIdentity();
  pose_start_.setIdentity();
  pose_final_.setIdentity();
  pose_core_.setIdentity();
}

TaskPath::~TaskPath() {}

bool TaskPath::SetLine(Eigen::Matrix4f pose_start, Eigen::Matrix4f pose_final) {
  pose_start_ = pose_start;
  pose_final_ = pose_final;
  std::cout << "T Start:\n" << pose_start_ << std::endl;
  std::cout << "T Final:\n" << pose_final_ << std::endl;
  if (SetLine()) {
    path_type_ = PathType::LINE;
    std::cout << "Line Geometric Path Set" << std::endl;
  }
  return true;
}

bool TaskPath::SetCircle(Eigen::Matrix4f pose_start, Eigen::Matrix4f pose_core, Eigen::Matrix4f pose_final) {
  pose_start_ = pose_start;
  pose_core_ = pose_core;
  pose_final_ = pose_final;
  if (SetCircle()) {
    path_type_ = PathType::CIRC;
    std::cout << "Circle Geometric Path Set" << std::endl;
  }
  return true;
}

bool TaskPath::Run(float t) {
  if (t > t_path_) {
    return true;
  }
  if (path_type_ == PathType::LINE) {
    IsDone_ = RunLine(t);
  }
  if (path_type_ == PathType::CIRC) {
    IsDone_ = RunCircle(t);
  }
  // std::cout << "Path Type: " << traj_type_ << std::endl;
  // std::cout << "pose_start_:\n" << pose_start_ << std::endl;
  // std::cout << "pose_plan:\n" << pose_plan << std::endl;
  // std::cout << "pos_differ_:" << pos_differ_.transpose() << std::endl;
  return IsDone_;
}

bool TaskPath::SetLine() {
  pos_differ_ = pose_final_.block<3, 1>(0, 3) - pose_start_.block<3, 1>(0, 3);
  path_length_ = pos_differ_.norm();
  float path_slope = task_max_vel_ * task_max_vel_ / task_max_acc_;
  if (path_slope < path_length_) {
    IsCruise_ = true;
    t_path_ = (path_length_ * task_max_acc_ + task_max_vel_ * task_max_vel_) / (task_max_acc_ * task_max_vel_);
    t_slope_ = task_max_vel_ / task_max_acc_;  // Time of increase velocity / decrease velocity
  } else {
    IsCruise_ = false;
    std::cout << "No Cruise Time!" << std::endl;
    float vel_max = sqrt(path_length_ * task_max_acc_);
    t_path_ = 2 * vel_max / task_max_acc_;
    t_slope_ = vel_max / task_max_acc_;  // Time of increase velocity / decrease velocity
  }
  std::cout << "Path length: " << path_length_ << std::endl;
  std::cout << "Path total time: " << t_path_ << std::endl;
  std::cout << "Time of increase velocity / decrease velocity: " << t_slope_ << std::endl;
  return true;
}

bool TaskPath::SetCircle() {
  Eigen::Vector3f p_0 = pose_start_.block<3, 1>(0, 3);
  Eigen::Vector3f p_m = pose_core_.block<3, 1>(0, 3);
  Eigen::Vector3f p_f = pose_final_.block<3, 1>(0, 3);
  float a = (p_m - p_f).norm();
  float b = (p_f - p_0).norm();
  float c = (p_0 - p_m).norm();
  float l = (a + b + c) * 0.5;
  radius_ = a * b * c / (4 * sqrt(l * (l - a) * (l - b) * (l - c)));
  Eigen::Vector3f x, B;
  Eigen::Matrix3f A;
  A.row(0) = p_0.transpose();
  A.row(1) = p_m.transpose();
  A.row(2) = p_f.transpose();
  B.setOnes();
  x = A.inverse() * B;
  A << 2 * (p_m(0) - p_0(0)), 2 * (p_m(1) - p_0(1)), 2 * (p_m(2) - p_0(2)), 2 * (p_f(0) - p_0(0)), 2 * (p_f(1) - p_0(1)), 2 * (p_f(2) - p_0(2)), x(0),
      x(1), x(2);
  B << -p_0(0) * p_0(0) - p_0(1) * p_0(1) - p_0(2) * p_0(2) + p_m(0) * p_m(0) + p_m(1) * p_m(1) + p_m(2) * p_m(2),
      -p_0(0) * p_0(0) - p_0(1) * p_0(1) - p_0(2) * p_0(2) + p_f(0) * p_f(0) + p_f(1) * p_f(1) + p_f(2) * p_f(2), 1;
  pose_core_.block<3, 1>(0, 3) = A.inverse() * B;
  Eigen::Vector3f vector_0 = (p_0 - pose_core_.block<3, 1>(0, 3)).normalized();
  Eigen::Vector3f vector_f = (p_f - pose_core_.block<3, 1>(0, 3)).normalized();
  Eigen::Vector3f rotation_axis = vector_0.cross(vector_f);
  float theta = acos(vector_0.dot(vector_f));
  path_length_ = theta * radius_;
  t_path_ = path_length_ / task_max_vel_;
  t_slope_ = 0.;
  std::cout << "Circle radius: " << radius_ << std::endl;
  std::cout << "Circle center: " << pose_core_.block<3, 1>(0, 3).transpose() << std::endl;
  std::cout << "Arc angle: " << theta << " rad" << std::endl;
  std::cout << "Arc length: " << path_length_ << std::endl;
  std::cout << "Path total time: " << t_path_ << std::endl;
  std::cout << "Time of increase velocity / decrease velocity: " << t_slope_ << std::endl;
  return true;
}

bool TaskPath::RunLine(float t) {
  task_plan_.setZero();
  if (IsCruise_) {
    if (TrapezoidalVelocity(t)) {
      task_plan_.row(0) = TF2Pose(pose_final_);
      return true;
    }
  } else {
    if (TrapezoidalVelocityNoCruise(t)) {
      task_plan_.row(0) = TF2Pose(pose_final_);
      return true;
    }
  }
  float s = sigma_array_[0] / path_length_;  // s = sigma / arc_length
  Eigen::Quaternionf Q;
  Eigen::Quaternionf Q0(pose_start_.block<3, 3>(0, 0));
  Eigen::Quaternionf Q1(pose_final_.block<3, 3>(0, 0));
  Q = Q0.slerp(s, Q1);
  Q.normalized();
  pose_.block<3, 1>(0, 3) = pose_start_.block<3, 1>(0, 3) + pos_differ_ * s;
  pose_.block<3, 3>(0, 0) = Q.toRotationMatrix();
  task_plan_.row(0) = TF2Pose(pose_);
  task_plan_.row(1).head(3) = pos_differ_ * sigma_array_[1] / path_length_;
  task_plan_.row(2).head(3) = pos_differ_ * sigma_array_[2] / path_length_;
  // std::cout << "t_path_: " << t_path_ << std::endl;
  // std::cout << "t_slope_: " << t_slope_ << std::endl;
  // std::cout << "s: " << s << std::endl;
  // std::cout << "sigma_array_: " << sigma_array_[0] << " , " << sigma_array_[1] << " , " << sigma_array_[2] <<
  // std::endl; std::cout << "path_length_: " << path_length_ << std::endl;
  return false;
}

bool TaskPath::RunCircle(float time) {
  if (ConstantVelocity(time)) {
    return true;
  }
  float s = sigma_array_[0] / path_length_;  // s = sigma / arc_length
  Eigen::Vector3f t = Eigen::Vector3f(-sin(2 * M_PI * s), cos(2 * M_PI * s), 0.);
  Eigen::Vector3f n = Eigen::Vector3f(-2 * M_PI * cos(2 * M_PI * s), -2 * M_PI * sin(2 * M_PI * s), 0.).normalized();
  Eigen::Vector3f b = t.cross(n);
  Eigen::Matrix3f R;
  R.col(0) = t;
  R.col(1) = n;
  R.col(2) = b;
  pose_.block<3, 3>(0, 0) = pose_core_.block<3, 3>(0, 0) * R;
  pose_.block<3, 1>(0, 3) = pose_core_.block<3, 1>(0, 3) + radius_ * Eigen::Vector3f(cos(2 * M_PI * s), sin(2 * M_PI * s), 0.);
  task_plan_.row(0) = TF2Pose(pose_);
  task_plan_.row(1).head(3) = 2 * M_PI * radius_ * sigma_array_[1] * Eigen::Vector3f(-sin(2 * M_PI * s), cos(2 * M_PI * s), 0.);
  task_plan_.row(2).head(3) =
      -4 * M_PI * M_PI * radius_ * sigma_array_[1] * sigma_array_[1] * Eigen::Vector3f(cos(2 * M_PI * s), sin(2 * M_PI * s), 0.) +
      2 * M_PI * radius_ * sigma_array_[2] * Eigen::Vector3f(-sin(2 * M_PI * s), cos(2 * M_PI * s), 0.);
  return false;
}

void TaskPath::Reset() {
  IsDone_ = false;
  IsCruise_ = true;
  t_path_ = 0.;
  pose_.setIdentity();
  pose_start_.setIdentity();
  pose_final_.setIdentity();
  pose_core_.setIdentity();
  task_plan_.setZero();
  path_type_ = PathType::LINE;
  traj_type_ = TrajectoryType::Trapezoidal;
}

Eigen::Matrix<float, 3, 7> TaskPath::Get() { return task_plan_; }

Eigen::Matrix4f TaskPath::GetPathPose() { return pose_; }

Eigen::Matrix4f TaskPath::GetArcCenter() { return pose_core_; }

float TaskPath::GetPathTime() { return t_path_; }

bool TaskPath::TrapezoidalVelocity(float t) {
  // std::cout << "Trapezoidal Velocity t: " << t << std::endl;
  sigma_array_.fill(0.);
  if (t < t_slope_) {
    sigma_array_[0] = task_max_acc_ * t * t * 0.5;
    sigma_array_[1] = task_max_acc_ * t;
    sigma_array_[2] = task_max_acc_;
    // std::cout << "t < t_slope_" << std::endl;
  }
  if (t >= t_slope_ && t < t_path_ - t_slope_) {
    sigma_array_[0] = task_max_vel_ * t - task_max_vel_ * task_max_vel_ * 0.5 / task_max_acc_;
    sigma_array_[1] = task_max_vel_;
    sigma_array_[2] = 0.;
    // std::cout << "t >= t_slope_ && t < t_path_ - t_slope_" << std::endl;
  }
  if (t >= t_path_ - t_slope_ && t < t_path_) {
    sigma_array_[0] = -task_max_acc_ * (t - t_path_) * (t - t_path_) * 0.5 + task_max_vel_ * t_path_ - task_max_vel_ * task_max_vel_ / task_max_acc_;
    sigma_array_[1] = -task_max_acc_ * (t - t_path_);
    sigma_array_[2] = -task_max_acc_;
    // std::cout << "t >= t_path_ - t_slope_ && t < t_path_" << std::endl;
  }
  if (t >= t_path_) {
    sigma_array_[0] = path_length_;
    sigma_array_[1] = 0.;
    sigma_array_[2] = 0.;
    // std::cout << "t >= t_path_" << std::endl;
    return true;
  }
  return false;
}

bool TaskPath::TrapezoidalVelocityNoCruise(float t) {
  // std::cout << "Trapezoidal Velocity No Cruise t: " << t << std::endl;
  sigma_array_.fill(0.);
  if (t < t_slope_) {
    sigma_array_[0] = task_max_acc_ * t * t * 0.5;
    sigma_array_[1] = task_max_acc_ * t;
    sigma_array_[2] = task_max_acc_;
    // std::cout << "t < t_slope_" << std::endl;
  }
  if (t >= t_slope_ && t < t_path_) {
    sigma_array_[0] = task_max_acc_ * t_slope_ * t_slope_ * 0.5 +
                      (task_max_acc_ * t_slope_ + task_max_acc_ * t_slope_ - task_max_acc_ * (t - t_slope_)) * (t - t_slope_) * 0.5;
    sigma_array_[1] = task_max_acc_ * t_slope_ - task_max_acc_ * (t - t_slope_);
    sigma_array_[2] = -task_max_acc_;
    // std::cout << "t >= t_slope_ && t < t_path_" << std::endl;
  }
  if (t >= t_path_) {
    sigma_array_[0] = path_length_;
    sigma_array_[1] = 0.;
    sigma_array_[2] = 0.;
    // std::cout << "t >= t_path_" << std::endl;
    return true;
  }
  return false;
}

bool TaskPath::DoubleSVelocity(double sigma) {
  sigma_array_.fill(0.);
  return false;
}

bool TaskPath::ConstantVelocity(float t) {
  sigma_array_.fill(0.);
  if (t < t_path_) {
    sigma_array_[0] = task_max_vel_ * t;
    sigma_array_[1] = task_max_vel_;
    sigma_array_[2] = 0.;
  }
  if (t >= t_path_) {
    sigma_array_[0] = path_length_;
    sigma_array_[1] = 0.;
    sigma_array_[2] = 0.;
    return true;
  }
  return false;
}
