#include "trajectory_cir.h"

namespace cm1_skill {


// TrajectoryCIR::TrajectoryCIR(ArmType arm_type) : logger_(std::string(magic_enum::enum_name(arm_type))) {
TrajectoryCIR::TrajectoryCIR(ArmType arm_type) {
  module_name_ = "TrajectoryCIRModule";
  equivalent_radius_ = 0.0;
  max_trans_vel_ = 1.0;
  max_rotat_vel_ = 1.0;
  max_trans_acc_ = 0.5;
  max_rotat_acc_ = 0.5;
  max_vel_scaling_factor_ = 0.4;
  max_acc_scaling_factor_ = 0.2;
  equivalent_radius_ = max_trans_vel_ / max_rotat_vel_;
  arc_angle_ = 0.0;

  pose_.setIdentity();
  pose_start_.setIdentity();
  pose_final_.setIdentity();
  pose_constraint_.setIdentity();
  circle_center_.setZero();
  circle_plane_normal_.setZero();
  circle_start_radius_.setZero();
  radial_start_orientation_.setIdentity();
  cartesian_plan_.setZero();
  velocity_profile_.SetMax(max_vel_scaling_factor_ * max_trans_vel_, max_acc_scaling_factor_ * max_trans_acc_);
}

TrajectoryCIR::~TrajectoryCIR() {}

bool TrajectoryCIR::Plan(MoveCommand cmd1, MoveCommand cmd2) {
  t_traj_ = 0.0;
  radius_ = 0.0;
  arc_angle_ = 0.0;
  path_.reset();

  interpolate_orientation_ = cmd2.circle_interpolate_orientation;
  if (interpolate_orientation_) {
    if (cmd2.constraint_type != ConstraintType::Center || !IsValidPose(cmd1.cart_pose_cmd) || !IsValidPose(cmd2.cart_pose_cmd))
      return false;
    start_orientation_ = PoseQuaternion(cmd1.cart_pose_cmd).cast<double>().normalized();
    end_orientation_ = PoseQuaternion(cmd2.cart_pose_cmd).cast<double>().normalized();
  }

  pose_start_ = Pose2TF(cmd1.cart_pose_cmd);
  pose_final_ = Pose2TF(cmd2.cart_pose_cmd);
  pose_constraint_ = Pose2TF(cmd2.cart_constraint);

  KDL::Frame kdl_pose_start, kdl_pose_final;
  transformEigenToKDL(pose_start_.cast<double>(), kdl_pose_start);
  transformEigenToKDL(pose_final_.cast<double>(), kdl_pose_final);

  Eigen::Vector3f pos_constraint = pose_constraint_.block(0, 3, 3, 1);
  KDL::Vector kdl_pos_constraint(pos_constraint.x(), pos_constraint.y(), pos_constraint.z());

  // pass the ratio of translational by rotational vel_plan as equivalent radius to get a trajectory with rotational speed,
  // if no (or very little) translational distance
  // The KDL::Path implementation chooses the motion with the longer duration (translation vs. rotation)
  // and uses equivalent_radius_ as scaling factor between the distances.

  try {
    if (cmd2.constraint_type == ConstraintType::Center) {
      path_ = CircleWithCenter(kdl_pose_start, kdl_pose_final, kdl_pos_constraint);
    } else {
      path_ = CircleWithInterim(kdl_pose_start, kdl_pose_final, kdl_pos_constraint);
    }
  } catch (KDL::Error_MotionPlanning_Circle_No_Plane& e) {
    std::ostringstream os;
    os << "Failed to create path object for circle." << e.Description();
    std::cout << os.str() << std::endl;
    return false;
  } catch (KDL::Error_MotionPlanning_Circle_ToSmall& e) {
    std::ostringstream os;
    os << "Failed to create path object for circle." << e.Description();
    std::cout << os.str() << std::endl;
    return false;
  } catch (ErrorMotionPlanningCenterPointDifferentRadius& e) {
    std::ostringstream os;
    os << "Failed to create path object for circle." << e.Description();
    std::cout << os.str() << std::endl;
    return false;
  } catch (KDL::Error_MotionPlanning& e) {
    std::ostringstream os;
    os << "Failed to create path object for circle. " << e.Description();
    std::cout << os.str() << std::endl;
    return false;
  }

  if (path_ == nullptr) {
    std::cout << module_name_ << " | PlanFunction" << std::endl;
    std::cout << "Failed to create path object for circle. Path pointer is null." << std::endl;
    return false;
  }

  const double path_length = path_->PathLength();
  if (!std::isfinite(path_length) || path_length <= std::numeric_limits<double>::epsilon()) {
    std::cout << module_name_ << " | PlanFunction" << std::endl;
    std::cout << "Circle path length must be finite and positive." << std::endl;
    path_.reset();
    return false;
  }

  const double angular_path_scale = arc_angle_ / path_length;
  const double max_path_velocity = std::min(max_vel_scaling_factor_ * max_trans_vel_, max_vel_scaling_factor_ * max_rotat_vel_ / angular_path_scale);
  const double max_path_acceleration =
      std::min(max_acc_scaling_factor_ * max_trans_acc_, max_acc_scaling_factor_ * max_rotat_acc_ / angular_path_scale);
  velocity_profile_.SetMax(max_path_velocity, max_path_acceleration);
  velocity_profile_.SetProfile(0.0, path_length);
  t_traj_ = velocity_profile_.Duration();
  if (!std::isfinite(t_traj_) || t_traj_ <= 0.0) {
    std::cout << module_name_ << " | PlanFunction" << std::endl;
    std::cout << "Circle trajectory duration must be finite and positive." << std::endl;
    path_.reset();
    t_traj_ = 0.0;
    return false;
  }

  if (interpolate_orientation_) {
    const Eigen::AngleAxisd rotation(end_orientation_ * start_orientation_.conjugate());
    rotation_per_radian_ = rotation.axis() * (rotation.angle() / arc_angle_);
    // Build and time the reference positional path first, then use the requested
    // orientation for the terminal hold as well as for samples along that path.
    pose_final_.block<3, 3>(0, 0) = end_orientation_.toRotationMatrix().cast<float>();
  }
  return true;
}

bool TrajectoryCIR::Run(double t) {
  if (t > t_traj_ + t_tail_) {
    return true;
  }
  cartesian_plan_.fill(std::numeric_limits<float>::quiet_NaN());
  if (t < t_traj_) {
    Eigen::Matrix<double, 4, 4> T_plan = Eigen::Matrix<double, 4, 4>::Identity();
    Eigen::Matrix<double, 6, 1> vel_plan = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> acc_plan = Eigen::Matrix<double, 6, 1>::Zero();
    const double path_pos = velocity_profile_.Pos(t);
    const double path_vel = velocity_profile_.Vel(t);
    const double path_acc = velocity_profile_.Acc(t);

    transformKDLToEigen(path_->Pos(path_pos), T_plan);
    twistKDLToEigen(path_->Vel(path_pos, path_vel), vel_plan);
    twistKDLToEigen(path_->Acc(path_pos, path_vel, path_acc), acc_plan);

    const Eigen::Vector3d position = T_plan.block<3, 1>(0, 3);
    const Eigen::Vector3d radius = position - circle_center_;
    T_plan.block<3, 3>(0, 0) = RadialOrientation(position);
    vel_plan.tail<3>() = radius.cross(vel_plan.head<3>()) / radius.squaredNorm();
    acc_plan.tail<3>() = radius.cross(acc_plan.head<3>()) / radius.squaredNorm();

    if (interpolate_orientation_) {
      const double angle = std::atan2(circle_start_radius_.cross(radius).norm(), circle_start_radius_.dot(radius));
      const double progress = std::clamp(angle / arc_angle_, 0., 1.);
      T_plan.block<3, 3>(0, 0) = start_orientation_.slerp(progress, end_orientation_).normalized().toRotationMatrix();
      const double angular_speed = circle_plane_normal_.dot(vel_plan.tail<3>());
      const double angular_acceleration = circle_plane_normal_.dot(acc_plan.tail<3>());
      vel_plan.tail<3>() = angular_speed * rotation_per_radian_;
      acc_plan.tail<3>() = angular_acceleration * rotation_per_radian_;
    }

    cartesian_plan_.row(0) = TF2Pose(T_plan.cast<float>());
    cartesian_plan_.row(1).head<6>() = vel_plan.cast<float>();
    cartesian_plan_.row(2).head<6>() = acc_plan.cast<float>();
  }
  if (t >= t_traj_ && t <= t_traj_ + t_tail_) {
    cartesian_plan_.row(0) = TF2Pose(pose_final_);
    cartesian_plan_.row(1).setZero();
    cartesian_plan_.row(2).setZero();
  }
  return false;
}

void TrajectoryCIR::Reset() {
  t_traj_ = 0.;
  pose_.setIdentity();
  pose_start_.setIdentity();
  pose_final_.setIdentity();
  pose_constraint_.setIdentity();
  cartesian_plan_.setZero();
  radius_ = 0.0F;
  arc_angle_ = 0.0;
  circle_center_.setZero();
  circle_plane_normal_.setZero();
  circle_start_radius_.setZero();
  radial_start_orientation_.setIdentity();
  interpolate_orientation_ = false;
  start_orientation_.setIdentity();
  end_orientation_.setIdentity();
  rotation_per_radian_.setZero();
  path_.reset();
}

Eigen::Matrix<float, 3, 7> TrajectoryCIR::Get() { return cartesian_plan_; }

std::unique_ptr<KDL::Path> TrajectoryCIR::CircleWithCenter(const KDL::Frame& start_pose, const KDL::Frame& final_pose,
                                                           const KDL::Vector& center_point) {
  double a = (start_pose.p - center_point).Norm();
  double b = (final_pose.p - center_point).Norm();
  double c = (start_pose.p - final_pose.p).Norm();

  if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c) || a <= MAX_COLINEAR_NORM || b <= MAX_COLINEAR_NORM || c <= MAX_COLINEAR_NORM) {
    throw KDL::Error_MotionPlanning_Circle_ToSmall();
  }
  if (std::fabs(a - b) > MAX_RADIUS_DIFF) {
    throw ErrorMotionPlanningCenterPointDifferentRadius();
  }
  radius_ = 0.5 * (a + b);

  // compute the rotation angle
  arc_angle_ = Cosines(a, b, c);
  if (!std::isfinite(arc_angle_) || arc_angle_ <= MAX_COLINEAR_NORM) {
    throw KDL::Error_MotionPlanning_Circle_ToSmall();
  }

  Eigen::Vector3d start_radius;
  Eigen::Vector3d final_radius;
  transformKDLToEigen(center_point, circle_center_);
  transformKDLToEigen(start_pose.p - center_point, start_radius);
  transformKDLToEigen(final_pose.p - center_point, final_radius);
  circle_plane_normal_ = start_radius.cross(final_radius);
  const double normal_norm = circle_plane_normal_.norm();
  if (!std::isfinite(normal_norm) || normal_norm <= MAX_COLINEAR_NORM) {
    throw KDL::Error_MotionPlanning_Circle_No_Plane();
  }
  circle_plane_normal_ /= normal_norm;
  ConfigureRadialOrientation();

  KDL::Frame radial_start_pose;
  KDL::Frame radial_final_pose;
  transformEigenToKDL(pose_start_.cast<double>(), radial_start_pose);
  transformEigenToKDL(pose_final_.cast<double>(), radial_final_pose);

  auto rot_interpo = std::make_unique<KDL::RotationalInterpolation_SingleAxis>();
  const double original_epsilon = KDL::epsilon;
  KDL::epsilon = MAX_COLINEAR_NORM;
  try {
    auto circle = std::make_unique<KDL::Path_Circle>(radial_start_pose, center_point, final_pose.p, radial_final_pose.M, arc_angle_,
                                                     rot_interpo.get(), equivalent_radius_, true /* take ownership of RotationalInterpolation */);
    rot_interpo.release();
    KDL::epsilon = original_epsilon;
    return circle;
  } catch (...) {
    KDL::epsilon = original_epsilon;
    throw;
  }
}

std::unique_ptr<KDL::Path> TrajectoryCIR::CircleWithInterim(const KDL::Frame& start_pose, const KDL::Frame& final_pose,
                                                            const KDL::Vector& interim_point) {
  // compute the center point from interim point
  // triangle edges
  const KDL::Vector t = interim_point - start_pose.p;
  const KDL::Vector u = final_pose.p - start_pose.p;
  const KDL::Vector v = final_pose.p - interim_point;
  // triangle normal
  const KDL::Vector w = t * u;  // cross product

  // circle center
  if (w.Norm() < MAX_COLINEAR_NORM) {
    throw KDL::Error_MotionPlanning_Circle_No_Plane();
  }
  const KDL::Vector center_point = start_pose.p + (u * dot(t, t) * dot(u, v) - t * dot(u, u) * dot(t, v)) * 0.5 / pow(w.Norm(), 2);

  // compute the rotation angle
  // triangle edges
  const KDL::Vector t_center = center_point - start_pose.p;
  const KDL::Vector v_center = final_pose.p - center_point;
  double a = t_center.Norm();
  double b = v_center.Norm();
  double c = u.Norm();
  if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c) || a <= MAX_COLINEAR_NORM || b <= MAX_COLINEAR_NORM || c <= MAX_COLINEAR_NORM) {
    throw KDL::Error_MotionPlanning_Circle_ToSmall();
  }
  radius_ = static_cast<float>(0.5 * (a + b));
  arc_angle_ = Cosines(a, b, c);
  if (!std::isfinite(arc_angle_) || arc_angle_ <= MAX_COLINEAR_NORM) {
    throw KDL::Error_MotionPlanning_Circle_ToSmall();
  }

  KDL::Vector kdl_aux_point(interim_point);

  // if the angle at the interim is an acute angle (<90deg), rotation angle is an obtuse angle (>90deg)
  // in this case using the interim as auxiliary point for KDL::Path_Circle can lead to a path in the wrong direction
  double interim_angle = Cosines(t.Norm(), v.Norm(), u.Norm());
  if (interim_angle < M_PI / 2) {
    arc_angle_ = 2 * M_PI - arc_angle_;

    // exclude that the goal is not colinear with start and center, then use the
    // opposite of the goal as auxiliary point
    if ((t_center * v_center).Norm() > MAX_COLINEAR_NORM) {
      kdl_aux_point = 2 * center_point - final_pose.p;
    }
  }

  transformKDLToEigen(center_point, circle_center_);
  transformKDLToEigen(w, circle_plane_normal_);
  const double normal_norm = circle_plane_normal_.norm();
  if (!std::isfinite(normal_norm) || normal_norm <= MAX_COLINEAR_NORM) {
    throw KDL::Error_MotionPlanning_Circle_No_Plane();
  }
  circle_plane_normal_ /= normal_norm;
  ConfigureRadialOrientation();

  KDL::Frame radial_start_pose;
  KDL::Frame radial_final_pose;
  transformEigenToKDL(pose_start_.cast<double>(), radial_start_pose);
  transformEigenToKDL(pose_final_.cast<double>(), radial_final_pose);

  auto rot_interpo = std::make_unique<KDL::RotationalInterpolation_SingleAxis>();
  auto circle = std::make_unique<KDL::Path_Circle>(radial_start_pose, center_point, kdl_aux_point, radial_final_pose.M, arc_angle_, rot_interpo.get(),
                                                   equivalent_radius_, true /* take ownership of RotationalInterpolation */);
  rot_interpo.release();
  return circle;
}

double TrajectoryCIR::Cosines(const double a, const double b, const double c) {
  if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c) || a <= 0.0 || b <= 0.0) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return std::acos(std::clamp((a * a + b * b - c * c) / (2.0 * a * b), -1.0, 1.0));
}

void TrajectoryCIR::ConfigureRadialOrientation() {
  circle_start_radius_ = pose_start_.block<3, 1>(0, 3).cast<double>() - circle_center_;
  radial_start_orientation_ = pose_start_.block<3, 3>(0, 0).cast<double>();
  pose_start_.block<3, 3>(0, 0) = radial_start_orientation_.cast<float>();
  pose_final_.block<3, 3>(0, 0) = RadialOrientation(pose_final_.block<3, 1>(0, 3).cast<double>()).cast<float>();
}

Eigen::Matrix3d TrajectoryCIR::RadialOrientation(const Eigen::Vector3d& position) const {
  const Eigen::Vector3d radius = position - circle_center_;
  double angle = std::atan2(circle_plane_normal_.dot(circle_start_radius_.cross(radius)), circle_start_radius_.dot(radius));
  return Eigen::AngleAxisd(angle, circle_plane_normal_).toRotationMatrix() * radial_start_orientation_;
}

}  // namespace cm1_skill
