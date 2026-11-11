#ifndef _TRAJECTORY_CIR_H_
#define _TRAJECTORY_CIR_H_

#include "trajectory_base.h"
#include <kdl/path.hpp>
#include <kdl/path_circle.hpp>
#include <kdl/rotational_interpolation_sa.hpp>
#include <kdl/utilities/error.h>
#include <kdl/velocityprofile_trap.hpp>

namespace cm1_skill {


class TrajectoryCIR : public TrajectoryBase {
 private:
  double Cosines(const double a, const double b, const double c);
  void ConfigureRadialOrientation();
  Eigen::Matrix3d RadialOrientation(const Eigen::Vector3d& position) const;
  std::unique_ptr<KDL::Path> CircleWithInterim(const KDL::Frame& start_pose, const KDL::Frame& final_pose, const KDL::Vector& interim_point);
  std::unique_ptr<KDL::Path> CircleWithCenter(const KDL::Frame& start_pose, const KDL::Frame& final_pose, const KDL::Vector& center_point);

 public:
  TrajectoryCIR(ArmType arm_type);
  ~TrajectoryCIR();
  bool Plan(MoveCommand cmd1, MoveCommand cmd2) override;
  bool Run(double t) override;
  void Reset();
  Eigen::Matrix<float, 3, 7> Get();

 private:
  static constexpr double MAX_RADIUS_DIFF{1e-2};
  static constexpr double MAX_COLINEAR_NORM{1e-5};
  double max_trans_vel_, max_rotat_vel_;
  double max_trans_acc_, max_rotat_acc_;
  double max_vel_scaling_factor_, max_acc_scaling_factor_;
  double equivalent_radius_;
  double radius_;
  double arc_angle_;
  Eigen::Vector3d circle_center_, circle_plane_normal_, circle_start_radius_;
  Eigen::Matrix3d radial_start_orientation_;
  // CM1 keeps the input tool orientation; center arcs may interpolate a taught goal.
  bool interpolate_orientation_ = false;
  Eigen::Quaterniond start_orientation_ = Eigen::Quaterniond::Identity();
  Eigen::Quaterniond end_orientation_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d rotation_per_radian_ = Eigen::Vector3d::Zero();
  Eigen::Matrix<float, 4, 4> pose_, pose_start_, pose_final_, pose_constraint_;
  Eigen::Matrix<float, 3, 7> cartesian_plan_;  // task_pose; task_vel; task_acc;
  std::unique_ptr<KDL::Path> path_;
  KDL::VelocityProfile_Trap velocity_profile_;
  // DrLogger logger_;
};

class ErrorMotionPlanningCenterPointDifferentRadius : public KDL::Error_MotionPlanning {
 public:
  const char* Description() const override {
    return "Distances between start-center and goal-center are different."
           " A circle cannot be created.";
  }
  int GetType() const override { return ERROR_CODE_CENTER_POINT_DIFFERENT_RADIUS; }  // LCOV_EXCL_LINE

 private:
  static constexpr int ERROR_CODE_CENTER_POINT_DIFFERENT_RADIUS{3006};
};


}  // namespace cm1_skill
#endif  // _TRAJECTORY_CIR_H_
