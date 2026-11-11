#ifndef _TRAJECTORY_BASE_H_
#define _TRAJECTORY_BASE_H_

#include "manipulation_types.h"
#include "geometry_utils.hpp"
#include <algorithm>
#include <cmath>
#include <type_traits>
#include <kdl/path_line.hpp>
#include <kdl/frames.hpp>
#include <kdl/frames_io.hpp>
#include <kdl/trajectory.hpp>
#include <kdl/trajectory_segment.hpp>
#include <kdl/trajectory_stationary.hpp>
#include <kdl/trajectory_composite.hpp>
#include <kdl/velocityprofile_trap.hpp>
#include <kdl/path_roundedcomposite.hpp>
#include <kdl/rotational_interpolation_sa.hpp>
#include <kdl/utilities/error.h>
#include <kdl/utilities/utility.h>

namespace cm1_skill {


class TrajectoryBase {
 public:
  TrajectoryBase();
  virtual ~TrajectoryBase();
  virtual bool Plan(MoveCommand cmd1, MoveCommand cmd2) = 0;
  virtual bool Run(double t) = 0;
  // Reference planner buffer; MotionPlan exposes six arm columns or one hand
  // column to the CM1 controllers, and seven columns for Cartesian samples.
  virtual Eigen::Matrix<float, 3, 7> Get() = 0;
  virtual void Reset() = 0;
  double GetTrajectoryTime() const;
  double MotionDuration() const { return t_traj_; }
  double TailTime() const { return t_tail_; }

 protected:
  double t_traj_ = 0.;
  double t_tail_ = .5;
  bool planned_ = false;
  std::string module_name_;
  Eigen::Translation3d offset;
  Eigen::Isometry3d start_pose, goal_pose;
  DrLogger logger_;
};

// Forward declarations avoid including derived planners from their base header.
class TrajectoryPTP;
class TrajectoryCIR;

// Shared execution policy. Geometry and orientation are computed by the planners;
// both commands and samples use native wxyz poses without convention conversion.
template <typename Planner>
class ExecutedTrajectory : public Planner {
 public:
  explicit ExecutedTrajectory(ArmType arm_type = CM1ARM) : Planner(arm_type) { Reset(); }

  bool Plan(MoveCommand start, MoveCommand goal) override {
    Reset();
    if constexpr (std::is_same_v<Planner, TrajectoryPTP>) {
      if (!start.joint_pos_cmd.allFinite() || !goal.joint_pos_cmd.allFinite() ||
          start.joint_pos_cmd(6) != 0.f || goal.joint_pos_cmd(6) != 0.f) return false;
      if (start.joint_pos_cmd == goal.joint_pos_cmd) {
        output_.row(0) = goal.joint_pos_cmd.transpose();
        this->planned_ = true;
        stationary_ = true;
        return true;
      }
    } else {
      if (!IsValidPose(start.cart_pose_cmd) || !IsValidPose(goal.cart_pose_cmd)) return false;
      if constexpr (std::is_same_v<Planner, TrajectoryCIR>) {
        if (!goal.cart_constraint.head<3>().allFinite() ||
            (goal.constraint_type != ConstraintType::Center && goal.constraint_type != ConstraintType::Interim)) return false;
      }
    }
    if (!Planner::Plan(start, goal) || !std::isfinite(this->t_traj_) || this->t_traj_ <= 0.) {
      Reset();
      return false;
    }
    this->planned_ = true;
    return true;
  }

  bool Run(double time) override {
    if (!this->planned_ || !std::isfinite(time)) return false;
    if (stationary_) return time >= 0.;
    Planner::Run(std::clamp(time, 0., this->GetTrajectoryTime()));
    output_ = Planner::Get();
    if constexpr (!std::is_same_v<Planner, TrajectoryPTP>)
      output_(1, 6) = output_(2, 6) = 0.f;  // Unused padding; PathType identifies the sample.
    if constexpr (std::is_same_v<Planner, TrajectoryCIR>) return time > this->GetTrajectoryTime();
    return time >= this->GetTrajectoryTime();
  }

  Eigen::Matrix<float, 3, 7> Get() override { return output_; }

  void Reset() override {
    Planner::Reset();
    this->t_traj_ = 0.;  // Preserve the tail duration configured by TrajectoryBase.
    this->planned_ = stationary_ = false;
    output_.setZero();
  }

 protected:
  Eigen::Matrix<float, 3, 7> output_ = Eigen::Matrix<float, 3, 7>::Zero();

 private:
  bool stationary_ = false;
};


}  // namespace cm1_skill
#endif  // _TRAJECTORY_BASE_H_
