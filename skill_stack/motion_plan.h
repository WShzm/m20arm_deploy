#ifndef _MOTION_PLAN_H_
#define _MOTION_PLAN_H_

#include "manipulation_types.h"
#include "arm_kinematics.h"
#include "trajectory_base.h"
#include "trajectory_hand.h"
#include <list>

namespace cm1_skill {


class MotionPlan {
 private:
  Status status_;
  PathType path_type_;
  float hand_pos, hand_pos_goal_;
  double t_start_;
  std::string module_name_;
  Eigen::Matrix<float, 6, 1> joint_pos_, joint_pos_goal_;
  Eigen::Matrix<float, 7, 1> task_pose_, task_pose_goal_;
  MoveCommand cmd_;
  std::shared_ptr<TrajectoryBase> p2p_traj_;
  std::shared_ptr<TrajectoryBase> lin_traj_;
  std::shared_ptr<TrajectoryBase> cir_traj_;
  std::shared_ptr<TrajectoryBase> rot_traj_;
  std::shared_ptr<TrajectoryBase> hand_traj_;
  std::shared_ptr<TrajectoryBase> current_traj_;
  std::list<MoveCommand> cmd_list_;
  DrLogger logger_;

 public:
  MotionPlan();
  ~MotionPlan();
  static std::unique_ptr<TrajectoryBase> CreateLinearTrajectory();
  static std::unique_ptr<TrajectoryBase> CreateCircleTrajectory();
  static bool PrepareCircleTarget(const Eigen::Matrix<float, 7, 1>& start, MoveCommand& goal);
  static bool PrepareRotation(const ArmKinematics& kinematics, MoveCommand& start, MoveCommand& goal);
  void Initialize(MoveCommand cmd);
  bool Set(MoveCommand cmd);
  void Run(double t);
  void Reset(MoveCommand cmd);
  double GetTime();
  Status GetStatus();
  bool HasPendingCommands() const { return !cmd_list_.empty(); }
  PathType GetPathType();
  MotionData Get();
  Eigen::Matrix<float, 7, 1> GetGoalPose() const { return task_pose_goal_; }
  Eigen::Matrix<float, 6, 1> GetGoalJoints() const { return joint_pos_goal_; }
  std::vector<Eigen::Matrix<float, 6, 1>> GetWaypoints();
  void PrintCMD();
};


}  // namespace cm1_skill
#endif  // _MOTION_PLAN_H_
