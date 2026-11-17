#ifndef __MOTION_TRAJECTORY_H__
#define __MOTION_TRAJECTORY_H__

#include "arm_kinematics.h"
#include "joint_path.h"
#include "task_path.h"
#include "gripper_path.h"
#include "drdds/core/drdds_core.h"

class MotionTrajectory
{
private:
  float t_run_, t_start_, t_end_;
  float gripper_pos_goal_;
  PathType path_type_;
  Eigen::Matrix<float, 6, 1> joint_pos_, joint_pos_goal_;
  Eigen::Matrix<float, 7, 1> task_pose_, task_pose_goal_;
  Eigen::Matrix<float, 6, 3> joint_plan_;   // joint_pos; joint_vel; joint_acc;
  Eigen::Matrix<float, 3, 7> task_plan_;    // task_pose; task_vel; task_acc;
  Eigen::Matrix<float, 1, 3> gripper_plan_; // gripper_pos; gripper_vel; gripper_tor;
  std::shared_ptr<TaskPath> task_path_ptr_;
  std::shared_ptr<JointPath> joint_path_ptr_;
  std::shared_ptr<GripperPath> grip_path_ptr_;
  // ChannelPath *path_pub_;  // Path data publisher

public:
  MotionTrajectory(MoveCommand cmd);
  ~MotionTrajectory();
  bool Set(MoveCommand cmd);
  bool Run(float t);
  void Reset(MoveCommand cmd);
  float GetTime();
  PathType GetPathType();
  Eigen::Matrix<float, 6, 3> GetJointPlan();
  Eigen::Matrix<float, 3, 7> GetTaskPlan();
  Eigen::Matrix<float, 1, 3> GetGripperPlan();
  std::vector<Eigen::Matrix<float, 7, 1>> GetWaypoints();
};

#endif // __MOTION_TRAJECTORY_H__