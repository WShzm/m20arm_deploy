#ifndef __TASK_PATH_H__
#define __TASK_PATH_H__

#include "basic.h"

class TaskPath {
 private:
  TrajectoryType traj_type_;
  PathType path_type_;
  bool IsDone_, IsCruise_;
  float t_path_, t_slope_, t_acc_;
  float radius_;
  float path_length_, task_max_vel_, task_max_acc_, task_max_jerk_, task_crusie_vel_;
  std::array<float, 3> sigma_array_;  // [/sigma \\ \dot{\sigma} \\ \ddot{sigma}], sigma \in [0,arc_length]
  Eigen::Vector3f pos_differ_, vel_differ_, acc_differ_;
  Eigen::Matrix4f pose_, pose_start_, pose_final_, pose_core_;
  Eigen::Matrix<float, 3, 7> task_plan_;  // task_pose; task_vel; task_acc;

 public:
  TaskPath();
  ~TaskPath();
  bool SetLine(Eigen::Matrix4f pose_start, Eigen::Matrix4f pose_final);
  bool SetCircle(Eigen::Matrix4f pose_start, Eigen::Matrix4f pose_core, Eigen::Matrix4f pose_final);
  bool Run(float t);
  bool SetLine();
  bool SetCircle();
  bool RunLine(float t);
  bool RunCircle(float time);
  void Reset();
  Eigen::Matrix<float, 3, 7> Get();
  Eigen::Matrix4f GetPathPose();
  Eigen::Matrix4f GetArcCenter();
  float GetPathTime();
  bool TrapezoidalVelocity(float t);
  bool TrapezoidalVelocityNoCruise(float t);
  bool DoubleSVelocity(double sigma);
  bool ConstantVelocity(float t);
};

#endif