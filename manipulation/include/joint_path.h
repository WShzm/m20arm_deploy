#ifndef __JOINT_PATH_H__
#define __JOINT_PATH_H__

#include "basic.h"

class JointPath {
 private:
  PathType path_type_;
  TrajectoryType traj_type_;
  float t_path_, joint_max_vel_, joint_max_acc_, joint_max_jerk_, joint_crusie_vel_;
  Eigen::Matrix<float, 7, 6> coefficients_;  // Quintic Coefficients
  Eigen::Matrix<float, 6, 1> joint_pos_start_, joint_pos_final_, joint_pos_differ_;
  Eigen::Matrix<float, 6, 3> joint_plan_;  // joint_pos_plan; joint_vel_plan; joint_acc_plan;

 public:
  JointPath();
  ~JointPath();
  bool Set(Eigen::Matrix<float, 6, 1> joint_pos_start, Eigen::Matrix<float, 6, 1> joint_pos_final);
  bool Run(float t);
  void Reset();
  Eigen::Matrix<float, 6, 3> Get();
  float GetPathTime();
  Eigen::Matrix<float, 6, 1> QuinticPolynomial(Eigen::Matrix<float, 6, 1> b, float t_f);
  Eigen::Vector3f QuinticTrajectory(Eigen::Matrix<float, 6, 1> a, float t);
};

#endif