#ifndef __GRIPPER_PATH_H__
#define __GRIPPER_PATH_H__

#include "basic.h"

class GripperPath {
 private:
  PathType path_type_;
  GripperCommand cmd_;
  float t_path_, gripper_max_pos_, gripper_max_vel_, gripper_max_tor_, gripper_pos_start_, gripper_pos_final_;
  float gripper_pos_plan_, gripper_vel_plan_, gripper_tor_plan_;
  Eigen::Matrix<float, 1, 3> gripper_plan_;  // gripper_pos_plan; gripper_vel_plan; gripper_tor_plan;

 public:
  GripperPath();
  ~GripperPath();
  bool Set(GripperCommand cmd);
  bool Run(float t);
  void Reset();
  Eigen::Matrix<float, 1, 3> Get();
  float GetPathTime();
};

#endif /* __GRIPPER_PATH_H__ */