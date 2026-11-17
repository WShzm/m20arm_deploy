#ifndef __HAND_CONTROL_H__
#define __HAND_CONTROL_H__

#include "basic.h"

class HandControl {
 private:
  bool gripper_cmd_;  // True:Open, False:Close
  int dof_num_;
  Eigen::VectorXf q_, dq_, tor_, joint_pos_plan_, joint_vel_plan_, joint_pos_goal_;
  Eigen::VectorXf joint_pos_min_, joint_pos_max_, joint_vel_max_, joint_tor_max_;
  Eigen::Matrix<float, 1, 3> joint_cmd_;

 public:
  HandControl();
  ~HandControl();
  void Update(Eigen::VectorXf q, Eigen::VectorXf dq);
  bool Run(Eigen::Matrix<float, 1, 3> joint_plan);
  void Servo(bool gripper_cmd);
  void Reset();
  Eigen::Matrix<float, 1, 3> Get();
  float GetPos();
  float GetTor();
  void SafetyCheck();
  float CheckJointPos(int index, float value);
  float CheckJointVel(int index, float value);
  float CheckJointTor(int index, float value);
};

#endif /* __HAND_CONTROL_H__ */