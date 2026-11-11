#ifndef CM1SKILL_HAND_CONTROL_H
#define CM1SKILL_HAND_CONTROL_H

#include "manipulation_types.h"

namespace cm1_skill {


class HandControl {
 private:
  bool gripper_cmd_;  // True:Open, False:Close
  int dof_num_;
  Status status_;
  std::string module_name_;
  Eigen::Matrix<float, -1, 1> q_, dq_, tor_, joint_pos_plan_, joint_vel_plan_, joint_pos_goal_;
  Eigen::Matrix<float, -1, 1> joint_pos_min_, joint_pos_max_, joint_vel_max_, joint_tor_max_;
  Eigen::Matrix<float, 3, -1> joint_cmd_;
  DrLogger logger_;

 public:
  HandControl(HandType hand_type);
  ~HandControl();
  void Update(Eigen::Matrix<float, -1, 1> q, Eigen::Matrix<float, -1, 1> dq);
  bool Run(Eigen::Matrix<float, 3, -1> joint_plan);
  void Reset();
  bool Check();
  Status GetStatus();
  Eigen::Matrix<float, 3, -1> Get();
  float GetPos();
  float GetTor();
  float CheckJointPos(int index, float value);
  float CheckJointVel(int index, float value);
  float CheckJointTor(int index, float value);
};


}  // namespace cm1_skill
#endif /* CM1SKILL_HAND_CONTROL_H */
