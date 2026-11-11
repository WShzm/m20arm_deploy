#ifndef CM1SKILL_ARM_CONTROL_H
#define CM1SKILL_ARM_CONTROL_H

#include "arm_kinematics.h"
#include "manipulation_types.h"

namespace cm1_skill {


class ArmControl {
 private:
  Status status_;
  std::string module_name_;
  Eigen::Matrix<float, 3, 6> joint_plan_;  // joint position, velocity and acceleration
  Eigen::Matrix<float, 6, 1> joint_tor_ffd_, joint_tor_gra_;
  std::shared_ptr<ArmKinematics> kine_ptr;
  DrLogger logger_;

 public:
  explicit ArmControl(ArmType arm_type, std::shared_ptr<ArmKinematics> kine_ptr);
  ~ArmControl();
  void Update(Eigen::Matrix<float, 6, 1> q, Eigen::Matrix<float, 6, 1> dq);
  bool Run(MotionData motion_plan, PathType path_type);
  Eigen::Matrix<float, 3, 6> Get();
  void Reset();
  Status GetStatus();
  Eigen::Matrix<float, 7, 1> GetPose();
  Eigen::Matrix<float, 7, 1> FK(Eigen::Matrix<float, 6, 1> q);
  bool IK(Eigen::Matrix<float, 7, 1> pose, Eigen::Ref<Eigen::Matrix<float, 6, 1>> q);
};


}  // namespace cm1_skill
#endif  // CM1SKILL_ARM_CONTROL_H
