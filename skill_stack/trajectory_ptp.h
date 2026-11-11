#ifndef _TRAJECTORY_PTP_H_
#define _TRAJECTORY_PTP_H_

#include "trajectory_base.h"

namespace cm1_skill {


class TrajectoryPTP : public TrajectoryBase {
 public:
  TrajectoryPTP(ArmType arm_type);
  ~TrajectoryPTP();
  bool Plan(MoveCommand cmd1, MoveCommand cmd2) override;
  bool Run(double t) override;
  void Reset();
  Eigen::Matrix<float, 3, 7> Get();

 private:
  double joint_max_vel_, joint_max_acc_;
  Eigen::Matrix<float, 7, 1> joint_pos_start_, joint_pos_final_;
  Eigen::Matrix<float, 3, 7> joint_plan_;  // joint_pos_plan; joint_vel_plan; joint_acc_plan;
  std::array<KDL::VelocityProfile_Trap, 7> velocity_profiles_;
  // DrLogger logger_;
};


}  // namespace cm1_skill
#endif  // _TRAJECTORY_PTP_H_