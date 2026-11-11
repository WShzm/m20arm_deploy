#ifndef _TRAJECTORY_HAND_H_
#define _TRAJECTORY_HAND_H_

#include "trajectory_base.h"

namespace cm1_skill {


class TrajectoryHand : public TrajectoryBase {
 public:
  TrajectoryHand();
  ~TrajectoryHand();
  bool Plan(MoveCommand cmd1, MoveCommand cmd2) override;
  bool Run(double t) override;
  void Reset();
  Eigen::Matrix<float, 3, 7> Get() override;

 private:
  float joint_max_vel_, joint_max_acc_;
  Eigen::Matrix<float, 1, 1> joint_pos_start_, joint_pos_final_;
  Eigen::Matrix<float, 3, 1> joint_plan_;
  std::vector<std::unique_ptr<KDL::VelocityProfile_Trap>> velocity_profile_;
};


}  // namespace cm1_skill
#endif  // _TRAJECTORY_HAND_H_
