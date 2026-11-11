#ifndef _TRAJECTORY_ROT_H_
#define _TRAJECTORY_ROT_H_

#include "trajectory_base.h"

namespace cm1_skill {


class TrajectoryROT : public TrajectoryBase {
 public:
  TrajectoryROT(ArmType arm_type);
  ~TrajectoryROT() override = default;
  bool Plan(MoveCommand cmd1, MoveCommand cmd2) override;
  bool Run(double t) override;
  void Reset() override;
  Eigen::Matrix<float, 3, 7> Get() override;

 private:
  double min_rotat_angle_;
  double max_rotat_vel_;
  double max_rotat_acc_;
  double max_acc_scaling_factor;
  Eigen::Vector3f position_;
  Eigen::Matrix<float, 7, 1> final_pose_;
  Eigen::Matrix<float, 3, 7> cartesian_plan_;  // task_pose; task_vel; task_acc;
  KDL::RotationalInterpolation_SingleAxis rot_interpo_;
  KDL::VelocityProfile_Trap vel_profile_;
  // DrLogger logger_;
};


}  // namespace cm1_skill
#endif  // _TRAJECTORY_ROT_H_
