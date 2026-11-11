#ifndef _TRAJECTORY_LIN_H_
#define _TRAJECTORY_LIN_H_

#include "trajectory_base.h"

namespace cm1_skill {


class TrajectoryLIN : public TrajectoryBase {
 public:
  TrajectoryLIN(ArmType arm_type);
  ~TrajectoryLIN();
  bool Plan(MoveCommand cmd1, MoveCommand cmd2) override;
  bool Run(double t) override;
  void Reset();
  Eigen::Matrix<float, 3, 7> Get();

 private:
  double max_trans_vel_, max_rotat_vel_;
  double max_trans_acc_, max_rotat_acc_;
  double max_vel_scaling_factor_, max_acc_scaling_factor_;
  Eigen::Matrix<float, 4, 4> pose_start_, pose_final_;
  Eigen::Matrix<float, 3, 7> cartesian_plan_;  // task_pose; task_vel; task_acc;
  std::unique_ptr<KDL::Path> path_;
  std::unique_ptr<KDL::RotationalInterpolation> rot_interpo_;
  std::unique_ptr<KDL::VelocityProfile> vel_profile_;
  std::unique_ptr<KDL::Trajectory> traj_;
  // DrLogger logger_;

  float CalculateAngle(Eigen::Matrix<float, 7, 1> pose1, Eigen::Matrix<float, 7, 1> pose2);
};


}  // namespace cm1_skill
#endif  // _TRAJECTORY_LIN_H_