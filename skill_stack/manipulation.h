#ifndef CM1SKILL_MANIPULATION_H
#define CM1SKILL_MANIPULATION_H

#include "manipulation_types.h"
#include "arm_control.h"
#include "hand_control.h"
#include "motion_plan.h"

namespace cm1_skill {


class Manipulation {
 private:
  const double MIN_MOVEMENT = 0.01;
  bool IsInit_;
  Status status_;
  int dof_num_, arm_dof_num_, hand_dof_num_;
  double t_;
  std::string module_name_;
  Eigen::Matrix<float, 3, -1> joint_plan_;  // 3x6 arm, optionally followed by J7.
  Eigen::Matrix<float, 6, 1> arm_pos_init_, arm_pos_goal_;
  Eigen::Matrix<float, 7, 1> arm_pose_init_, arm_pose_goal_;  // x, y, z, qw, qx, qy, qz
  Eigen::Matrix<float, -1, 1> joint_pos_init_;
  std::shared_ptr<ArmControl> arm_ptr_;
  std::shared_ptr<HandControl> hand_ptr_;
  std::shared_ptr<MotionPlan> motion_ptr_;
  DrLogger logger_;

 public:
  // The arm model is always six-axis; the independent hand is configured here.
  Manipulation(ArmType arm_type, std::shared_ptr<ArmKinematics> kine_ptr, int hand_dof = 0);
  ~Manipulation();
  // An empty position target starts the hold and first trajectory at the measured pose.
  void Initialize(double t, const Eigen::VectorXf& q, const Eigen::VectorXf& dq,
                  const Eigen::VectorXf& position_target = {});
  bool Set(MoveCommand cmd);  // Enqueue a six-axis joint/Cartesian or independent gripper command.
  // Solve one Cartesian target once, then enqueue the resulting joint-space command.
  bool SetPose(const Eigen::Matrix<float, 7, 1>& pose);
  void Run(double t, Eigen::Matrix<float, -1, 1> q, Eigen::Matrix<float, -1, 1> dq);
  void Reset();
  Status GetStatus();
  bool HasPendingCommands() const { return motion_ptr_->HasPendingCommands(); }
  bool GetInit();
  int GetDoF();
  int GetArmDoF();
  int GetHandDoF();
  Eigen::Matrix<float, 3, -1> Get();  // 3x(6 + optional hand): position, velocity, feed-forward torque
  Eigen::Matrix<float, 7, 1> GetPose();
  Eigen::Matrix<float, 7, 1> GetGoalPose() const { return motion_ptr_->GetGoalPose(); }

 private:
  void InitializeHold(double t, const Eigen::VectorXf& position_target);
};


}  // namespace cm1_skill
#endif /* CM1SKILL_MANIPULATION_H */
