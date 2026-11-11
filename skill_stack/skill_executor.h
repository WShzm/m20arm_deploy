#ifndef CM1_SKILL_EXECUTOR_H_
#define CM1_SKILL_EXECUTOR_H_

#include "manipulation.h"
#include "skill_types.h"

namespace cm1_skill {


class ControlParameters;

// Owned and called exclusively by MotionControlWorker's existing thread.
class SkillExecutor {
 public:
  struct Step {
    SkillStage stage;
    MoveCommand command;
  };
  SkillExecutor(Manipulation& manipulation, std::shared_ptr<ArmKinematics> kinematics, const ControlParameters& parameters);
  bool Start(const SkillRequest& request, double t, const Eigen::VectorXf& q, const Eigen::VectorXf& dq);
  bool Approach(const Eigen::Matrix<double, 6, 1>& target_pose);
  bool OpenGripper();
  bool CloseGripper();
  bool OpenDoor(const Eigen::Matrix<double, 6, 1>& target_pose);
  bool MoveRelative(const Eigen::Matrix<double, 6, 1>& delta_target_pose);
  bool TurnKnob(const Eigen::Matrix<double, 6, 1>& target_pose);
  bool PressButton(const SkillRequest& request);
  bool CloseDoor();
  void ClearDoorReference();
  void SetDoorReference(const Eigen::Matrix<double, 6, 1>& closed, const Eigen::Matrix<double, 6, 1>& opened);
  bool MoveSequence(const std::vector<Eigen::Matrix<double, 6, 1>>& target_poses);
  void Update(double t, const Eigen::VectorXf& q, const Eigen::VectorXf& dq);
  void Finish(SkillStatus status, const std::string& message);
  bool Active() const { return active_; }
  const SkillReport& Report() const { return report_; }
  const std::vector<Step>& Steps() const { return steps_; }

 private:
  bool PrepareJoint(const Eigen::Matrix<float, 6, 1>& joints, MoveCommand& command);
  bool PrepareApproach(const Eigen::Matrix<float, 7, 1>& pose, MoveCommand& command);
  bool PrepareCartesian(MoveCommand& command, bool check_joint_continuity = false, int samples = 64);
  bool InLimits(const Eigen::Matrix<float, 6, 1>& joints) const;
  bool PrepareCurrentStep(double t, const Eigen::VectorXf& q, const Eigen::VectorXf& dq);
  void LogToleranceViolations(const Eigen::VectorXf& q) const;
  bool AdvanceStep();
  bool PrepareDoorCircle(MoveCommand& command, bool reverse);
  bool PrepareDepartureCircle(MoveCommand& command);
  MoveCommand LowerTool(const Eigen::Matrix<float, 7, 1>& pose) const;
  MoveCommand Retreat(const Eigen::Matrix<float, 7, 1>& pose) const;
  static Eigen::Matrix<float, 7, 1> ToPose(const Eigen::Matrix<double, 6, 1>& target);

  Manipulation& manipulation_;
  std::shared_ptr<ArmKinematics> kinematics_;
  const SkillParameters parameters_;
  Eigen::Matrix<float, 6, 1> zero_joints_;
  std::optional<Eigen::Matrix<double, 6, 1>> door_target_;
  std::optional<Eigen::Matrix<float, 7, 1>> door_circle_end_;
  bool door_reference_ready_ = false;
  SkillReport report_;
  std::vector<Step> steps_;
  float button_retreat_distance_ = 0.f;
  Eigen::Matrix<float, 6, 1> preview_joints_;
  bool context_ready_ = false, active_ = false, issued_ = false;
  std::size_t index_ = 0;
  double pause_started_ = 0., last_time_ = 0.;
  double open_started_ = 0., open_settled_since_ = 0.;
  double observation_wait_ = -1., observation_stable_ = -1.;
  double pause_seconds_ = 0.;
};


}  // namespace cm1_skill

#endif
