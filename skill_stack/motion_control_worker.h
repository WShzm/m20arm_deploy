#ifndef MANIPULATION_MOTION_CONTROL_WORKER_H_
#define MANIPULATION_MOTION_CONTROL_WORKER_H_

#include <atomic>
#include <deque>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include "manipulation.h"
#include "planning_worker.h"
#include "skill_executor.h"

namespace cm1_skill {


class ControlParameters;

class MotionControlWorker {
 public:
  using ExecutionStatus = MotionExecutionStatus;

  // Configuration is required. Dimensions and skill settings are captured at
  // construction; changing them requires rebuilding the worker while stopped.
  MotionControlWorker(PlanningWorker& planning_worker, std::shared_ptr<ArmKinematics> kine_ptr,
                      std::shared_ptr<const ControlParameters> cp_ptr);
  ~MotionControlWorker();

  void Start();
  void Stop();
  // Cancel the current task on the next feedback, then wait for a new task.
  void Cancel();
  // Each feedback frame carries the position target to use for entry or cancellation.
  bool PublishInput(double t, const Eigen::VectorXf& q, const Eigen::VectorXf& dq, Eigen::VectorXf position_target);
  bool TryGetLatestOutput(Eigen::Matrix<float, 3, -1>& plan, Status& status);

  bool SetCommand(const MoveCommand& command);
  Status GetStatus();
  // Lifecycle status is independent from Manipulation's low-level status.
  ExecutionStatus GetExecutionStatus();

 private:
  PlanningWorker& planning_worker_;
  std::shared_ptr<ArmKinematics> kine_ptr_;
  const std::shared_ptr<const ControlParameters> cp_ptr_;
  Manipulation manipulation_;
  SkillExecutor skill_executor_;
  // Task 6 and task 7 targets are observed together at the end of task 1.
  std::optional<Eigen::Matrix4d> knob_observation_camera_;
  bool knob_observation_ready_ = false;
  bool button_completed_ = false;
  Status status_ = Status::Idle;
  std::atomic<ExecutionStatus> execution_status_{ExecutionStatus::Idle};
  std::atomic<Status> latest_status_{Status::Idle};
  PlanningState state_to_publish_;

  struct MotionControlInput {
    double t = 0.;
    Eigen::VectorXf q;
    Eigen::VectorXf dq;
    Eigen::VectorXf position_target;
  };

  struct MotionControlOutput {
    MotionData plan;
    Status status = Status::Idle;
  };

  std::thread worker_thread_;
  std::mutex control_mutex_;
  LatestStateBuffer<MotionControlInput> input_buffer_;
  LatestStateBuffer<MotionControlOutput> output_buffer_;
  std::deque<MoveCommand> command_queue_;
  std::atomic<bool> stop_requested_{true};
  std::atomic<bool> cancel_requested_{false};

  void Run();
  void RunCycle(const MotionControlInput& input);
  void PublishOutput(const MotionControlInput& input);
  void PublishState(const MotionControlInput& input);
  void AbortTask(const MotionControlInput& input, ExecutionStatus next_status);
  bool RunSkill(const MotionControlInput& input);
  void Reset();
};


}  // namespace cm1_skill
#endif  // MANIPULATION_MOTION_CONTROL_WORKER_H_
