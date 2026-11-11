#ifndef SKILL_BRIDGE_STATE_HPP_
#define SKILL_BRIDGE_STATE_HPP_

#include <memory>
#include <thread>
#include <cerrno>
#include <spawn.h>
#include <sys/wait.h>
#include <signal.h>
#include <unistd.h>
#include <fcntl.h>
#include <filesystem>
#include <cstdlib>

extern char **environ;

#include "state_base.h"
#include "recovery_reference.hpp"
#include "../../skill_stack/arm_kinematics.h"
#include "../../skill_stack/control_parameters.h"
#include "../../skill_stack/planning_worker.h"
#include "../../skill_stack/motion_control_worker.h"

namespace manipulator {
// All recovery states share one DDS service and one active execution worker.
struct SkillBridgeRuntime {
  std::shared_ptr<cm1_skill::ControlParameters> parameters;
  std::shared_ptr<cm1_skill::ArmKinematics> kinematics;
  cm1_skill::PlanningWorker planning;
  cm1_skill::MotionControlWorker motion;
  explicit SkillBridgeRuntime(bool enable_dds = true)
      : parameters(std::make_shared<cm1_skill::ControlParameters>(RobotName::CM1)),
        kinematics(std::make_shared<cm1_skill::ArmKinematics>(cm1_skill::ArmType::CM1ARM)),
        planning(parameters->dof_num_, enable_dds), motion(planning, kinematics, parameters) {}
};
class SkillBridgeState : public StateBase {
 private:
  std::shared_ptr<SkillBridgeRuntime> runtime_;
  std::shared_ptr<cm1_skill::ControlParameters> skill_cp_;
  std::shared_ptr<cm1_skill::ArmKinematics> kine_ptr_;
  cm1_skill::PlanningWorker& planning_worker_;
  cm1_skill::MotionControlWorker& motion_control_worker_;

  VecXf joint_pos_, joint_vel_;
  MatXf joint_cmd_;
  cm1_skill::MotionData latest_plan_;
  cm1_skill::Status latest_status_ = cm1_skill::Status::Idle;
  double state_enter_time_ = 0.;
  double run_time_ = 0.;
  RobotMotionState feedback_state_;
  StateName own_state_;
  pid_t client_pid_ = -1;
  bool client_started_ = false;

  void StartSequenceClient() {
    const char* mode = nullptr;
    switch (feedback_state_) {
      case RobotMotionState::Recovery4678: mode = "full"; break;
      case RobotMotionState::Recovery678: mode = "6-7-8"; break;
      case RobotMotionState::Recovery78: mode = "7-8"; break;
      case RobotMotionState::Recovery8: mode = "close_door"; break;
      default: return;
    }
    const char* configured = std::getenv("CM1_API_LAUNCHER");
    std::filesystem::path executable = std::filesystem::canonical("/proc/self/exe");
    // Installed executable lives in cm1_deploy/build_skill/install/bin.
    auto root = executable.parent_path().parent_path().parent_path().parent_path().parent_path();
    std::string launcher = configured ? configured : (root / "cm1_api/run_cm1.sh").string();
    std::string log = "/tmp/cm1-recovery-" + std::to_string(getpid()) + "-" + std::to_string(int(feedback_state_)) + ".log";
    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
    posix_spawn_file_actions_addopen(&actions, 0, "/dev/null", O_RDONLY, 0);
    posix_spawn_file_actions_addopen(&actions, 1, log.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0600);
    posix_spawn_file_actions_adddup2(&actions, 1, 2);
    posix_spawnattr_t attr;
    posix_spawnattr_init(&attr);
    posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETPGROUP);
    posix_spawnattr_setpgroup(&attr, 0);
    std::string reference_env = "CM1_RECOVERY_REFERENCE=";
    reference_env += recovery_reference_path;
    if (feedback_state_ != RobotMotionState::Recovery4678 && recovery_reference_path.empty()) {
      posix_spawn_file_actions_destroy(&actions);
      posix_spawnattr_destroy(&attr);
      std::cerr << "[Recovery] no reference recorded before inference" << std::endl;
      return;
    }
    char* argv[] = {const_cast<char*>("env"), const_cast<char*>("CM1_AUTOMATIC_CLIENT=1"), const_cast<char*>(reference_env.c_str()),
      const_cast<char*>("bash"), const_cast<char*>(launcher.c_str()), const_cast<char*>(mode),
      const_cast<char*>("--client-only"), nullptr};
    int error = posix_spawnp(&client_pid_, "env", &actions, &attr, argv, environ);
    posix_spawn_file_actions_destroy(&actions);
    posix_spawnattr_destroy(&attr);
    if (error) { client_pid_ = -1; std::cerr << "[Recovery] client launch failed error=" << error << std::endl; }
    else std::cout << "[Recovery] sequence=" << mode << " pid=" << client_pid_ << " log=" << log << std::endl;
  }

  void GetRobotJointValue() {
    run_time_ = ri_ptr_->GetInterfaceTimeStamp();
    joint_pos_ = ri_ptr_->GetJointPosition();
    joint_vel_ = ri_ptr_->GetJointVelocity();
  }

 public:
  SkillBridgeState(const RobotName& robot_name, const std::string& state_name, std::shared_ptr<ControllerData> data_ptr,
                   RobotMotionState feedback_state = RobotMotionState::SkillBridge,
                   std::shared_ptr<SkillBridgeRuntime> runtime = {})
      : StateBase(robot_name, state_name, data_ptr),
        runtime_(runtime ? std::move(runtime) : std::make_shared<SkillBridgeRuntime>()),
        skill_cp_(runtime_->parameters),
        kine_ptr_(runtime_->kinematics),
        planning_worker_(runtime_->planning),
        motion_control_worker_(runtime_->motion),
        joint_pos_(VecXf::Zero(skill_cp_->dof_num_)),
        joint_vel_(VecXf::Zero(skill_cp_->dof_num_)),
        joint_cmd_(MatXf::Zero(skill_cp_->dof_num_, 5)),
        latest_plan_(cm1_skill::MotionData::Zero(3, skill_cp_->dof_num_)),
        feedback_state_(feedback_state), own_state_(static_cast<StateName>(feedback_state)) {}

  std::shared_ptr<SkillBridgeRuntime> GetRuntime() const { return runtime_; }

  void OnEnter() override {
    client_started_ = false;
    GetRobotJointValue();
    state_enter_time_ = run_time_;
    latest_status_ = cm1_skill::Status::Idle;
    latest_plan_.setZero();
    latest_plan_.row(0) = joint_pos_.transpose();
    planning_worker_.Start();
    motion_control_worker_.Start();
    StateBase::msfb_.UpdateCurrentState(feedback_state_);
    std::cout << "[SkillBridge] enter q=" << joint_pos_.transpose() << std::endl;
  }

  void OnExit() override {
    if (client_pid_ > 0) {
      kill(-client_pid_, SIGTERM);
      // Reap outside the controller thread so service cleanup cannot stall control.
      const pid_t pid = client_pid_;
      std::thread([pid] { int status; while (waitpid(pid, &status, 0) < 0 && errno == EINTR) {} }).detach();
      client_pid_ = -1;
    }
    motion_control_worker_.Stop();
    planning_worker_.Stop();
    std::cout << "[SkillBridge] exit" << std::endl;
  }

  void Run() override {
    GetRobotJointValue();
    const double elapsed = run_time_ - state_enter_time_;
    if (!client_started_ && elapsed >= 0.25) {
      client_started_ = true;
      StartSequenceClient();
    }
    if (client_pid_ > 0) {
      int status = 0;
      if (waitpid(client_pid_, &status, WNOHANG) == client_pid_) {
        if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) motion_control_worker_.Cancel();
        std::cout << "[Recovery] client completed status=" << status << std::endl;
        client_pid_ = -1;
      }
    }
    motion_control_worker_.PublishInput(elapsed, joint_pos_, joint_vel_, latest_plan_.row(0).transpose());
    motion_control_worker_.TryGetLatestOutput(latest_plan_, latest_status_);

    const bool position_command_valid = latest_status_ != cm1_skill::Status::Error;
    if (position_command_valid) {
      joint_cmd_.col(0) = skill_cp_->kp_;
      joint_cmd_.col(1) = latest_plan_.row(0).transpose();
      joint_cmd_.col(3) = latest_plan_.row(1).transpose();
      joint_cmd_.col(4) = latest_plan_.row(2).transpose();
    } else {
      joint_cmd_.setZero();
    }
    joint_cmd_.col(2) = skill_cp_->kd_;
    if (joint_cmd_.rows() != skill_cp_->dof_num_ || joint_cmd_.cols() != 5 || !joint_cmd_.allFinite())
      throw std::invalid_argument("Expected a finite dof_num x 5 joint command");
    ri_ptr_->SetJointCommand(joint_cmd_);
  }

  bool LoseControlJudge() override {
    return latest_status_ == cm1_skill::Status::Error ||
           uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::JointDamping);
  }

  StateName GetNextStateName() override {
    const auto* command = uc_ptr_->GetUserCommand();
    if (command->safe_control_mode != 0 || LoseControlJudge()) return StateName::kJointDamping;
    if (command->target_mode == uint8_t(RobotMotionState::ChunkControl)) return StateName::kChunkControl;
    if (command->target_mode == uint8_t(RobotMotionState::WaitingForStand)) return StateName::kIdle;
    if (command->target_mode == uint8_t(RobotMotionState::Reset)) return StateName::kReset;
    return own_state_;
  }
};
};  // namespace manipulator

#endif  // SKILL_BRIDGE_STATE_HPP_
