#include "motion_control_worker.h"
#include "json.hpp"
#include "parameters/control_parameters.h"

#include <cmath>
#include <fstream>
#include <iostream>
#include <utility>

namespace cm1_skill {


namespace {
Eigen::Matrix4d ReadWristTransform() {
  constexpr char path[] = "../config/wrist_cam_tf.json";
  std::ifstream file(path);
  if (!file) throw std::runtime_error(std::string("Cannot open ") + path);
  const auto matrix = nlohmann::json::parse(file).at("wrist");
  Eigen::Matrix4d j6_from_camera;
  if (!matrix.is_array() || matrix.size() != 4) throw std::invalid_argument("wrist must be a 4x4 matrix");
  for (int row = 0; row < 4; ++row) {
    if (!matrix[row].is_array() || matrix[row].size() != 4) throw std::invalid_argument("wrist must be a 4x4 matrix");
    for (int col = 0; col < 4; ++col)
      j6_from_camera(row, col) = matrix[row][col].get<double>();
  }
  constexpr double tolerance = 1e-6;
  const Eigen::Matrix3d rotation = j6_from_camera.topLeftCorner<3, 3>();
  if (!j6_from_camera.allFinite() || !j6_from_camera.row(3).isApprox(Eigen::RowVector4d(0., 0., 0., 1.), tolerance) ||
      !rotation.isUnitary(tolerance) || std::abs(rotation.determinant() - 1.) > tolerance)
    throw std::invalid_argument("wrist must be a finite rigid transform from camera to J6_Link");
  return j6_from_camera;
}

void PrintReceivedTarget(const SkillRequest& request) {
  if (!request.target_pose && request.target_poses.empty() && !request.delta_target_pose) return;

  nlohmann::json message{{"request_id", request.request_id}, {"task_id", static_cast<int>(request.type)}};
  const auto pose_array = [](const Eigen::Matrix<double, 6, 1>& pose) {
    return std::vector<double>(pose.data(), pose.data() + pose.size());
  };
  if (request.delta_target_pose) {
    message["frame_id"] = "base_link";
    message["delta_target_pose"] = pose_array(*request.delta_target_pose);
  } else {
    message["frame_id"] = "camera";
    if (request.target_pose) message["target_pose"] = pose_array(*request.target_pose);
    if (!request.target_poses.empty()) {
      auto& poses = message["target_poses"] = nlohmann::json::array();
      for (const auto& pose : request.target_poses) poses.push_back(pose_array(pose));
    }
  }
  std::cout << ("[Skill] received_target=" + message.dump()) << std::endl;
}

void ResolveCameraTargets(SkillRequest& request, const Eigen::Matrix4d& base_from_camera) {
  if (!request.target_pose && request.target_poses.empty()) return;
  const Eigen::Matrix3d base_rotation = base_from_camera.topLeftCorner<3, 3>();
  const Eigen::Vector3d base_translation = base_from_camera.topRightCorner<3, 1>();
  const auto convert = [&](Eigen::Matrix<double, 6, 1>& pose) {
    const Eigen::Matrix3d rotation = base_rotation * SkillPoseRotation(pose).toRotationMatrix();
    pose.head<3>() = (base_rotation * pose.head<3>() + base_translation).eval();
    pose.tail<3>() = rotation.eulerAngles(2, 1, 0).reverse();
  };
  if (request.target_pose) convert(*request.target_pose);
  for (auto& pose : request.target_poses) convert(pose);
  const auto error = ValidateSkillRequest(request);
  if (!error.empty()) throw std::invalid_argument(error);
}

std::shared_ptr<const ControlParameters> CheckedParameters(const PlanningWorker& planning, std::shared_ptr<const ControlParameters> parameters) {
  if (!parameters) throw std::invalid_argument("MotionControlWorker requires control parameters");
  if (parameters->arm_dof_num_ != 6 || parameters->hand_dof_num_ < 0 || parameters->dof_num_ < 6 ||
      parameters->dof_num_ - 6 != parameters->hand_dof_num_ || planning.GetDoF() != parameters->dof_num_)
    throw std::invalid_argument("CM1 control parameter DOF does not match the motion/planning model");
  return parameters;
}
}  // namespace

MotionControlWorker::MotionControlWorker(PlanningWorker& planning_worker, std::shared_ptr<ArmKinematics> kine_ptr,
                                         std::shared_ptr<const ControlParameters> cp_ptr)
    : planning_worker_(planning_worker),
      kine_ptr_(std::move(kine_ptr)),
      cp_ptr_(CheckedParameters(planning_worker, std::move(cp_ptr))),
      manipulation_(ArmType::CM1ARM, kine_ptr_, cp_ptr_->hand_dof_num_),
      skill_executor_(manipulation_, kine_ptr_, *cp_ptr_) {
  const int dof = manipulation_.GetDoF();
  state_to_publish_.q.resize(dof);
  state_to_publish_.dq.resize(dof);
}

MotionControlWorker::~MotionControlWorker() { Stop(); }

void MotionControlWorker::Start() {
  if (worker_thread_.joinable()) return;
  Reset();
  {
    std::lock_guard<std::mutex> lock(control_mutex_);
    stop_requested_ = false;
    cancel_requested_ = false;
  }
  MotionControlInput initial;
  initial.q = initial.dq = initial.position_target = Eigen::VectorXf::Zero(manipulation_.GetDoF());
  input_buffer_.Start(initial);
  output_buffer_.Start({manipulation_.Get()});
  worker_thread_ = std::thread(&MotionControlWorker::Run, this);
}

void MotionControlWorker::Stop() {
  {
    std::lock_guard<std::mutex> lock(control_mutex_);
    stop_requested_ = true;
  }
  input_buffer_.Stop();
  if (worker_thread_.joinable()) worker_thread_.join();
  planning_worker_.SetSkillReady(false, manipulation_.GetHandDoF() > 0);
  if (skill_executor_.Active()) {
    skill_executor_.Finish(SkillStatus::Cancelled, "Motion worker stopped");
    planning_worker_.GetPerception().ReportSkill(skill_executor_.Report());
  }
  output_buffer_.Stop();
  Reset();
  manipulation_.Reset();
  std::lock_guard<std::mutex> lock(control_mutex_);
  execution_status_ = ExecutionStatus::Cancelled;
}

void MotionControlWorker::Cancel() {
  std::lock_guard<std::mutex> lock(control_mutex_);
  if (stop_requested_ || execution_status_ == ExecutionStatus::Error) return;
  execution_status_ = ExecutionStatus::Cancelled;
  cancel_requested_ = true;
}

void MotionControlWorker::Reset() {
  skill_executor_.ClearDoorReference();
  button_completed_ = false;
  knob_observation_camera_.reset();
  knob_observation_ready_ = false;
  status_ = Status::Idle;
  execution_status_ = ExecutionStatus::Idle;
  latest_status_ = Status::Idle;
  cancel_requested_ = false;
  planning_worker_.SetSkillReady(false, manipulation_.GetHandDoF() > 0);
  planning_worker_.Clear();
  std::lock_guard<std::mutex> lock(control_mutex_);
  command_queue_.clear();
}

bool MotionControlWorker::PublishInput(double t, const Eigen::VectorXf& q, const Eigen::VectorXf& dq,
                                      Eigen::VectorXf position_target) {
  // Validate on the caller thread, before a bad packet can terminate the worker.
  const int dof = manipulation_.GetDoF();
  if (!std::isfinite(t) || q.size() != dof || dq.size() != dof || !q.allFinite() || !dq.allFinite())
    throw std::invalid_argument("CM1 worker feedback does not match the configured DOF");
  if (position_target.size() != dof || !position_target.allFinite())
    throw std::invalid_argument("CM1 worker position target does not match the configured DOF");
  return input_buffer_.TryPublish({t, q, dq, std::move(position_target)});
}

bool MotionControlWorker::TryGetLatestOutput(Eigen::Matrix<float, 3, -1>& plan, Status& status) {
  MotionControlOutput output;
  if (!output_buffer_.TryTake(output)) return false;
  plan = std::move(output.plan);
  status = output.status;
  return true;
}

void MotionControlWorker::Run() {
  MotionControlInput input;
  input.q = input.dq = input.position_target = Eigen::VectorXf::Zero(manipulation_.GetDoF());
  while (input_buffer_.WaitTake(input)) RunCycle(input);
}

void MotionControlWorker::PublishOutput(const MotionControlInput& input) {
  if (cancel_requested_) execution_status_ = ExecutionStatus::Cancelled;
  planning_worker_.SetSkillReady(!stop_requested_ && !cancel_requested_ && status_ != Status::Error,
                                                manipulation_.GetHandDoF() > 0);
  if (!skill_executor_.Active() && !manipulation_.HasPendingCommands()) {
    std::lock_guard<std::mutex> lock(control_mutex_);
    if (command_queue_.empty()) planning_worker_.GetPerception().ReleaseDirectMotion();
  }
  PublishState(input);
  MotionControlOutput output{manipulation_.Get(), status_ == Status::Error ? status_ : manipulation_.GetStatus()};
  if (output_buffer_.TryPublish(output)) latest_status_ = output.status;
}

void MotionControlWorker::PublishState(const MotionControlInput& input) {
  state_to_publish_.t = input.t;
  state_to_publish_.q = input.q;
  state_to_publish_.dq = input.dq;
  state_to_publish_.tcp_actual = kine_ptr_->ForwardKinematics(input.q.head<6>());
  planning_worker_.PublishPlanningState(state_to_publish_);
}

void MotionControlWorker::AbortTask(const MotionControlInput& input, ExecutionStatus next_status) {
  skill_executor_.ClearDoorReference();
  button_completed_ = false;
  knob_observation_camera_.reset();
  knob_observation_ready_ = false;
  if (skill_executor_.Active()) {
    skill_executor_.Finish(next_status == ExecutionStatus::Error ? SkillStatus::Failed : SkillStatus::Cancelled,
                           next_status == ExecutionStatus::Error ? "Motion control failed" : "Task cancelled");
    planning_worker_.GetPerception().ReportSkill(skill_executor_.Report());
  }
  planning_worker_.SetSkillReady(false, manipulation_.GetHandDoF() > 0);
  status_ = next_status == ExecutionStatus::Error ? Status::Error : Status::Idle;
  manipulation_.Initialize(input.t, input.q, input.dq, input.position_target);
  planning_worker_.Clear();
  {
    std::lock_guard<std::mutex> lock(control_mutex_);
    command_queue_.clear();
    execution_status_ = next_status;
    cancel_requested_ = false;
  }
  PublishOutput(input);
}

void MotionControlWorker::RunCycle(const MotionControlInput& input) {
  if (status_ == Status::Error) return PublishOutput(input);

  // Skip preparation for a pending cancel and check again before submitting.
  const bool can_prepare = !cancel_requested_;
  if (can_prepare && !manipulation_.GetInit()) {
    manipulation_.Initialize(input.t, input.q, input.dq, input.position_target);
  }
  if (cancel_requested_) return AbortTask(input, ExecutionStatus::Idle);
  if (RunSkill(input)) return;

  MoveCommand next_command;
  bool has_command = false;
  {
    std::lock_guard<std::mutex> lock(control_mutex_);
    if (!command_queue_.empty()) {
      next_command = command_queue_.front();
      command_queue_.pop_front();
      has_command = true;
    }
  }
  if (cancel_requested_) return AbortTask(input, ExecutionStatus::Idle);
  if (has_command) {
    skill_executor_.ClearDoorReference();
    button_completed_ = false;
    knob_observation_camera_.reset();
    knob_observation_ready_ = false;
    if (!manipulation_.Set(next_command)) return AbortTask(input, ExecutionStatus::Error);
    execution_status_ = ExecutionStatus::Executing;
  }
  manipulation_.Run(input.t, input.q, input.dq);
  if (manipulation_.GetStatus() == Status::Error) return AbortTask(input, ExecutionStatus::Error);
  if (execution_status_ == ExecutionStatus::Executing && !manipulation_.HasPendingCommands() &&
      manipulation_.GetStatus() == Status::Idle) execution_status_ = ExecutionStatus::Finished;
  PublishOutput(input);
}

bool MotionControlWorker::SetCommand(const MoveCommand& command) {
  std::lock_guard<std::mutex> lock(control_mutex_);
  if (command.path_type == PathType::GRIP && manipulation_.GetHandDoF() == 0) return false;
  if (stop_requested_ || cancel_requested_ || latest_status_ == Status::Error || execution_status_ == ExecutionStatus::Error) {
    return false;
  }
  if (!planning_worker_.GetPerception().ClaimDirectMotion()) return false;
  command_queue_.push_back(command);
  return true;
}

bool MotionControlWorker::RunSkill(const MotionControlInput& input) {
  try {
    if (!skill_executor_.Active()) {
      SkillRequest request;
      if (!planning_worker_.TakeSkillRequest(request)) return false;
      execution_status_ = ExecutionStatus::Planning;
      try {
        PrintReceivedTarget(request);
        if (request.type == SkillType::OpenDoor) skill_executor_.ClearDoorReference();
        if (request.type == SkillType::CloseDoor) {
          if (request.closed_door_reference && request.open_door_reference) {
            if (!request.observed_open_handle) throw std::runtime_error("recovery close requires a fresh observed handle");
            const Eigen::Matrix4d camera = kine_ptr_->J6Transform(input.q.head<6>()) * ReadWristTransform();
            Eigen::Vector3d observed = camera.topLeftCorner<3,3>() * *request.observed_open_handle + camera.topRightCorner<3,1>();
            observed += Eigen::Vector3d(.01, -.02, 0.);
            if ((observed - request.open_door_reference->head<3>()).norm() > .05)
              throw std::runtime_error("observed open handle differs from predicted endpoint by more than 50 mm");
            auto corrected_endpoint = *request.open_door_reference;
            corrected_endpoint.head<3>() = observed;
            skill_executor_.SetDoorReference(*request.closed_door_reference, corrected_endpoint);
          } else if (!button_completed_) {
            throw std::runtime_error("Task 8 requires a successful task 7 with no intervening motion");
          }
        } else if (request.type != SkillType::Observe) button_completed_ = false;
        if (request.type != SkillType::PressButton || request.camera_reference == CameraReference::Current) {
          knob_observation_camera_.reset();
          knob_observation_ready_ = false;
        }
        if (request.type == SkillType::PressButton &&
            request.camera_reference == CameraReference::Task6Observation) {
          if (!knob_observation_camera_ || !knob_observation_ready_)
            throw std::runtime_error("Task 7 requires a successful task 6 using the shared task-1 observation frame");
          ResolveCameraTargets(request, *knob_observation_camera_);
        } else if (request.target_pose || !request.target_poses.empty()) {
          const Eigen::Matrix4d base_from_camera = kine_ptr_->J6Transform(input.q.head<6>()) * ReadWristTransform();
          // Task 6 starts at task 1's observation pose, before moving the wrist camera.
          if (request.type == SkillType::TurnKnob) knob_observation_camera_ = base_from_camera;
          if (request.type == SkillType::TurnKnob) std::cout << "[Skill][TurnKnob] observation_q=" << input.q.head<6>().transpose() << " camera_translation=" << base_from_camera.topRightCorner<3,1>().transpose() << " camera_target=" << request.target_pose->transpose() << std::endl;
          ResolveCameraTargets(request, base_from_camera);
        }
      } catch (const std::exception& error) {
        SkillReport report;
        report.request_id = request.request_id;
        report.client_token = request.client_token;
        report.task_id = static_cast<int>(request.type);
        report.status = SkillStatus::Rejected;
        report.message = std::string("Camera target transform failed: ") + error.what();
        planning_worker_.GetPerception().ReportSkill(report);
        execution_status_ = ExecutionStatus::Idle;
        PublishOutput(input);
        return true;
      }
      if (!skill_executor_.Start(request, input.t, input.q, input.dq)) {
        planning_worker_.GetPerception().ReportSkill(skill_executor_.Report());
        if (skill_executor_.Report().status == SkillStatus::Rejected) {
          execution_status_ = ExecutionStatus::Idle;
          PublishOutput(input);
        } else {
          AbortTask(input, ExecutionStatus::Error);
        }
        return true;
      }
      execution_status_ = ExecutionStatus::Executing;
    }
    if (cancel_requested_) {
      AbortTask(input, ExecutionStatus::Idle);
      return true;
    }
    skill_executor_.Update(input.t, input.q, input.dq);
    if (skill_executor_.Report().status == SkillStatus::Failed) {
      planning_worker_.GetPerception().ReportSkill(skill_executor_.Report());
      AbortTask(input, ExecutionStatus::Error);
      return true;
    }
    manipulation_.Run(input.t, input.q, input.dq);
    if (manipulation_.GetStatus() == Status::Error) {
      AbortTask(input, ExecutionStatus::Error);
      return true;
    }
    // A cancel racing with this cycle must win over successful completion.
    if (cancel_requested_) {
      AbortTask(input, ExecutionStatus::Idle);
      return true;
    }
    if (!skill_executor_.Active()) {
      execution_status_ = ExecutionStatus::Finished;
      if (skill_executor_.Report().task_id == static_cast<int>(SkillType::TurnKnob))
        knob_observation_ready_ = skill_executor_.Report().status == SkillStatus::Succeeded;
      if (skill_executor_.Report().task_id == static_cast<int>(SkillType::PressButton))
        button_completed_ = skill_executor_.Report().status == SkillStatus::Succeeded;
      if (skill_executor_.Report().task_id == static_cast<int>(SkillType::CloseDoor)) button_completed_ = false;
    }
    else execution_status_ = skill_executor_.Report().stage == SkillStage::Pause ? ExecutionStatus::Paused : ExecutionStatus::Executing;
    planning_worker_.GetPerception().ReportSkill(skill_executor_.Report());
    PublishOutput(input);
    return true;
  } catch (const KDL::Error& error) {
    skill_executor_.Finish(SkillStatus::Failed, std::string("KDL planning error: ") + error.Description());
  } catch (const std::exception& error) {
    skill_executor_.Finish(SkillStatus::Failed, std::string("Skill execution error: ") + error.what());
  } catch (...) {
    skill_executor_.Finish(SkillStatus::Failed, "Unknown skill execution error");
  }
  planning_worker_.GetPerception().ReportSkill(skill_executor_.Report());
  AbortTask(input, ExecutionStatus::Error);
  return true;
}

Status MotionControlWorker::GetStatus() {
  return latest_status_.load();
}

MotionControlWorker::ExecutionStatus MotionControlWorker::GetExecutionStatus() {
  return execution_status_.load();
}

}  // namespace cm1_skill
