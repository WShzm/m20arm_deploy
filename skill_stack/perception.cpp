#include "perception.h"

#include <cmath>
#include <iostream>

#include "json.hpp"

namespace cm1_skill {


namespace {
#ifdef USE_SIMULATION
constexpr int kDdsDomainId = 9;
#else
constexpr int kDdsDomainId = 0;
#endif
}  // namespace

std::string ValidateSkillRequest(const SkillRequest& request) {
  const auto type = request.type;
  if (type < SkillType::Approach || type > SkillType::Observe) return "unknown_task_id";
  const auto valid_pose = [](const Eigen::Matrix<double, 6, 1>& pose) { return pose.allFinite() && pose.head<3>().cast<float>().allFinite(); };
  if (request.observed_open_handle && (type != SkillType::CloseDoor || !request.open_door_reference ||
      !request.observed_open_handle->allFinite())) return "invalid_observed_open_handle";
  if (request.closed_door_reference || request.open_door_reference) {
    if (type != SkillType::CloseDoor || !request.closed_door_reference || !request.open_door_reference)
      return "task8_requires_both_door_references";
    for (const auto* pose : {&*request.closed_door_reference, &*request.open_door_reference})
      if (!valid_pose(*pose) || pose->head<3>().norm() > 2. || pose->tail<3>().cwiseAbs().maxCoeff() > 6.28318530718)
        return "invalid_door_reference";
  }
  if (type != SkillType::MoveRelative && request.delta_target_pose) return "delta_target_pose_requires_task5";
  if (type == SkillType::MoveSequence) {
    if (request.target_pose) return "task9_requires_target_poses";
    if (request.target_poses.empty() || request.target_poses.size() > SkillRequest::kMaxTargetPoses)
      return "target_poses_requires_1_to_256_poses";
    for (const auto& pose : request.target_poses)
      if (!valid_pose(pose)) return "invalid_target_pose";
    if (request.cycles < 1 || request.cycles > 256) return "cycles_must_be_1_to_256";
    if (!std::isfinite(request.pause_seconds) || request.pause_seconds < 0. || request.pause_seconds > 60.) return "pause_seconds_must_be_0_to_60";
    return {};
  }
  if (!request.target_poses.empty() || request.cycles != 1 || request.pause_seconds != 0.) return "sequence_options_require_task9";
  if (type == SkillType::MoveRelative) {
    if (request.target_pose || !request.delta_target_pose) return "delta_target_pose_required";
    return valid_pose(*request.delta_target_pose) ? "" : "invalid_delta_target_pose";
  }
  if (type == SkillType::CloseDoor) {
    if (request.target_pose) return "task8_uses_saved_task4_target";
  } else if (type == SkillType::Approach || type == SkillType::OpenDoor || type == SkillType::TurnKnob || type == SkillType::PressButton) {
    if (!request.target_pose) return "target_pose_required";
    if (!valid_pose(*request.target_pose)) return "invalid_target_pose";
  } else if (request.target_pose) {
    return "target_pose_not_used_by_gripper";
  }
  return {};
}

Perception::Perception(bool enable_dds, ResultPublisher publisher) : result_publisher_(std::move(publisher)) {
  if (!enable_dds) return;
  skill_result_pub_ = std::make_unique<ChannelString>("/CM1/SKILL/RESULT", kDdsDomainId);
  skill_sub_ = std::make_unique<ChannelString>(
      [this](const std_msgs::msg::String* message) {
        if (message) ReceiveSkillRequest(message->data());
      },
      "/CM1/SKILL/REQUEST", kDdsDomainId);
}

void Perception::Clear() {
  std::optional<SkillReport> cancelled;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_skill_.reset();
    if (skill_reserved_) {
      skill_report_.status = SkillStatus::Cancelled;
      skill_report_.message = "Task cleared";
      skill_report_.event_id = next_event_id_++;
      cancelled = skill_report_;
    }
    skill_reserved_ = direct_reserved_ = false;
  }
  if (cancelled) Emit(*cancelled);
}

bool Perception::ExecuteTask(int task_id, std::optional<Eigen::Matrix<double, 6, 1>> pose) {
  SkillRequest request;
  request.type = static_cast<SkillType>(task_id);
  if (request.type == SkillType::MoveRelative)
    request.delta_target_pose = std::move(pose);
  else
    request.target_pose = std::move(pose);
  return SubmitTask(std::move(request));
}

bool Perception::SubmitTask(SkillRequest request, std::string parse_error) {
  SkillReport report;
  report.task_id = static_cast<int>(request.type);
  report.client_token = request.client_token;
  report.status = SkillStatus::Rejected;
  report.message = parse_error.empty() ? ValidateSkillRequest(request) : std::move(parse_error);
  const bool needs_gripper = request.type == SkillType::OpenGripper || request.type == SkillType::CloseGripper ||
                             request.type == SkillType::OpenDoor ||
                             (request.type >= SkillType::TurnKnob && request.type <= SkillType::CloseDoor);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    report.request_id = next_request_id_++;
    report.event_id = next_event_id_++;
    if (report.message.empty()) {
      if (!skill_ready_)
        report.message = "not_ready";
      else if (needs_gripper && !has_gripper_)
        report.message = "gripper_unavailable";
      else if (skill_reserved_ || direct_reserved_)
        report.message = "busy";
      else {
        report.status = SkillStatus::Accepted;
        skill_reserved_ = true;
        request.request_id = report.request_id;
        pending_skill_ = std::move(request);
        skill_report_ = report;
      }
    }
    last_submission_ = report;
  }
  Emit(report);
  return report.status == SkillStatus::Accepted;
}

bool Perception::ReceiveSkillRequest(const std::string& json) {
  SkillRequest request;
  std::string parse_error;
  try {
    if (json.size() > 65536) throw std::invalid_argument("request exceeds 64 KiB");
    const auto value = nlohmann::json::parse(json);
    const auto read_int = [](const nlohmann::json& number) {
      if (!number.is_number_integer()) throw std::invalid_argument("expected an integer");
      const double numeric = number.get<double>();
      if (numeric < std::numeric_limits<int>::min() || numeric > std::numeric_limits<int>::max())
        throw std::invalid_argument("integer is out of range");
      return number.get<int>();
    };
    const auto read_pose = [](const nlohmann::json& array, bool allow_translation_only = false) {
      if (!array.is_array() || (array.size() != 6 && !(allow_translation_only && array.size() == 3)))
        throw std::invalid_argument(allow_translation_only ? "delta_target_pose requires 3 or 6 numbers" : "pose requires six numbers");
      Eigen::Matrix<double, 6, 1> pose = Eigen::Matrix<double, 6, 1>::Zero();
      for (std::size_t i = 0; i < array.size(); ++i) {
        if (!array[i].is_number()) throw std::invalid_argument("pose components must be numeric");
        pose(i) = array[i].get<double>();
      }
      return pose;
    };
    request.type = static_cast<SkillType>(read_int(value.at("task_id")));
    if (value.contains("client_token")) {
      request.client_token = value.at("client_token").get<std::string>();
      if (request.client_token.empty() || request.client_token.size()>128)
        throw std::invalid_argument("invalid client token");
    }
    if (value.contains("target_pose")) request.target_pose = read_pose(value.at("target_pose"));
    if (value.contains("delta_target_pose")) request.delta_target_pose = read_pose(value.at("delta_target_pose"), true);
    if (value.contains("target_poses")) {
      const auto& poses = value.at("target_poses");
      if (!poses.is_array() || poses.empty() || poses.size() > SkillRequest::kMaxTargetPoses)
        throw std::invalid_argument("target_poses requires 1 to 256 poses");
      for (const auto& pose : poses) request.target_poses.push_back(read_pose(pose));
    }
    if (value.contains("cycles")) request.cycles = read_int(value.at("cycles"));
    if (value.contains("pause_seconds")) {
      if (!value.at("pause_seconds").is_number()) throw std::invalid_argument("pause_seconds must be numeric");
      request.pause_seconds = value.at("pause_seconds").get<double>();
    }
    if (value.contains("closed_door_reference") || value.contains("open_door_reference")) {
      if (request.type != SkillType::CloseDoor || !value.contains("closed_door_reference") ||
          !value.contains("open_door_reference"))
        throw std::invalid_argument("task 8 recovery requires both base-frame door references");
      request.closed_door_reference = read_pose(value.at("closed_door_reference"));
      request.open_door_reference = read_pose(value.at("open_door_reference"));
      if (!request.closed_door_reference->allFinite() || !request.open_door_reference->allFinite())
        throw std::invalid_argument("door reference must be finite");
      for (const auto* pose : {&*request.closed_door_reference, &*request.open_door_reference}) {
        if (pose->head<3>().norm() > 2. || pose->tail<3>().cwiseAbs().maxCoeff() > 6.28318530718)
          throw std::invalid_argument("door reference outside supported base workspace or angular range");
      }
    }
    if (value.contains("observed_open_handle")) {
      if (request.type != SkillType::CloseDoor || !request.open_door_reference)
        throw std::invalid_argument("observed handle requires task8 recovery references");
      const auto observed = read_pose(value.at("observed_open_handle"), true);
      request.observed_open_handle = observed.head<3>();
      if (!request.observed_open_handle->allFinite()) throw std::invalid_argument("invalid observed handle");
    }
    if (value.contains("camera_reference")) {
      if (request.type != SkillType::PressButton)
        throw std::invalid_argument("camera_reference is only supported for task 7");
      const auto reference = value.at("camera_reference").get<std::string>();
      if (reference == "current") request.camera_reference = CameraReference::Current;
      else if (reference != "task6_observation")
        throw std::invalid_argument("unknown camera_reference");
    }
    const auto read_button_parameter = [&](const char* key, double min, double max) -> std::optional<double> {
      if (!value.contains(key)) return std::nullopt;
      if (request.type != SkillType::PressButton || !value.at(key).is_number())
        throw std::invalid_argument(std::string("invalid task 7 parameter: ") + key);
      const double v = value.at(key).get<double>();
      if (!(v >= min && v <= max)) throw std::invalid_argument(std::string("out of range: ") + key);
      return v;
    };
    request.button_height_offset_m = read_button_parameter("button_height_offset_m", -.03, .03);
    request.button_press_distance_m = read_button_parameter("button_press_distance_m", .045, .09);
    request.button_approach_distance_m = read_button_parameter("button_approach_distance_m", .05, .08);
    const bool has_absolute_target = value.contains("target_pose") || value.contains("target_poses");
    const char* expected_frame = has_absolute_target ? "camera" : "base_link";
    if (value.contains("frame_id") && value.at("frame_id").get<std::string>() != expected_frame)
      throw std::invalid_argument(std::string("target frame must be ") + expected_frame);
  } catch (const std::exception& error) {
    parse_error = std::string("invalid_request: ") + error.what();
  }
  return SubmitTask(std::move(request), std::move(parse_error));
}

bool Perception::TakeSkillRequest(SkillRequest& request) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!skill_ready_ || !pending_skill_) return false;
  request = std::move(*pending_skill_);
  pending_skill_.reset();
  return true;
}

void Perception::SetSkillReady(bool ready, bool has_gripper) {
  std::lock_guard<std::mutex> lock(mutex_);
  skill_ready_ = ready;
  has_gripper_ = has_gripper;
}

void Perception::ReportSkill(SkillReport report) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!skill_reserved_ || report.request_id != skill_report_.request_id) return;
    if (report.status == skill_report_.status && report.stage == skill_report_.stage && report.step == skill_report_.step &&
        report.cycle == skill_report_.cycle && report.message == skill_report_.message)
      return;
    report.event_id = next_event_id_++;
    skill_report_ = report;
    if (SkillTerminal(report.status)) skill_reserved_ = false;
  }
  Emit(report);
}

SkillReport Perception::GetSkillReport() {
  std::lock_guard<std::mutex> lock(mutex_);
  return skill_report_;
}
SkillReport Perception::GetLastSubmission() {
  std::lock_guard<std::mutex> lock(mutex_);
  return last_submission_;
}

bool Perception::ClaimDirectMotion() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (skill_reserved_) return false;
  direct_reserved_ = true;
  return true;
}
void Perception::ReleaseDirectMotion() {
  std::lock_guard<std::mutex> lock(mutex_);
  direct_reserved_ = false;
}

void Perception::Emit(const SkillReport& report) {
  // Reporting failures must not turn an accepted request into a rejection or
  // terminate the control worker. Polling retains the authoritative report.
  try {
    if (result_publisher_) result_publisher_(report);
  } catch (const std::exception& error) {
    std::cerr << "Skill result callback failed: " << error.what() << '\n';
  } catch (...) {
    std::cerr << "Skill result callback failed\n";
  }
  if (!skill_result_pub_ || !SkillTerminal(report.status)) return;
  const auto status = magic_enum::enum_name(report.status);
  auto payload = nlohmann::json{{"request_id", report.request_id},
                                {"task_id", report.task_id},
                                {"status", std::string(status)},
                                {"message", report.message}};
  if (!report.client_token.empty()) payload["client_token"] = report.client_token;
  if (report.closed_door_reference && report.open_door_reference) {
    for (int i=0;i<6;++i) {
      payload["closed_door_reference"].push_back((*report.closed_door_reference)(i));
      payload["open_door_reference"].push_back((*report.open_door_reference)(i));
    }
  }
  const auto data = payload.dump();
  std_msgs::msg::String message;
  message.data(data);
  std::lock_guard<std::mutex> lock(publication_mutex_);
  try {
    skill_result_pub_->Write(&message);
  } catch (const std::exception& error) {
    std::cerr << "Skill result publication failed: " << error.what() << '\n';
  }
}

}  // namespace cm1_skill
