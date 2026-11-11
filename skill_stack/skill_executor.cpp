#include "skill_executor.h"
#include "motion_plan.h"
#include "parameters/control_parameters.h"
#include "trajectory_joint_replay.h"

#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>

namespace cm1_skill {


namespace {
std::ostringstream StageDiagnostic(const SkillReport& report) {
  std::ostringstream message;
  message << "[Skill] task " << report.task_id << ", step " << report.step
          << " (" << magic_enum::enum_name(report.stage) << ")";
  return message;
}

MoveCommand GripperCommand(double position) {
  MoveCommand command;
  command.path_type = GRIP;
  command.hand_pos_cmd = static_cast<float>(position);
  return command;
}

Eigen::Matrix<float, 7, 1> ShiftAlongToolX(Eigen::Matrix<float, 7, 1> pose, float distance) {
  const Eigen::Quaternionf orientation = PoseQuaternion(pose);
  pose.head<3>() += distance * (orientation.normalized() * Eigen::Vector3f::UnitX());
  return pose;
}
}  // namespace

SkillExecutor::SkillExecutor(Manipulation& manipulation, std::shared_ptr<ArmKinematics> kinematics,
                             const ControlParameters& parameters)
    : manipulation_(manipulation), kinematics_(std::move(kinematics)), parameters_(parameters.skill_parameters_) {
  if (!kinematics_) throw std::invalid_argument("Skill executor requires CM1 kinematics");
  if (parameters.joint_pos_home_.size() < 6 || !parameters.joint_pos_home_.head<6>().allFinite())
    throw std::invalid_argument("Skill executor requires a finite six-axis Zero position");
  zero_joints_ = parameters.joint_pos_home_.head<6>();
  for (double value : {parameters_.door_approach_distance, parameters_.door_circle_radius, parameters_.door_retreat_distance,
                       parameters_.door_drop_retreat_distance, parameters_.door_retreat_drop, parameters_.door_departure_radius,
                       parameters_.knob_turn_angle, parameters_.button_approach_distance, parameters_.button_press_distance,
                       parameters_.max_cartesian_sample_joint_change})
    if (!std::isfinite(value) || value <= 0.) throw std::invalid_argument("Skill parameters must be finite and positive");
  if (!std::isfinite(parameters_.door_grasp_x_offset) || !std::isfinite(parameters_.door_grasp_y_offset))
    throw std::invalid_argument("Door grasp offsets must be finite");
  if (!std::isfinite(parameters_.door_open_angle) || parameters_.door_open_angle <= 0. || parameters_.door_open_angle >= M_PI)
    throw std::invalid_argument("Door opening angle must be between 0 and pi radians");
  if (!std::isfinite(parameters_.gripper_open_position) ||
      !std::isfinite(parameters_.gripper_closed_position) || parameters_.gripper_open_position < -1.1868 ||
      parameters_.gripper_closed_position > 0. || parameters_.gripper_open_position >= parameters_.gripper_closed_position)
    throw std::invalid_argument("Invalid CM1 gripper skill configuration");
}

Eigen::Matrix<float, 7, 1> SkillExecutor::ToPose(const Eigen::Matrix<double, 6, 1>& target) {
  Eigen::Matrix<float, 7, 1> pose;
  pose.head<3>() = target.head<3>().cast<float>();
  SetPoseQuaternion(pose, SkillPoseRotation(target).normalized().cast<float>());
  return pose;
}

bool SkillExecutor::InLimits(const Eigen::Matrix<float, 6, 1>& joints) const {
  return joints.allFinite() && (joints.array() >= kinematics_->GetJointLowerLimits().head<6>().array()).all() &&
         (joints.array() <= kinematics_->GetJointUpperLimits().head<6>().array()).all();
}

bool SkillExecutor::PrepareJoint(const Eigen::Matrix<float, 6, 1>& joints, MoveCommand& command) {
  if (!InLimits(joints)) {
    report_.message = "Joint target exceeds CM1 limits";
    return false;
  }
  command.path_type = JOIN;
  command.joint_pos_cmd.head<6>() = joints;
  command.cart_pose_cmd = kinematics_->ForwardKinematics(joints);
  return true;
}

bool SkillExecutor::PrepareCartesian(MoveCommand& command, bool check_joint_continuity, int samples) {
  const auto start_pose = kinematics_->ForwardKinematics(preview_joints_);
  if (command.path_type == CIRC && !MotionPlan::PrepareCircleTarget(start_pose, command)) {
    report_.message = "Invalid circle geometry";
    return false;
  }
  Eigen::VectorXf solved = preview_joints_;
  // Check the path as well as its endpoint before the first motion is submitted.
  MoveCommand start;
  start.cart_pose_cmd = start_pose;
  std::unique_ptr<TrajectoryBase> trajectory;
  if (command.path_type == CIRC)
    trajectory = MotionPlan::CreateCircleTrajectory();
  else
    trajectory = MotionPlan::CreateLinearTrajectory();
  if (!trajectory->Plan(start, command)) {
    report_.message = "Cartesian path planning failed";
    return false;
  }
  for (int sample = 1; sample <= samples; ++sample) {
    trajectory->Run(trajectory->GetTrajectoryTime() * sample / samples);
    const auto pose = trajectory->Get().row(0).transpose().eval();
    const Eigen::Matrix<float, 6, 1> previous = solved;
    if (!kinematics_->InverseKinematics(pose, solved) || !InLimits(solved)) {
      report_.message = "Cartesian path is unreachable within CM1 joint limits";
      return false;
    }
    if (check_joint_continuity &&
        (solved - previous).cwiseAbs().maxCoeff() > static_cast<float>(parameters_.max_cartesian_sample_joint_change)) {
      report_.message = "Cartesian path has no continuous joint solution";
      return false;
    }
  }
  command.joint_pos_cmd.head<6>() = solved;
  preview_joints_ = solved;
  return true;
}

bool SkillExecutor::PrepareApproach(const Eigen::Matrix<float, 7, 1>& pose, MoveCommand& command) {
  if (!context_ready_) return false;
  Eigen::VectorXf solved = preview_joints_;
  if (!pose.allFinite() || !kinematics_->InverseKinematics(pose, solved)) {
    report_.message = "Approach target has no IK solution";
    return false;
  }
  return PrepareJoint(solved, command);
}

bool SkillExecutor::Approach(const Eigen::Matrix<double, 6, 1>& target_pose) {
  MoveCommand command;
  if (!PrepareApproach(ToPose(target_pose), command)) return false;
  preview_joints_ = command.joint_pos_cmd.head<6>();
  steps_.push_back({SkillStage::Approach, command});
  return true;
}

bool SkillExecutor::OpenGripper() {
  if (!context_ready_ || manipulation_.GetHandDoF() <= 0) return false;
  steps_.push_back({SkillStage::OpenGripper, GripperCommand(parameters_.gripper_open_position)});
  return true;
}

bool SkillExecutor::CloseGripper() {
  if (!context_ready_ || manipulation_.GetHandDoF() <= 0) return false;
  steps_.push_back({SkillStage::CloseGripper, GripperCommand(parameters_.gripper_closed_position)});
  return true;
}

bool SkillExecutor::PrepareDoorCircle(MoveCommand& command, bool reverse) {
  const auto pose = kinematics_->ForwardKinematics(preview_joints_);
  const Eigen::Matrix3f rotation = PoseQuaternion(pose).normalized().toRotationMatrix();
  const float radius = static_cast<float>(parameters_.door_circle_radius);
  command.path_type = CIRC;
  command.constraint_type = CircleConstraintType::Center;
  command.cart_pose_cmd = pose;
  if (reverse) {
    command.cart_constraint.head<3>() = pose.head<3>() - radius * rotation.col(1);
    command.cart_pose_cmd.head<3>() = command.cart_constraint.head<3>() - radius * rotation.col(2);
  } else {
    const Eigen::Vector3f axis = rotation.col(0);
    Eigen::Vector3f up = Eigen::Vector3f::UnitZ() - axis.z() * axis;
    const float up_norm = up.norm();
    if (up_norm < 1e-4f) {
      report_.message = "Door circle bottom is undefined with a vertical tool X axis";
      return false;
    }
    up /= up_norm;
    // Positive rotation about tool +X appears clockwise from the arm toward the handle.
    command.cart_constraint.head<3>() = pose.head<3>() + radius * up;
    const Eigen::AngleAxisf sweep(static_cast<float>(parameters_.door_open_angle), axis);
    command.cart_pose_cmd.head<3>() = command.cart_constraint.head<3>() + sweep * (-radius * up);
  }
  return PrepareCartesian(command, true);
}

bool SkillExecutor::PrepareDepartureCircle(MoveCommand& command) {
  // Fit to dragging_1795574369125297_7.csv in base_link. Use the taught sweep
  // and relative tool rotation, with the circle anchored at step 11's TCP.
  const Eigen::Vector3f normal = Eigen::Vector3f(.000066f, .143742f, -.989615f).normalized();
  const Eigen::Vector3f fitted_radial(-.099043f, -.984749f, -.143042f);
  const Eigen::Vector3f radial = (fitted_radial - normal * normal.dot(fitted_radial)).normalized();
  const Eigen::Vector3f tool_rotation(.24179f, .50465f, .69497f);
  const float radius = static_cast<float>(parameters_.door_departure_radius);
  const auto start = kinematics_->ForwardKinematics(preview_joints_);
  const Eigen::Quaternionf orientation = PoseQuaternion(start);
  const Eigen::AngleAxisf sweep(static_cast<float>(M_PI / 2.), normal);
  const Eigen::AngleAxisf taught_rotation(tool_rotation.norm(), tool_rotation.normalized());
  command.path_type = CIRC;
  command.constraint_type = CircleConstraintType::Center;
  command.circle_interpolate_orientation = true;
  command.cart_constraint.head<3>() = start.head<3>() - radius * radial;
  command.cart_pose_cmd.head<3>() = command.cart_constraint.head<3>() + radius * (sweep * radial);
  SetPoseQuaternion(command.cart_pose_cmd, (taught_rotation * orientation.normalized()).normalized());
  return PrepareCartesian(command, true);
}

MoveCommand SkillExecutor::LowerTool(const Eigen::Matrix<float, 7, 1>& pose) const {
  MoveCommand command;
  command.path_type = LINE;
  command.cart_pose_cmd = pose;
  command.cart_pose_cmd.x() -= static_cast<float>(parameters_.door_drop_retreat_distance);
  command.cart_pose_cmd.z() -= static_cast<float>(parameters_.door_retreat_drop);
  return command;
}

MoveCommand SkillExecutor::Retreat(const Eigen::Matrix<float, 7, 1>& pose) const {
  MoveCommand command;
  command.path_type = LINE;
  if (report_.task_id == static_cast<int>(SkillType::OpenDoor)) {
    command.cart_pose_cmd = pose;
    command.cart_pose_cmd.x() -= static_cast<float>(parameters_.door_retreat_distance);
  } else {
    command.cart_pose_cmd = ShiftAlongToolX(pose, -.10f);
  }
  return command;
}

bool SkillExecutor::OpenDoor(const Eigen::Matrix<double, 6, 1>& target_pose) {
  ClearDoorReference();
  if (manipulation_.GetHandDoF() <= 0) return false;
  auto grasp_pose = ToPose(target_pose);
  grasp_pose.x() += static_cast<float>(parameters_.door_grasp_x_offset);
  grasp_pose.y() += static_cast<float>(parameters_.door_grasp_y_offset);
  auto pre_approach_pose = grasp_pose;
  pre_approach_pose.x() -= static_cast<float>(parameters_.door_approach_distance);
  const auto solutions = kinematics_->InverseKinematicsSolutions(pre_approach_pose, preview_joints_);
  if (solutions.empty()) {
    report_.message = "Pre-approach target has no IK solution";
    return false;
  }

  MoveCommand pre_approach_cmd, approach_cmd, circle_cmd, lower_cmd, retreat_cmd;
  approach_cmd.path_type = LINE;
  approach_cmd.cart_pose_cmd = grasp_pose;
  // A pre-approach solution must stay continuous through the grasp, arc, lowering, and retreat.
  bool path_ready = false;
  for (const auto& solution : solutions) {
    preview_joints_ = solution.cast<float>();
    if (!PrepareJoint(preview_joints_, pre_approach_cmd) || !PrepareCartesian(approach_cmd, true)) continue;
    if (!PrepareDoorCircle(circle_cmd, false)) continue;
    lower_cmd = LowerTool(kinematics_->ForwardKinematics(preview_joints_));
    if (!PrepareCartesian(lower_cmd, true)) continue;
    retreat_cmd = Retreat(kinematics_->ForwardKinematics(preview_joints_));
    if (!PrepareCartesian(retreat_cmd, true)) continue;
    path_ready = true;
    break;
  }
  if (!path_ready) return false;
  door_target_ = target_pose;
  door_circle_end_ = circle_cmd.cart_pose_cmd;

  Eigen::Matrix<float, 7, 1> reposition_pose;
  reposition_pose.head<3>() = target_pose.head<3>().cast<float>();
  reposition_pose.x() -= .04f;
  reposition_pose.y() -= .095f;
  reposition_pose.z() += .10f;
  // Eigen's scalar constructor takes w, x, y, z.
  const Eigen::Quaternionf reposition_orientation(.654906f, -.693981f, -.233224f, .187338f);
  SetPoseQuaternion(reposition_pose, reposition_orientation.normalized());
  const auto reposition_solutions = kinematics_->InverseKinematicsSolutions(reposition_pose, preview_joints_);
  if (reposition_solutions.empty()) {
    report_.message = "Post-retreat target has no IK solution";
    return false;
  }

  MoveCommand reposition_cmd, advance_cmd, side_shift_cmd, depart_cmd, return_cmd;
  if constexpr (SkillParameters::kEnableDoorDeparture) {
    if (!PrepareJoint(zero_joints_, return_cmd)) {
      report_.message = "Step 13 return to Zero: " + report_.message;
      return false;
    }
  }
  advance_cmd.path_type = LINE;
  advance_cmd.cart_pose_cmd = reposition_pose;
  advance_cmd.cart_pose_cmd.x() += .075f;
  side_shift_cmd.path_type = LINE;
  side_shift_cmd.cart_pose_cmd = advance_cmd.cart_pose_cmd;
  side_shift_cmd.cart_pose_cmd.y() += .05f;
  bool final_path_ready = false;
  for (const auto& solution : reposition_solutions) {
    preview_joints_ = solution.cast<float>();
    if (!PrepareJoint(preview_joints_, reposition_cmd) || !PrepareCartesian(advance_cmd, true)) {
      report_.message = "Post-retreat +X advance: " + report_.message;
      continue;
    }
    if (!PrepareCartesian(side_shift_cmd, true)) {
      report_.message = "Step 11 base +Y shift: " + report_.message;
      continue;
    }
    if constexpr (SkillParameters::kEnableDoorDeparture) {
      if (!PrepareDepartureCircle(depart_cmd)) {
        report_.message = "Step 12 departure circle: " + report_.message;
        continue;
      }
    }
    final_path_ready = true;
    break;
  }
  if (!final_path_ready) return false;
  report_.message.clear();

  const auto open_cmd = GripperCommand(parameters_.gripper_open_position);
  const auto close_cmd = GripperCommand(parameters_.gripper_closed_position);
  steps_.push_back({SkillStage::OpenGripper, open_cmd});
  steps_.push_back({SkillStage::Approach, pre_approach_cmd});
  steps_.push_back({SkillStage::ApproachLinear, approach_cmd});
  steps_.push_back({SkillStage::CloseGripper, close_cmd});
  steps_.push_back({SkillStage::Circle, circle_cmd});
  steps_.push_back({SkillStage::OpenGripper, open_cmd});
  steps_.push_back({SkillStage::LowerTool, lower_cmd});
  steps_.push_back({SkillStage::Retreat, retreat_cmd});
  steps_.push_back({SkillStage::Reposition, reposition_cmd});
  steps_.push_back({SkillStage::AdvanceLinear, advance_cmd});
  steps_.push_back({SkillStage::SideShiftLinear, side_shift_cmd});
  if constexpr (SkillParameters::kEnableDoorDeparture) {
    steps_.push_back({SkillStage::DepartCircle, depart_cmd});
    steps_.push_back({SkillStage::Return, return_cmd});
  }
  return true;
}

bool SkillExecutor::MoveRelative(const Eigen::Matrix<double, 6, 1>& delta_target_pose) {
  if (!context_ready_ || !delta_target_pose.allFinite()) return false;
  MoveCommand command;
  if (delta_target_pose.isZero(0.)) {
    if (!PrepareJoint(preview_joints_, command)) return false;
  } else {
    const auto current = kinematics_->ForwardKinematics(preview_joints_);
    const auto delta = ToPose(delta_target_pose);
    const Eigen::Quaternionf orientation = PoseQuaternion(current);
    const Eigen::Quaternionf increment = PoseQuaternion(delta);
    command.path_type = LINE;
    command.cart_pose_cmd.head<3>() = (current.head<3>().cast<double>() + delta_target_pose.head<3>()).cast<float>();
    SetPoseQuaternion(command.cart_pose_cmd, (increment * orientation).normalized());
    if (!PrepareCartesian(command, true)) return false;
  }
  steps_.push_back({SkillStage::MoveRelative, command});
  return true;
}

bool SkillExecutor::TurnKnob(const Eigen::Matrix<double, 6, 1>& target_pose) {
  if (manipulation_.GetHandDoF() <= 0) return false;
  MoveCommand approach, turn;
  if (!PrepareApproach(ToPose(target_pose), approach)) return false;
  Eigen::VectorXf turned_joints = approach.joint_pos_cmd.head<6>();
  turned_joints(5) += static_cast<float>(parameters_.knob_turn_angle);
  if (!PrepareJoint(turned_joints, turn)) return false;
  preview_joints_ = turned_joints;
  auto retreat = Retreat(turn.cart_pose_cmd);
  if (!PrepareCartesian(retreat, true)) return false;

  const auto open = GripperCommand(parameters_.gripper_open_position);
  steps_.push_back({SkillStage::OpenGripper, open});
  steps_.push_back({SkillStage::Approach, approach});
  steps_.push_back({SkillStage::CloseGripper, GripperCommand(parameters_.gripper_closed_position)});
  steps_.push_back({SkillStage::TurnKnob, turn});
  steps_.push_back({SkillStage::OpenGripper, open});
  steps_.push_back({SkillStage::Retreat, retreat});
  return true;
}

bool SkillExecutor::PressButton(const SkillRequest& request) {
  if (manipulation_.GetHandDoF() <= 0) return false;
  const auto pose = ToPose(*request.target_pose);
  MoveCommand approach, press;
  const float approach_distance = static_cast<float>(request.button_approach_distance_m.value_or(parameters_.button_approach_distance));
  const float press_distance = static_cast<float>(request.button_press_distance_m.value_or(parameters_.button_press_distance));
  button_retreat_distance_ = press_distance + .010f;
  auto pre_approach_pose = ShiftAlongToolX(pose, -approach_distance);
  pre_approach_pose.z() += static_cast<float>(request.button_height_offset_m.value_or(.015));
  if (!PrepareApproach(pre_approach_pose, approach)) { report_.message = "Button approach: " + report_.message; return false; }
  preview_joints_ = approach.joint_pos_cmd.head<6>();
  press.path_type = LINE;
  press.cart_pose_cmd = ShiftAlongToolX(pre_approach_pose, press_distance);
  if (!PrepareCartesian(press, true)) { report_.message = "Button press: " + report_.message; return false; }
  MoveCommand retreat;
  retreat.path_type = LINE;
  retreat.cart_pose_cmd = ShiftAlongToolX(press.cart_pose_cmd, -(press_distance + .010f));
  if (!PrepareCartesian(retreat, true)) { report_.message = "Button retreat: " + report_.message; return false; }

  steps_.push_back({SkillStage::OpenGripper, GripperCommand(parameters_.gripper_open_position)});
  steps_.push_back({SkillStage::Approach, approach});
  steps_.push_back({SkillStage::Press, press});
  steps_.push_back({SkillStage::Retreat, retreat});
  return true;
}

void SkillExecutor::SetDoorReference(const Eigen::Matrix<double, 6, 1>& closed,
                                     const Eigen::Matrix<double, 6, 1>& opened) {
  if (active_ || !closed.allFinite() || !opened.allFinite())
    throw std::invalid_argument("invalid door reference or skill is active");
  door_target_ = closed;
  door_circle_end_ = ToPose(opened);
  door_reference_ready_ = true;
}

void SkillExecutor::ClearDoorReference() {
  door_target_.reset();
  door_circle_end_.reset();
  door_reference_ready_ = false;
}

bool SkillExecutor::CloseDoor() {
  if (manipulation_.GetHandDoF() <= 0) return false;
  if (!door_reference_ready_ || !door_target_ || !door_circle_end_) {
    report_.message = "Task 8 requires the base target and circle endpoint from a successful task 4";
    return false;
  }
  auto points = std::make_shared<std::vector<JointReplaySample>>();
  try {
    std::ifstream file(parameters_.close_door_joint_csv);
    if (!file) throw std::runtime_error("Cannot open " + parameters_.close_door_joint_csv);
    std::string line;
    std::getline(file, line);
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line != "t,j1,j2,j3,j4,j5,j6") throw std::runtime_error("Expected CSV header t,j1,j2,j3,j4,j5,j6");
    double first_time = 0., previous_time = -1.;
    while (std::getline(file, line)) {
      if (!line.empty() && line.back() == '\r') line.pop_back();
      std::istringstream row(line);
      std::array<double, 7> values;
      std::string field;
      for (auto& value : values) {
        if (!std::getline(row, field, ',')) throw std::runtime_error("Missing CSV field");
        std::size_t end;
        value = std::stod(field, &end);
        if (end != field.size() || !std::isfinite(value)) throw std::runtime_error("Invalid CSV number");
      }
      if (std::getline(row, field, ',')) throw std::runtime_error("Extra CSV field");
      if (values[0] < 0. || values[0] <= previous_time) throw std::runtime_error("CSV timestamps must strictly increase");
      if (points->empty()) first_time = values[0];
      previous_time = values[0];
      JointReplaySample point;
      point.t = values[0] - first_time;
      for (int j = 0; j < 6; ++j) point.joints(j) = static_cast<float>(values[j + 1]);
      if (!InLimits(point.joints)) throw std::runtime_error("CSV joint target exceeds CM1 limits");
      if (!points->empty() && (point.joints - points->back().joints).cwiseAbs().maxCoeff() > parameters_.max_cartesian_sample_joint_change)
        throw std::runtime_error("CSV contains a discontinuous joint step");
      points->push_back(point);
    }
    if (file.bad() || points->size() < 2) throw std::runtime_error("CSV must contain at least two complete samples");
  } catch (const std::exception& error) {
  std::size_t left_index = 0;
  float left_y = -std::numeric_limits<float>::infinity();
  for (std::size_t i = 0; i < points->size(); ++i) {
    const auto pose = kinematics_->ForwardKinematics((*points)[i].joints);
    if (!pose.allFinite()) {
      report_.message = "Task 8 CSV EE forward kinematics failed";
      return false;
    }
    if (pose(1) > left_y) {
      left_y = pose(1);
      left_index = i;
    }
  }
  if (left_index + 1 >= points->size()) {
    report_.message = "Task 8 CSV leftmost EE frame is the final frame; no replay remains";
    return false;
  }
  const double left_time = (*points)[left_index].t;
  const std::size_t original_count = points->size();
  std::vector<JointReplaySample> suffix;
  suffix.reserve(original_count - left_index);
  for (std::size_t i = left_index; i < original_count; ++i) {
    JointReplaySample sample = (*points)[i];
    sample.t -= left_time;
    suffix.push_back(sample);
  }
  *points = std::move(suffix);
  std::cout << "[Skill] task 8 replay starts at leftmost EE frame " << left_index
            << " (base Y " << left_y << " m, CSV t " << left_time
            << " s), samples " << points->size() << "/" << original_count << "\n";

    report_.message = "Task 8 joint CSV: " + std::string(error.what());
    return false;
  }
  std::size_t left_index = 0;
  float left_y = -std::numeric_limits<float>::infinity();
  for (std::size_t i = 0; i < points->size(); ++i) {
    const auto pose = kinematics_->ForwardKinematics((*points)[i].joints);
    if (!pose.allFinite()) { report_.message = "Task 8 CSV EE forward kinematics failed"; return false; }
    if (pose(1) > left_y) { left_y = pose(1); left_index = i; }
  }
  if (left_index + 1 >= points->size()) { report_.message = "Task 8 CSV leftmost EE frame is the final frame; no replay remains"; return false; }
  const double left_time = (*points)[left_index].t;
  const std::size_t original_count = points->size();
  std::vector<JointReplaySample> suffix;
  suffix.reserve(original_count - left_index);
  for (std::size_t i = left_index; i < original_count; ++i) { JointReplaySample sample = (*points)[i]; sample.t -= left_time; suffix.push_back(sample); }
  *points = std::move(suffix);
  std::cout << "[Skill] task 8 replay starts at leftmost EE frame " << left_index << " (base Y " << left_y << " m, CSV t " << left_time << " s), samples " << points->size() << "/" << original_count << "\n";

  MoveCommand connect, replay, above, backoff, pre_approach, below, regrasp, circle, zero;
  if (!PrepareJoint(points->front().joints, connect) || !PrepareJoint(points->back().joints, replay)) return false;
  replay.joint_replay = points;
  replay.joint_replay_duration = 0.;
  replay.joint_replay_max_velocity = parameters_.close_door_replay_max_velocity;
  replay.joint_replay_max_acceleration = parameters_.close_door_replay_max_acceleration;
  replay.joint_replay_max_jerk = parameters_.close_door_replay_max_jerk;
  TrajectoryJointReplay preview;
  if (!preview.Plan(connect, replay)) {
    report_.message = "Task 8 joint replay planning failed: invalid timing or velocity/acceleration/jerk limits exceeded";
    return false;
  }
  if (!InLimits(preview.MinPositions().cast<float>()) || !InLimits(preview.MaxPositions().cast<float>())) {
    report_.message = "Task 8 smooth replay exceeds CM1 joint limits between CSV samples";
    return false;
  }
  preview_joints_ = points->back().joints;
  above.path_type = LINE;
  above.cart_pose_cmd = ToPose(*door_target_);
  above.cart_pose_cmd.z() += .15f;
  if (!PrepareCartesian(above, true, 512)) {
    report_.message = "Task 8 line to task 4 target +Z 15 cm: " + report_.message;
    return false;
  }
  backoff.path_type = LINE;
  backoff.cart_pose_cmd = above.cart_pose_cmd;
  backoff.cart_pose_cmd.x() -= .15f;
  if (!PrepareCartesian(backoff, true)) {
    report_.message = "Task 8 base -X 15 cm retreat: " + report_.message;
    return false;
  }
  pre_approach.path_type = LINE;
  pre_approach.cart_pose_cmd = *door_circle_end_;
  pre_approach.cart_pose_cmd.x() -= .15f;
  if (!PrepareCartesian(pre_approach, true, 512)) {
    report_.message = "Task 8 line to opening circle endpoint -X 15 cm: " + report_.message;
    return false;
  }
  below.path_type = LINE;
  below.cart_pose_cmd = *door_circle_end_;
  below.cart_pose_cmd.z() -= .05f;
  if (!PrepareCartesian(below, true, 512)) {
    report_.message = "Task 8 line to opening circle endpoint -Z 5 cm: " + report_.message;
    return false;
  }
  regrasp.path_type = LINE;
  regrasp.cart_pose_cmd = *door_circle_end_;
  if (!PrepareCartesian(regrasp, true, 512)) {
    report_.message = "Task 8 line from below to the opening circle endpoint: " + report_.message;
    return false;
  }
  if (!PrepareDoorCircle(circle, true)) {
    report_.message = "Task 8 closing arc from the opening circle endpoint: " + report_.message;
    return false;
  }
  if (!PrepareJoint(zero_joints_, zero)) return false;
  std::cout << "[Skill] task 8 replay: " << points->size() << " samples, time scale " << preview.TimeScale()
            << ", duration " << preview.MotionDuration() << " s, peak velocity " << preview.MaxVelocity()
            << " rad/s, peak acceleration " << preview.MaxAcceleration() << " rad/s^2, peak jerk "
            << preview.MaxJerk() << " rad/s^3\n";

  const auto open = GripperCommand(parameters_.gripper_open_position);
  const auto close = GripperCommand(parameters_.gripper_closed_position);
  steps_.push_back({SkillStage::ReplayConnect, connect});
  steps_.push_back({SkillStage::JointReplay, replay});
  steps_.push_back({SkillStage::DoorAbove, above});
  steps_.push_back({SkillStage::DoorBackoff, backoff});
  steps_.push_back({SkillStage::DoorPreApproach, pre_approach});
  steps_.push_back({SkillStage::DoorBelow, below});
  steps_.push_back({SkillStage::DoorRegrasp, regrasp});
  steps_.push_back({SkillStage::CloseGripper, close});
  steps_.push_back({SkillStage::ReverseCircle, circle});
  steps_.push_back({SkillStage::OpenGripper, open});
  steps_.push_back({SkillStage::Return, zero});
  steps_.push_back({SkillStage::CloseGripper, close});
  return true;
}

bool SkillExecutor::MoveSequence(const std::vector<Eigen::Matrix<double, 6, 1>>& target_poses) {
  if (!context_ready_ || target_poses.empty() || target_poses.size() > SkillRequest::kMaxTargetPoses) return false;
  // Preflight every point before submitting any movement. Reuse this round's
  // joint goals on subsequent cycles; no second scheduling queue is needed.
  for (const auto& pose : target_poses)
    if (!Approach(pose)) return false;
  if (pause_seconds_ > 0.) steps_.push_back({SkillStage::Pause, MoveCommand{}});
  return true;
}

bool SkillExecutor::Start(const SkillRequest& request, double t, const Eigen::VectorXf& q, const Eigen::VectorXf& dq) {
  if (active_) return false;
  steps_.clear();
  report_ = {};
  report_.request_id = request.request_id;
  report_.client_token = request.client_token;
  report_.task_id = static_cast<int>(request.type);
  report_.status = SkillStatus::Running;
  const auto request_error = ValidateSkillRequest(request);
  if (!request_error.empty()) {
    Finish(SkillStatus::Failed, request_error);
    return false;
  }
  report_.cycle = 1;
  report_.cycle_count = request.cycles;
  pause_seconds_ = request.pause_seconds;
  if (!std::isfinite(t) || q.size() != manipulation_.GetDoF() || dq.size() != q.size() || !q.allFinite() || !dq.allFinite()) {
    Finish(SkillStatus::Failed, "Invalid skill start feedback");
    return false;
  }
  preview_joints_ = manipulation_.Get().row(0).head<6>().transpose();
  context_ready_ = true;
  observation_wait_ = observation_stable_ = -1.;
  bool valid = false;
  switch (request.type) {
    case SkillType::Observe: {
      MoveCommand observe;
      valid = PrepareJoint(zero_joints_, observe);
      if (valid) { steps_.push_back({SkillStage::GoToZero, observe}); OpenGripper(); }
      break;
    }
    case SkillType::Approach:
      if (request.target_pose) valid = Approach(*request.target_pose);
      break;
    case SkillType::OpenGripper:
      valid = OpenGripper();
      break;
    case SkillType::CloseGripper:
      valid = CloseGripper();
      break;
    case SkillType::OpenDoor:
      if (request.target_pose) valid = OpenDoor(*request.target_pose);
      break;
    case SkillType::MoveRelative:
      if (request.delta_target_pose) valid = MoveRelative(*request.delta_target_pose);
      break;
    case SkillType::TurnKnob:
      if (request.target_pose) valid = TurnKnob(*request.target_pose);
      break;
    case SkillType::PressButton:
      if (request.target_pose) valid = PressButton(request);
      break;
    case SkillType::CloseDoor:
      valid = CloseDoor();
      break;
    case SkillType::MoveSequence:
      valid = MoveSequence(request.target_poses);
      break;
    default:
      break;
  }
  context_ready_ = false;
  if (!valid) {
    const auto reason = report_.message.empty() ? "Invalid skill or unavailable gripper" : report_.message;
    steps_.clear();
    const bool reject_preflight = request.type >= SkillType::MoveRelative && request.type <= SkillType::CloseDoor;
    Finish(reject_preflight ? SkillStatus::Rejected : SkillStatus::Failed, reason);
    return false;
  }
  active_ = true;
  issued_ = false;
  index_ = 0;
  last_time_ = t;
  report_.step_count = static_cast<int>(steps_.size());
  return true;
}

bool SkillExecutor::PrepareCurrentStep(double t, const Eigen::VectorXf& q, const Eigen::VectorXf& dq) {
  auto& step = steps_[index_];
  // Rebase each stage on the last command, even if the feedback is still catching up.
  const Eigen::VectorXf hold = manipulation_.Get().row(0).transpose();
  manipulation_.Initialize(t, q, dq, hold);
  const bool reverse_circle = step.stage == SkillStage::ReverseCircle;
  const bool circle = step.stage == SkillStage::Circle || reverse_circle;
  if (circle || step.stage == SkillStage::LowerTool || step.stage == SkillStage::Retreat || step.stage == SkillStage::ApproachLinear ||
      step.stage == SkillStage::AdvanceLinear || step.stage == SkillStage::SideShiftLinear ||
      step.stage == SkillStage::DepartCircle) {
    preview_joints_ = hold.head<6>();
    if (circle) {
      if (!PrepareDoorCircle(step.command, reverse_circle)) return false;
    } else if (step.stage == SkillStage::DepartCircle) {
      if (!PrepareDepartureCircle(step.command)) return false;
    } else {
      if (step.stage == SkillStage::SideShiftLinear) {
        step.command.cart_pose_cmd = kinematics_->ForwardKinematics(preview_joints_);
        step.command.cart_pose_cmd.y() += .05f;
      } else if (step.stage == SkillStage::LowerTool)
        step.command = LowerTool(kinematics_->ForwardKinematics(preview_joints_));
      else if (step.stage == SkillStage::Retreat) {
        const auto start = kinematics_->ForwardKinematics(preview_joints_);
        if (report_.task_id == static_cast<int>(SkillType::PressButton))
          step.command.cart_pose_cmd = ShiftAlongToolX(start, -button_retreat_distance_);
        else
          step.command = Retreat(start);
      }
      if (!PrepareCartesian(step.command, true)) return false;
    }
  }
  if (step.stage == SkillStage::DoorAbove || step.stage == SkillStage::DoorBackoff ||
      step.stage == SkillStage::DoorPreApproach || step.stage == SkillStage::DoorBelow ||
      step.stage == SkillStage::DoorRegrasp) {
    preview_joints_ = hold.head<6>();
    if (!PrepareCartesian(step.command, true, 512)) return false;
  }
  return manipulation_.Set(step.command);
}

void SkillExecutor::LogToleranceViolations(const Eigen::VectorXf& q) const {
  const auto& step = steps_[index_];
  if (step.command.path_type == GRIP) return;

  const auto log_if_exceeded = [&](const char* quantity, double value, double limit, const char* unit, int joint = 0) {
    if (value > limit) {
      auto message = StageDiagnostic(report_);
      if (joint > 0) message << " J" << joint;
      message << ' ' << quantity << ' ' << value << ' ' << unit << " exceeds " << limit << ' ' << unit << '\n';
      std::cerr << message.str();
    }
  };

  if (step.command.path_type == JOIN) {
    for (int i = 0; i < manipulation_.GetArmDoF(); ++i)
      log_if_exceeded("position error", std::abs(q(i) - step.command.joint_pos_cmd.head<6>()(i)),
                      parameters_.joint_tolerance, "rad", i + 1);
    return;
  }
  const auto actual = kinematics_->ForwardKinematics(q.head<6>());
  const auto& goal = step.command.cart_pose_cmd;
  const Eigen::Quaternionf a(actual(3), actual(4), actual(5), actual(6)), b(goal(3), goal(4), goal(5), goal(6));
  log_if_exceeded("TCP position error", (actual.head<3>() - goal.head<3>()).norm(), parameters_.position_tolerance, "m");
  log_if_exceeded("TCP orientation error", a.angularDistance(b), parameters_.orientation_tolerance, "rad");
}

void SkillExecutor::Update(double t, const Eigen::VectorXf& q, const Eigen::VectorXf& dq) {
  if (!active_) return;
  if (q.size() != manipulation_.GetDoF() || dq.size() != q.size() || !q.allFinite() || !dq.allFinite()) {
    Finish(SkillStatus::Failed, "Invalid skill feedback");
    return;
  }
  if (!std::isfinite(t) || t < last_time_) {
    Finish(SkillStatus::Failed, "Skill time moved backwards");
    return;
  }
  last_time_ = t;
  if (issued_) {
    if (steps_[index_].stage == SkillStage::Pause) {
      if (t - pause_started_ < pause_seconds_) return;
    } else {
      if (manipulation_.GetStatus() == Error) {
        Finish(SkillStatus::Failed, "Motion control failed");
        return;
      }
      if (manipulation_.HasPendingCommands() || manipulation_.GetStatus() != Status::Idle) return;
      if (steps_[index_].stage == SkillStage::OpenGripper) {
        const float target = steps_[index_].command.hand_pos_cmd;
        const bool settled = (target <= kGripperOpenAcceptancePosition ? q(q.size()-1) <= kGripperOpenAcceptancePosition : std::abs(q(q.size()-1) - target) <= .02f) &&
                             std::abs(dq(dq.size()-1)) <= 0.05f;
        if (!settled) open_settled_since_ = t;
        if (!settled || t - open_settled_since_ < 0.15) {
          if (t - open_started_ >= 8.)
            Finish(SkillStatus::Rejected, "J7 did not settle at the open target");
          return;
        }
      }
      if (report_.task_id == static_cast<int>(SkillType::Observe)) {
        if (observation_wait_ < 0.) observation_wait_ = t;
        const bool settled = (q.head<6>() - zero_joints_).cwiseAbs().maxCoeff() <= .02f &&
          dq.head<6>().cwiseAbs().maxCoeff() <= .05f;
        if (!settled) observation_stable_ = -1.;
        else if (observation_stable_ < 0.) observation_stable_ = t;
        if (!settled || t - observation_stable_ < .2) {
          if (t - observation_wait_ > 8.) Finish(SkillStatus::Rejected, "Observation pose did not settle");
          return;
        }
      }
      LogToleranceViolations(q);
      if (steps_[index_].stage == SkillStage::Circle && report_.task_id == static_cast<int>(SkillType::OpenDoor))
        door_circle_end_ = steps_[index_].command.cart_pose_cmd;
    }
    if (!AdvanceStep()) return;
  }
  report_.stage = steps_[index_].stage;
  report_.step = static_cast<int>(index_ + 1);
  if (report_.stage == SkillStage::Pause) {
    pause_started_ = t;
    issued_ = true;
    return;
  }
  if (report_.stage == SkillStage::OpenGripper) {
    open_started_ = open_settled_since_ = t;
    const float target = steps_[index_].command.hand_pos_cmd;
    const auto plan = manipulation_.Get();
    // A repeated open request keeps the existing stationary open command.
    if (std::abs(plan(0, plan.cols()-1) - target) <= 1e-5f &&
        std::abs(plan(1, plan.cols()-1)) <= 1e-5f &&
        (target <= kGripperOpenAcceptancePosition ? q(q.size()-1) <= kGripperOpenAcceptancePosition : std::abs(q(q.size()-1) - target) <= .02f) &&
        std::abs(dq(dq.size()-1)) <= 0.05f) {
      issued_ = true;
      return;
    }
  }
  if (!PrepareCurrentStep(t, q, dq)) {
    Finish(SkillStatus::Failed, report_.message.empty() ? "Re-anchored skill stage failed planning or joint limits" : report_.message);
    return;
  }
  issued_ = true;
}

bool SkillExecutor::AdvanceStep() {
  if (++index_ == steps_.size()) {
    if (report_.cycle == report_.cycle_count) {
      Finish(SkillStatus::Succeeded, "Skill actions completed");
      return false;
    }
    ++report_.cycle;
    index_ = 0;
  }
  issued_ = false;
  return true;
}

void SkillExecutor::Finish(SkillStatus status, const std::string& message) {
  if (report_.task_id == static_cast<int>(SkillType::OpenDoor)) {
    if (status == SkillStatus::Succeeded) {
      door_reference_ready_ = door_target_.has_value() && door_circle_end_.has_value();
      if (door_reference_ready_) {
        report_.closed_door_reference = *door_target_;
        Eigen::Matrix<double, 6, 1> opened;
        opened.head<3>() = door_circle_end_->head<3>().cast<double>();
        opened.tail<3>() = PoseQuaternion(*door_circle_end_).normalized().toRotationMatrix().eulerAngles(2,1,0).reverse().cast<double>();
        report_.open_door_reference = opened;
      }
    }
    else ClearDoorReference();
  }
  active_ = false;
  context_ready_ = false;
  issued_ = false;
  report_.status = status;
  report_.message = message;
}

}  // namespace cm1_skill
