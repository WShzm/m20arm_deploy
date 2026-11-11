#ifndef CM1_SKILL_TYPES_H_
#define CM1_SKILL_TYPES_H_

#include <Eigen/Dense>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace cm1_skill {


enum class SkillType : int {
  None = 0, Approach = 1, OpenGripper = 2, CloseGripper = 3, OpenDoor = 4,
  MoveRelative = 5, TurnKnob = 6, PressButton = 7, CloseDoor = 8, MoveSequence = 9, Observe = 10
};
enum class SkillStatus { Idle, Accepted, Running, Succeeded, Failed, Cancelled, Rejected };
enum class SkillStage {
  None, Approach, CloseGripper, Circle, OpenGripper, Retreat, Return, Pause, MoveRelative,
  TurnKnob, Press, GoToZero, ReverseCircle, ApproachLinear, Reposition, AdvanceLinear, LowerTool, DepartCircle, SideShiftLinear,
  ReplayConnect, JointReplay, DoorAbove, DoorBackoff, DoorPreApproach, DoorBelow, DoorRegrasp
};

struct SkillParameters {
  static constexpr bool kEnableDoorDeparture = true;  // OpenDoor departure arc and return to Zero.

  double gripper_open_position = -1.1868;
  double gripper_closed_position = 0.;
  double door_approach_distance = .06;  // m, along base_link X
  double door_grasp_x_offset = .01;  // m, along base_link X
  double door_grasp_y_offset = -.02;  // m, along base_link Y
  double door_circle_radius = .08;
  double door_open_angle = 1.5707963267948966;  // rad
  double door_drop_retreat_distance = .05;  // m, along base_link -X while lowering
  double door_retreat_distance = .08;  // m, along base_link -X after lowering
  double door_retreat_drop = .05;  // m, along base_link -Z
  double door_departure_radius = .50;  // m
  double knob_turn_angle = 1.5707963267948966;  // rad
  double button_approach_distance = .05;  // m
  double button_press_distance = .09;  // m
  double max_cartesian_sample_joint_change = .10;  // rad
  std::string close_door_joint_csv = "../scripts/1_smoothed_joint.csv";
  double close_door_replay_duration = 10.;  // CSV motion only, seconds.
  double close_door_replay_max_velocity = 2.;  // rad/s
  double close_door_replay_max_acceleration = 5.;  // rad/s^2
  double close_door_replay_max_jerk = 60.;  // rad/s^3
  // Diagnostic thresholds sampled when a trajectory ends.
  double joint_tolerance = .02;
  double position_tolerance = .01;
  double orientation_tolerance = .02;
};

// Shared observation and fallback transition policy; no hardware side effects.
inline bool RecoveryTransitionBlocked(bool prepared, bool returning, bool capturing, int reference_motion) {
  return !prepared || returning || capturing || (reference_motion != 0 && reference_motion != 4);
}
inline constexpr float kGripperOpenAcceptancePosition = -1.1f;

inline bool ObservationFeedbackSettled(const Eigen::VectorXf& q, const Eigen::VectorXf& dq, const Eigen::VectorXf& goal) {
  return q.size()==7 && dq.size()==7 && goal.size()==7 && q.allFinite() && dq.allFinite() && goal.allFinite() &&
    (q.head<6>()-goal.head<6>()).cwiseAbs().maxCoeff() <= .02f &&
    (goal(6) <= kGripperOpenAcceptancePosition ? q(6) <= kGripperOpenAcceptancePosition : std::abs(q(6)-goal(6)) <= .02f) && dq.head<6>().cwiseAbs().maxCoeff() <= .02f && std::abs(dq(6)) <= .05f;
}

enum class CameraReference { Task6Observation, Current };

struct SkillRequest {
  static constexpr std::size_t kMaxTargetPoses = 256;

  std::uint64_t request_id = 0;
  SkillType type = SkillType::None;
  // TCP [x,y,z,roll,pitch,yaw], m/rad; R = Rz(yaw)*Ry(pitch)*Rx(roll).
  // Perception receives camera-frame targets; MotionControlWorker resolves them to base_link for SkillExecutor.
  std::optional<Eigen::Matrix<double, 6, 1>> target_pose;
  std::vector<Eigen::Matrix<double, 6, 1>> target_poses;
  int cycles = 1;
  double pause_seconds = 0.;
  // base_link translation and RPY rotation increments, m/rad.
  std::optional<Eigen::Matrix<double, 6, 1>> delta_target_pose;
  CameraReference camera_reference = CameraReference::Task6Observation;
  std::optional<double> button_height_offset_m;
  std::optional<double> button_press_distance_m;
  std::optional<double> button_approach_distance_m;
  std::string client_token;
  std::optional<Eigen::Vector3d> observed_open_handle;
  // Explicit base-frame recovery reference for task 8.
  std::optional<Eigen::Matrix<double, 6, 1>> closed_door_reference;
  std::optional<Eigen::Matrix<double, 6, 1>> open_door_reference;

};

struct SkillReport {
  std::uint64_t event_id = 0;
  std::uint64_t request_id = 0;
  int task_id = 0;
  SkillStatus status = SkillStatus::Idle;
  SkillStage stage = SkillStage::None;
  int step = 0;
  int step_count = 0;
  int cycle = 0;
  int cycle_count = 0;
  std::string message;
  // Position-only closing does not verify that an object has been grasped.
  bool grasp_verified = false;
  std::string client_token;
  std::optional<Eigen::Matrix<double, 6, 1>> closed_door_reference;
  std::optional<Eigen::Matrix<double, 6, 1>> open_door_reference;
};

std::string ValidateSkillRequest(const SkillRequest& request);

inline Eigen::Quaterniond SkillPoseRotation(const Eigen::Matrix<double, 6, 1>& pose) {
  return Eigen::AngleAxisd(pose(5), Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pose(4), Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(pose(3), Eigen::Vector3d::UnitX());
}

inline bool SkillTerminal(SkillStatus status) {
  return status == SkillStatus::Succeeded || status == SkillStatus::Failed || status == SkillStatus::Cancelled || status == SkillStatus::Rejected;
}


}  // namespace cm1_skill

#endif
