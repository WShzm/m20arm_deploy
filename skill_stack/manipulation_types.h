#ifndef MANIPULATION_TYPES_H_
#define MANIPULATION_TYPES_H_

#include <Eigen/Core>
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <bitset>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <tuple>
#include <vector>
#include <stdexcept>
#include "log4cplus_dr/dr_logger.hpp"
#include "magic_enum/magic_enum.hpp"

namespace cm1_skill {


const int SPACE_CHAR_NUM = 10;
inline constexpr int CHAR_NUM = SPACE_CHAR_NUM;
inline constexpr float kDeg2Rad = M_PI / 180.;
inline constexpr float kRad2Deg = 180. / M_PI;
inline constexpr float kTcpPositionTolerance = .001f;
inline constexpr double kDurationTolerance = 1e-6;

// Native TCP pose: [x,y,z,qw,qx,qy,qz] in base_link, position in metres.
// Joint: 3x6; Cartesian: 3x7 (pose; linear/angular velocity; linear/angular acceleration).
// Cartesian velocity/acceleration use columns 0..5; column 6 is unused padding.
// ArmControl receives PathType explicitly. Gripper: 3x1.
using MotionData = Eigen::Matrix<float, 3, Eigen::Dynamic>;

enum ArmType { CM1ARM = 2 };

enum HandType { GRIPPER, DEXTEROUS, NO_HAND };

enum PathType {
  LINE,
  CIRC,
  JOIN,
  GRIP,
  NONE,
  ROTA
};

enum InterpolationType {};

enum TrajectoryType { Trapezoidal, Cubic, Quintic };

enum class CircleConstraintType { Interim, Center };
using ConstraintType = CircleConstraintType;

enum Status { Init, Idle, Work, Error };

enum class MotionExecutionStatus { Idle, Planning, Executing, Paused, Finished, Error, Cancelled };

struct PlanningState {
  double t = 0.;  // Execute-session time of the processed input, not hardware sample time.
  Eigen::VectorXf q;
  Eigen::VectorXf dq;
  Eigen::Matrix<float, 7, 1> tcp_actual = Eigen::Matrix<float, 7, 1>::Zero();
};

struct ToolDynamicParameters {
  double m;
  double mx;
  double my;
  double mz;
  double ixx;
  double ixy;
  double ixz;
  double iyy;
  double iyz;
  double izz;
};

struct JointReplaySample {
  double t = 0.;
  Eigen::Matrix<float, 6, 1> joints = Eigen::Matrix<float, 6, 1>::Zero();
};

struct MoveCommand {
  PathType path_type = PathType::JOIN;
  Eigen::Matrix<float, 7, 1> cart_pose_cmd = Eigen::Matrix<float, 7, 1>::Zero();
  // Reference planners use seven slots. CM1 controls J1-J6; slot 7 stays zero.
  // The independent gripper continues to use hand_pos_cmd.
  Eigen::Matrix<float, 7, 1> joint_pos_cmd = Eigen::Matrix<float, 7, 1>::Zero();
  float hand_pos_cmd = 0.0f;
  // CIRC only: all geometry is expressed in base_link, in metres.
  Eigen::Matrix<float, 7, 1> cart_constraint = Eigen::Matrix<float, 7, 1>::Unit(3);
  ConstraintType constraint_type = ConstraintType::Interim;
  // Center arcs can interpolate the requested tool orientation by arc progress.
  bool circle_interpolate_orientation = false;
  // ROTA only: joint targets at evenly spaced angles, including both ends.
  std::shared_ptr<const std::vector<Eigen::Matrix<float, 6, 1>>> rotation_joints;
  // JOIN only: absolute J1-J6 samples, with elapsed seconds from the CSV.
  std::shared_ptr<const std::vector<JointReplaySample>> joint_replay;
  // Zero keeps automatic timing. A positive duration rescales the prepared
  // replay without changing its joint-space curve; excessive rates reject it.
  double joint_replay_duration = 0.;
  double joint_replay_max_velocity = 2.;
  double joint_replay_max_acceleration = 5.;
  double joint_replay_max_jerk = 60.;  // rad/s^3
};

struct GraspCommand {};


}  // namespace cm1_skill
#endif  // MANIPULATION_TYPES_H_
