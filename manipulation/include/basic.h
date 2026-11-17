#ifndef __BASIC_H__
#define __BASIC_H__

#include <math.h>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <bitset>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <tuple>
#include <vector>
#include "magic_enum/magic_enum.hpp"

const float MinimumAngle = 0.000001;  // Depend on Encoder Minimum Resolution, Unit: rad
const float MinimumValue = 0.000001;  // Depend on Encoder Minimum Resolution
const float min_arc_length = 0.001;   // 0.001 Meter = 1 Millimeters

enum PathType {
  LINE,  // Line Path
  CIRC,  // Circle Path
  JOIN,  // Joint Position to Joint Position
  GRIP,  // Gripper Close or Open
  IDLE   // Idle
};

enum InterpolationType {};

enum TrajectoryType { Trapezoidal, Cubic, Quintic };

enum ArmStatus { Idle, Run, Error };

enum GripperCommand { Open, Close };

struct MoveCommand {
  PathType path_type = PathType::JOIN;
  Eigen::Matrix<float, 7, 1> task_pose_goal = Eigen::Matrix<float, 7, 1>::Zero();
  Eigen::Matrix<float, 7, 1> task_pose_core = Eigen::Matrix<float, 7, 1>::Zero();
  Eigen::Matrix<float, 6, 1> joint_pos_goal = Eigen::Matrix<float, 6, 1>::Zero();
  GripperCommand gripper_cmd = GripperCommand::Close;
};

struct GraspCommand {};

Eigen::Vector3f OrientationError(Eigen::Vector4f o_des, Eigen::Vector4f o_now);
Eigen::Vector3f OrientationError(Eigen::Matrix3f R_des, Eigen::Matrix3f R_now);
float CubicSplinePosition(float x0, float v0, float xf, float vf, float t, float T);
float CubicSplineVelocity(float x0, float v0, float xf, float vf, float t, float T);
float ClampValue(float value, float min, float max);
Eigen::Matrix<float, 7, 1> TF2Pose(Eigen::Matrix4f T);
Eigen::Matrix4f Pose2TF(Eigen::Matrix<float, 7, 1> pose);
Eigen::Matrix3f Euler2RM(Eigen::Vector3f euler);
Eigen::Matrix3f Euler2RotationMatrix(const float roll, const float pitch, const float yaw);
Eigen::Matrix4f InverseTMatrix4f(Eigen::Matrix4f T);
Eigen::Matrix4d InverseTMatrix4d(Eigen::Matrix4d T);
Eigen::VectorXd RandomVector(Eigen::VectorXd min_value, Eigen::VectorXd max_value);
std::array<double, 6> RandomArray(std::array<double, 6> min_value, std::array<double, 6> max_value);

#endif  // __BASIC_H__