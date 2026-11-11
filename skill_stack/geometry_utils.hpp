#ifndef GEOMETRY_UTILS_HPP_
#define GEOMETRY_UTILS_HPP_

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <array>
#include <bitset>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>
#include <kdl/frames.hpp>

namespace cm1_skill {


inline float CubicSplinePosition(float x0, float v0, float xf, float vf, float t, float T) {
  if (t >= T) return xf;
  float a, b, c, d;
  d = x0;
  c = v0;
  a = (vf * T - 2 * xf + v0 * T + 2 * x0) / pow(T, 3);
  b = (3 * xf - vf * T - 2 * v0 * T - 3 * x0) / pow(T, 2);
  return a * pow(t, 3) + b * pow(t, 2) + c * t + d;
}

inline float CubicSplineVelocity(float x0, float v0, float xf, float vf, float t, float T) {
  if (t >= T) return 0;
  float a, b, c;
  c = v0;
  a = (vf * T - 2 * xf + v0 * T + 2 * x0) / pow(T, 3);
  b = (3 * xf - vf * T - 2 * v0 * T - 3 * x0) / pow(T, 2);
  return 3. * a * pow(t, 2) + 2. * b * t + c;
}

inline float ClampValue(float value, float min, float max) {
  if (min > max) {
    std::cerr << "Error Limit Range!" << std::endl;
    return value;
  }
  if (value > max) return max;
  if (value < min) return min;
  return value;
}

// Native TCP poses are [x,y,z,qw,qx,qy,qz].
template <typename Derived>
inline Eigen::Quaternion<typename Derived::Scalar> PoseQuaternion(const Eigen::MatrixBase<Derived>& pose) {
  return Eigen::Quaternion<typename Derived::Scalar>(pose(3), pose(4), pose(5), pose(6));
}

template <typename Derived, typename Quaternion>
inline void SetPoseQuaternion(Eigen::MatrixBase<Derived>& pose, const Quaternion& quaternion) {
  pose(3) = quaternion.w();
  pose(4) = quaternion.x();
  pose(5) = quaternion.y();
  pose(6) = quaternion.z();
}

inline bool IsValidPose(const Eigen::Matrix<float, 7, 1>& pose) {
  const float norm = pose.tail<4>().stableNorm();
  return pose.allFinite() && std::isfinite(norm) && norm > 1e-8f;
}

inline void NormalizeQuaternion(Eigen::Matrix<float, 7, 1>& pose) {
  SetPoseQuaternion(pose, PoseQuaternion(pose).normalized());
}

inline Eigen::Matrix<float, 7, 1> TF2Pose(Eigen::Matrix4f T) {
  Eigen::Matrix<float, 7, 1> pose;
  Eigen::Quaternionf Q(T.block<3, 3>(0, 0));
  Q.normalize();
  pose << T(0, 3), T(1, 3), T(2, 3), Q.w(), Q.x(), Q.y(), Q.z();
  return pose;
}

inline Eigen::Matrix4f Pose2TF(Eigen::Matrix<float, 7, 1> pose) {
  Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
  Eigen::Quaternionf Q(pose(3), pose(4), pose(5), pose(6));
  Q.normalize();
  T.block<3, 1>(0, 3) = pose.head(3);
  T.block<3, 3>(0, 0) = Q.toRotationMatrix();
  return T;
}

inline std::array<double, 7> StringToPoseArray(const std::string& poseStr) {
  std::array<double, 7> result{0};
  std::stringstream ss(poseStr);
  std::string value;
  int i = 0;
  while (std::getline(ss, value, ',') && i < 7) result[i++] = std::stod(value);
  return result;
}

inline Eigen::VectorXf ChangeJointOrder(Eigen::VectorXf vector) {
  return Eigen::VectorXf::Zero(vector.rows());
}

template <typename T>
inline void transformEigenToKDLImpl(const T& e, KDL::Frame& k) {
  for (unsigned int i = 0; i < 3; ++i) k.p[i] = e(i, 3);
  for (unsigned int i = 0; i < 9; ++i) k.M.data[i] = e(i / 3, i % 3);
}

template <typename T>
inline void transformKDLToEigenImpl(const KDL::Frame& k, T& e) {
  for (unsigned int i = 0; i < 3; ++i) e(i, 3) = k.p[i];
  for (unsigned int i = 0; i < 9; ++i) e(i / 3, i % 3) = k.M.data[i];
  e(3, 0) = 0.0;
  e(3, 1) = 0.0;
  e(3, 2) = 0.0;
  e(3, 3) = 1.0;
}

inline void transformEigenToKDL(const Eigen::Isometry3d& e, KDL::Frame& k) { transformEigenToKDLImpl(e, k); }
inline void transformKDLToEigen(const KDL::Frame& k, Eigen::Isometry3d& e) { transformKDLToEigenImpl(k, e); }
inline void transformEigenToKDL(const Eigen::Matrix4d& e, KDL::Frame& k) { transformEigenToKDLImpl(e, k); }
inline void transformKDLToEigen(const KDL::Frame& k, Eigen::Matrix4d& e) { transformKDLToEigenImpl(k, e); }

inline void transformKDLToEigen(const KDL::Rotation& rotation, Eigen::Matrix3d& matrix) {
  for (int i = 0; i < 9; ++i) matrix(i / 3, i % 3) = rotation.data[i];
}
inline void transformKDLToEigen(const KDL::Vector& value, Eigen::Vector3d& vector) {
  vector << value.x(), value.y(), value.z();
}

inline void twistEigenToKDL(const Eigen::Matrix<double, 6, 1>& e, KDL::Twist& k) {
  for (int i = 0; i < 6; ++i) k[i] = e[i];
}

inline void twistKDLToEigen(const KDL::Twist& k, Eigen::Matrix<double, 6, 1>& e) {
  for (int i = 0; i < 6; ++i) e[i] = k[i];
}

inline std::string vectorToString(Eigen::Matrix<float, -1, 1> vec) {
  const Eigen::IOFormat custom_format(4, Eigen::DontAlignCols, ", ", "", "[", "]");
  std::stringstream ss;
  ss << vec.format(custom_format);
  return ss.str();
}

inline std::string vector7ToString(Eigen::Matrix<float, 7, 1> vec) {
  const Eigen::IOFormat custom_format(4, Eigen::DontAlignCols, ", ", "", "", ",");
  std::stringstream ss;
  ss << vec.format(custom_format);
  return ss.str();
}

inline std::string matrixToString(Eigen::Matrix<float, -1, -1> mat) {
  const Eigen::IOFormat custom_format(4, Eigen::DontAlignCols, ", ", "\n", "[", "]");
  std::stringstream ss;
  ss << mat.format(custom_format);
  return ss.str();
}

inline std::string matrix3xToString(Eigen::Matrix<float, 3, -1> mat) {
  const Eigen::IOFormat custom_format(4, Eigen::DontAlignCols, ", ", "\n", "[", "]");
  std::stringstream ss;
  ss << mat.format(custom_format);
  return ss.str();
}

inline std::string intToBinary(int num) {
  std::bitset<32> bits(num);
  std::string binary = bits.to_string();
  size_t first_one = binary.find('1');
  return first_one == std::string::npos ? "0" : binary.substr(first_one);
}


}  // namespace cm1_skill
#endif  // GEOMETRY_UTILS_HPP_
