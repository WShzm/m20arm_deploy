#include "basic.h"

Eigen::Vector3f OrientationError(Eigen::Vector4f o_des, Eigen::Vector4f o_now) {
  Eigen::Quaternionf Q_des(o_des(0), o_des(1), o_des(2),
                           o_des(3));  // w, x, y, z
  Q_des.normalize();
  Eigen::Quaternionf Q_now(o_now(0), o_now(1), o_now(2), o_now(3));
  Q_now.normalize();
  Eigen::Quaternionf Q_error = Q_des * Q_now.inverse();
  Eigen::Vector3f error;
  error << Q_error.x(), Q_error.y(), Q_error.z();
  return error;
}

Eigen::Vector3f OrientationError(Eigen::Matrix3f R_des, Eigen::Matrix3f R_now) {
  Eigen::Vector3f error;
  return error;
}

float CubicSplinePosition(float x0, float v0, float xf, float vf, float t, float T) {
  if (t >= T) return xf;
  float a, b, c, d;
  d = x0;
  c = v0;
  a = (vf * T - 2 * xf + v0 * T + 2 * x0) / pow(T, 3);
  b = (3 * xf - vf * T - 2 * v0 * T - 3 * x0) / pow(T, 2);
  return a * pow(t, 3) + b * pow(t, 2) + c * t + d;
}

float CubicSplineVelocity(float x0, float v0, float xf, float vf, float t, float T) {
  if (t >= T) return 0;
  float a, b, c;
  c = v0;
  a = (vf * T - 2 * xf + v0 * T + 2 * x0) / pow(T, 3);
  b = (3 * xf - vf * T - 2 * v0 * T - 3 * x0) / pow(T, 2);
  return 3. * a * pow(t, 2) + 2. * b * t + c;
}

float ClampValue(float value, float min, float max) {
  if (min > max) {
    std::cerr << "Error Limit Range!" << std::endl;
    return value;
  }
  if (value > max) return max;
  if (value < min) return min;
  return value;
}

Eigen::Matrix<float, 7, 1> TF2Pose(Eigen::Matrix4f T) {
  Eigen::Matrix<float, 7, 1> pose;  // x, y, z, Qx, Qy, Qz, Qw
  Eigen::Quaternionf Q(T.block<3, 3>(0, 0));
  Q.normalize();
  pose << T(0, 3), T(1, 3), T(2, 3), Q.x(), Q.y(), Q.z(), Q.w();
  return pose;
}

Eigen::Matrix4f Pose2TF(Eigen::Matrix<float, 7, 1> pose) {
  Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
  Eigen::Quaternionf Q(pose(6), pose(3), pose(4), pose(5));  // Qw, Qx, Qy, Qz
  Q.normalize();
  T.block<3, 1>(0, 3) = pose.head(3);
  T.block<3, 3>(0, 0) = Q.toRotationMatrix();
  return T;
}

Eigen::Matrix3f Euler2RM(Eigen::Vector3f euler) {
  Eigen::AngleAxisf roll_angle(euler(0), Eigen::Vector3f::UnitX());
  Eigen::AngleAxisf pitch_angle(euler(1), Eigen::Vector3f::UnitY());
  Eigen::AngleAxisf yaw_angle(euler(2), Eigen::Vector3f::UnitZ());
  Eigen::Quaternionf q = roll_angle * pitch_angle * yaw_angle;
  Eigen::Matrix3f R = q.toRotationMatrix();
  return R;
}

Eigen::Matrix3f Euler2RotationMatrix(const float roll, const float pitch, const float yaw) {
  Eigen::AngleAxisf rollAngle(roll, Eigen::Vector3f::UnitX());
  Eigen::AngleAxisf pitchAngle(pitch, Eigen::Vector3f::UnitY());
  Eigen::AngleAxisf yawAngle(yaw, Eigen::Vector3f::UnitZ());
  Eigen::Quaternionf q = yawAngle * pitchAngle * rollAngle;
  return q.toRotationMatrix();
}

Eigen::Matrix4f InverseTMatrix4f(Eigen::Matrix4f T) {
  Eigen::Matrix4f T_inv = Eigen::Matrix4f::Identity();
  T_inv.block<3, 3>(0, 0) = T.block<3, 3>(0, 0).transpose();
  T_inv.block<3, 1>(0, 3) = -T.block<3, 3>(0, 0).transpose() * T.block<3, 1>(0, 3);
  return T_inv;
}

Eigen::Matrix4d InverseTMatrix4d(Eigen::Matrix4d T) {
  Eigen::Matrix4d T_inv = Eigen::Matrix4d::Identity();
  T_inv.block<3, 3>(0, 0) = T.block<3, 3>(0, 0).transpose();
  T_inv.block<3, 1>(0, 3) = -T.block<3, 3>(0, 0).transpose() * T.block<3, 1>(0, 3);
  return T_inv;
}

Eigen::VectorXd RandomVector(Eigen::VectorXd min_value, Eigen::VectorXd max_value) {
  if (min_value.size() != max_value.size()) {
    std::cout << "Two Vector Size Differ!" << std::endl;
    return Eigen::VectorXd::Zero(min_value.size());
  }
  Eigen::VectorXd v = Eigen::VectorXd::Zero(min_value.size());
  std::default_random_engine e(time(NULL));
  for (int i = 0; i < min_value.size(); i++) {
    std::uniform_real_distribution<double> v_i(min_value(i), max_value(i));
    v(i) = v_i(e);
  }
  return v;
}

std::array<double, 6> RandomArray(std::array<double, 6> min_value, std::array<double, 6> max_value) {
  std::array<double, 6> array;
  array.fill(0.0);
  std::default_random_engine e(time(NULL));
  for (int i = 0; i < 6; i++) {
    std::uniform_real_distribution<double> array_i(min_value[i], max_value[i]);
    array[i] = array_i(e);
  }
  return array;
}