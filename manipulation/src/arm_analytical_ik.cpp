#include "arm_analytical_ik.h"

ArmAnalyticalIK::ArmAnalyticalIK() {
  float x3 = fabs(-0.27999);
  float z3 = 0.053437;
  l1_ = sqrt(x3 * x3 + z3 * z3);
  float x4 = 0.24983;
  float z4 = 0.030723;
  l2_ = sqrt(x4 * x4 + z4 * z4);
  l3_ = 0.0;
  lb_ = 0.123;
  le_ = 0.2268;  // 0.091 + 0.1358
                 // le_ = 0.1918;  // 0.091 + 0.1358 - 0.035
  le_ = 0.1818;  // 0.091 + 0.1358 - 0.035 - 0.01
  // 82.1951° 17.8156° 5.0104°

  float alpha1 = atan2(x3, z3);
  float alpha2 = M_PI - atan2(x4, z4);
  min_distance_ = sqrt(l1_ * l1_ + l2_ * l2_ - 2 * l1_ * l2_ * cos(17.8156 / 180 * M_PI));
  max_distance_ = l1_ + l2_;

  joints_pos_min_ << -2.6878, 0., -3.0543, -1.85, -1.3089, -1.7453;  // -154°, 0°, -175°, -106°, -75°, -100°
  joints_pos_max_ << 2.6878, 3.4034, 0., 1.85, 1.3089, 1.7453;       // 154°, 195°, 0°, 106°, 75°, 100°
  // joint_vel_max_:180°/s, 195°/s, 180°/s, 225°/s, 225°/s, 225°/s

  q_result_.setZero();
  q_zero_.setZero();
  q_zero_ << 0.00000, 1.38728, 0.00000, 0.00000, -1.30000, 0.00000;
  q_delta_.setZero();
  pose_zero_ << 0.301581, 0., 0.171992, 0., 0., 0., 1.;

  T6E_ = Eigen::Matrix4f::Identity();
  T6E_.block<3, 1>(0, 3) = Eigen::Vector3f(le_, 0., 0.);
  T0E_ = Eigen::Matrix4f::Identity();
  TB0_ = Eigen::Matrix4f::Identity();
  TB0_.block<3, 1>(0, 3) = Eigen::Vector3f(0., 0., lb_);
  std::cout << std::fixed << std::setprecision(5);
}

ArmAnalyticalIK::~ArmAnalyticalIK() {}

bool ArmAnalyticalIK::Solve(Eigen::Matrix4f T0E, Eigen::Matrix<float, 6, 1> &q_in_out) {
  q_result_.setZero();
  float x = T0E(0, 3);
  float y = T0E(1, 3);
  float z = T0E(2, 3);
  float roll = 0.;
  float pitch = 0.;
  float yaw = atan2(y, x);                                          // atan2: input \in [-\infty,\infty], output \in [-pi,+pi]
  T0E_.block<3, 3>(0, 0) = Euler2RotationMatrix(roll, pitch, yaw);  // T0E_.block<3, 3>(0, 0) = T0E.block<3, 3>(0, 0);
  T0E_.block<3, 1>(0, 3) = T0E.block<3, 1>(0, 3);
  // std::cout << "T0E_:\n" << T0E_ << std::endl;
  Eigen::Matrix4f T06 = T0E_ * T6E_.inverse();
  // std::cout << "T06:\n" << T06 << std::endl;

  x = T06(0, 3);
  y = T06(1, 3);
  z = T06(2, 3) - lb_;
  l3_ = sqrt(x * x + y * y + z * z);

  // std::cout << "Distance: " << l3_ << ", max distance: " << max_distance_ << " , min distance: " << min_distance_ << std::endl;
  if (l3_ > min_distance_ && l3_ < max_distance_) {
    float alpha1 = acos(ClampValue((l2_ * l2_ + l3_ * l3_ - l1_ * l1_) / (2 * l2_ * l3_), -1., 1.));  // acos: input \in [-1,1], output \in [0,pi]
    float alpha2 = acos(ClampValue((l1_ * l1_ + l3_ * l3_ - l2_ * l2_) / (2 * l1_ * l3_), -1., 1.));
    float q3 = acos(ClampValue((l1_ * l1_ + l2_ * l2_ - l3_ * l3_) / (2 * l1_ * l2_), -1., 1.));
    q_result_(2) = -(q3 - 17.8156 / 180 * M_PI);
    // std::cout << "q_result: " << q_result_.transpose() << std::endl;
    float q1 = 0.;
    if (fabs(y) > 0.001) {
      q1 = atan2(y, x);
    }
    q_result_(0) = q1;
    // std::cout << "q_result: " << q_result_.transpose() << std::endl;
    float xy = sqrt(x * x + y * y);
    float q2 = atan2(z, xy);
    q_result_(1) = M_PI - q2 - alpha2 - (90 - 82.1951) / 180 * M_PI;
    // std::cout << "q_result: " << q_result_.transpose() << std::endl;
    float q5 = (90 - 82.1951) / 180 * M_PI + q_result_(1) - 17.8156 / 180 * M_PI + q_result_(2) + 5.0104 / 180 * M_PI;  //?
    // std::cout << "q5: " << q5 << std::endl;
    if (fabs(q5) < joints_pos_max_(4)) {
      q_result_(4) = -q5;
      // std::cout << "q_result: " << q_result_.transpose() << std::endl;
      // std::cout << "Joint IK: " << q_result_.transpose() << std::endl;
      q_in_out = q_result_;
      return true;
    }
  }
  return false;
}