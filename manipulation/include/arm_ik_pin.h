#pragma once

#include <cmath>
#include <iostream>
#include <vector>
#include <string>
#include <Eigen/Dense>

#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/spatial/explog.hpp>

class ArmIK {
private:
  double getDistance(const std::string& joint_1, const std::string& joint_2, Eigen::VectorXd q_current);

  std::string ee_name_;

public:
  pinocchio::Model reduced_model_;
  pinocchio::Data reduced_data_;

  pinocchio::FrameIndex R_id_;

  const int max_iter = 10;
  const double tol = 1e-4;
  const double damp = 1e-3;
  const double dt = 1.0;

  ArmIK(const std::string urdf_path, const std::string& ee_name);
  ArmIK(const std::string urdf_path, const std::string& ee_name, const Eigen::VectorXd& q_init);

  void updateFK(const Eigen::VectorXd& q);
  Eigen::VectorXd computIK(const Eigen::Matrix4d& Tl,
                           const Eigen::VectorXd& q_last);
};

