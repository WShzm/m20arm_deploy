#ifndef __ARM_KINEMATICS_H__
#define __ARM_KINEMATICS_H__

#include "pinocchio/algorithm/aba.hpp"
#include "pinocchio/algorithm/center-of-mass.hpp"
#include "pinocchio/algorithm/centroidal.hpp"
#include "pinocchio/algorithm/crba.hpp"
#include "pinocchio/algorithm/frames.hpp"
#include "pinocchio/algorithm/jacobian.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/parsers/urdf.hpp"
#include <pinocchio/algorithm/model.hpp>
#include "arm_analytical_ik.h"
#include "basic.h"

class ArmKinematics
{
public:
  ArmKinematics();
  ~ArmKinematics();
  void Update(Eigen::Matrix<float, 6, 1> q, Eigen::Matrix<float, 6, 1> dq = Eigen::Matrix<float, 6, 1>::Zero(),
              Eigen::Matrix<float, 6, 1> ddq = Eigen::Matrix<float, 6, 1>::Zero());
  Eigen::Matrix<float, 7, 1> ForwardKinematics(Eigen::Matrix<float, 6, 1> q);
  bool InverseKinematics(const Eigen::Matrix<float, 7, 1> &pose, Eigen::Matrix<float, 6, 1> &q_in_out);
  Eigen::MatrixXf ComputeJacobian(Eigen::Matrix<float, 6, 1> q);
  Eigen::Matrix<float, 6, 2> DifferentialIK(Eigen::Matrix<float, 6, 1> q, Eigen::Matrix<float, 6, 1> vel, Eigen::Matrix<float, 6, 1> acc);
  float CheckJointPos(int index, float value);
  float CheckJointVel(int index, float value);
  float CheckJointTor(int index, float value);
  std::string GetArmName();
  Eigen::VectorXf GetJointsPosMax();
  Eigen::VectorXf GetJointsPosMin();
  Eigen::VectorXf GetJointsVelMax();
  Eigen::VectorXf GetJointsTorMax();
  Eigen::Matrix4f GetT0E() const;
  Eigen::Matrix<float, 7, 1> GetTCPPose();
  Eigen::Matrix<float, 6, 6> GetJacobian();
  Eigen::Matrix<float, 6, 6> GetJacobianDerivative();
  Eigen::Matrix<float, 6, 1> GetJointPosZero();
  Eigen::Matrix<float, 6, 1> GetJointsPos();
  Eigen::Matrix<float, 6, 1> GetJointsVel();
  Eigen::Matrix<float, 6, 1> GetJointGravity();
  Eigen::Matrix<float, 6, 1> GetRandomJointsPos();
  Eigen::Matrix4f FK_T0E(const Eigen::Matrix<float,6,1>& q);
  void DebugPrintEEFwd(int decimate);
  // ArmKinematics.cpp 内加一个函数：数值IK兜底
  bool IK_Numerical(const Eigen::Matrix<float,7,1>& pose_xyzw,
                                 Eigen::Matrix<float,6,1>& q_in_out);

private:
  float rou_;
  int debug_cnt_ = 0;
  std::string urdf_path_, arm_name_;
  Eigen::Matrix4f TB0_, T6E_, T0E_;
  Eigen::Matrix<float, 6, 1> q_, dq_, ddq_, q_zero_;
  Eigen::Matrix<float, 6, 1> vel_, acc_; // Task
  Eigen::Matrix<float, 6, 6> J_, dJ_;
  Eigen::Matrix<float, 6, 6> M_, C_, M_inv_;
  Eigen::Matrix<float, 6, 1> B_, G_;
  Eigen::Matrix<float, 7, 1> tcp_pose_, pose_zero_;
  pinocchio::ModelTpl<float> model_;
  pinocchio::DataTpl<float> data_;
  pinocchio::FrameIndex tool_id_;
  std::shared_ptr<ArmAnalyticalIK> analytical_ik_ = nullptr;

  void ComputeKinematics();
  void ComputeDynamics();
  void ComputeTCP();
};

#endif // __ARM_KINEMATICS_H__