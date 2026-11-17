#ifndef __ARM_CONTROL_H__
#define __ARM_CONTROL_H__

#include "arm_kinematics.h"
#include "basic.h"

class ArmControl {
 private:
  ArmStatus status_;
  float control_peroid_;
  Eigen::Matrix<float, 6, 1> joint_pos_, joint_pos_plan_, joint_vel_plan_, joint_tor_plan_;
  Eigen::Matrix<float, 6, 3> joint_cmd_;  // joint position, joint velocity, joint feedforward torque
  std::shared_ptr<ArmKinematics> arm_ptr_;

 public:
  ArmControl();
  ~ArmControl();
  void Update(Eigen::Matrix<float, 6, 1> q, Eigen::Matrix<float, 6, 1> dq);
  bool Run(Eigen::Matrix<float, 3, 7> task_plan);
  bool Run(Eigen::Matrix<float, 6, 3> joint_plan);
  void Servo(Eigen::VectorXf twist_cmd);
  float VelScaleFactorForSingularity(Eigen::VectorXf& dq_cmd, Eigen::JacobiSVD<Eigen::MatrixXf>& svd, Eigen::MatrixXf& pseudo_inverse);
  Eigen::Matrix<float, 6, 3> Get();
  Eigen::Matrix<float, 6, 1> GetTorPlan();
  void Reset();
  bool GetStatus();
  Eigen::Matrix4f GetT0E() const;
  Eigen::Matrix<float, 7, 1> GetPose();
  Eigen::Matrix<float, 7, 1> FK(Eigen::Matrix<float, 6, 1> q);
  bool IK(Eigen::Matrix<float, 7, 1> pose, Eigen::Matrix<float, 6, 1>& q);
  void SafetyCheck();
  Eigen::Matrix<float, 6, 6> GetJacobian(const Eigen::Matrix<float, 6, 1>& q) const;
  Eigen::Matrix4f FK_T0E(const Eigen::Matrix<float,6,1>& q);
};

#endif  // __ARM_CONTROL_H__