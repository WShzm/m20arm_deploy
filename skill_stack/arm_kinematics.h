#ifndef CM1SKILL_ARM_KINEMATICS_H
#define CM1SKILL_ARM_KINEMATICS_H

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
#include "manipulation_types.h"
#include "arm_analytical_ik.h"
#include "geometry_utils.hpp"
#include <mutex>

namespace cm1_skill {


// Shared model: cache reads/writes are synchronized; FK/IK/Jacobian use
// immutable model parameters and caller-local calculation data.
class ArmKinematics {
 public:
  enum class Model { WithGripper, BareArm };
  explicit ArmKinematics(ArmType arm_type, const std::string& model_directory = "", Model model = Model::WithGripper);
  ~ArmKinematics();
  Eigen::VectorXf GetJointLowerLimits() const { return model_.lowerPositionLimit; }
  Eigen::VectorXf GetJointUpperLimits() const { return model_.upperPositionLimit; }
  void Update(Eigen::Matrix<float, -1, 1> q, Eigen::Matrix<float, -1, 1> dq);
  void Reset();
  // Update the cache and return gravity under the same lock.
  Eigen::VectorXf ComputeGravity(const Eigen::VectorXf& q, const Eigen::VectorXf& dq);
  Eigen::Matrix<float, 7, 1> ForwardKinematics(Eigen::Matrix<float, -1, 1> q) const;
  // base_link <- J6_Link, at the link origin before the TCP offset.
  Eigen::Matrix4d J6Transform(const Eigen::VectorXf& q) const;
  // pose: [x,y,z,qw,qx,qy,qz] in the URDF base frame, metres/radians.
  // All joint inputs/outputs contain exactly J1-J6. q is the seed and output;
  // failure leaves it unchanged. The seven pose values are position + quaternion.
  bool InverseKinematics(Eigen::Matrix<float, 7, 1> pose, Eigen::Ref<Eigen::VectorXf> q) const;
  std::vector<ArmAnalyticalIK::JointVector> InverseKinematicsSolutions(
      const Eigen::Matrix<float, 7, 1>& pose, const Eigen::Ref<const Eigen::VectorXf>& q_ref) const;
  // Cartesian rows: pose, world-aligned TCP twist, world-aligned TCP acceleration.
  // Joint rows: position, velocity, acceleration; exactly six columns.
  bool InverseKinematicsDifferential(Eigen::Matrix<float, 3, 7> cartesian, Eigen::Matrix<float, 3, 6>& joint) const;
  Eigen::Matrix<float, -1, -1> ComputeJacobian(Eigen::Matrix<float, -1, 1> q) const;
  std::string GetArmName() const;
  Eigen::Matrix<float, 7, 1> GetTCPPose() const;
  Eigen::Matrix<float, 6, 1> GetTCPVel() const;
  int GetJointsNum() const;
  Eigen::Matrix<float, -1, 1> GetJointsPos() const;
  Eigen::Matrix<float, -1, 1> GetJointsPosInit() const;
  Eigen::Matrix<float, -1, 1> GetJointsVel() const;
  Eigen::Matrix<float, -1, 1> GetJointsGravity() const;
  Eigen::Matrix<float, -1, -1> GetJacobian() const;
  Eigen::Matrix<float, -1, -1> GetJacobianDerivative() const;

 private:
  // Caller holds mutex_ (or is the constructor).
  void UpdateUnlocked(const Eigen::VectorXf& q, const Eigen::VectorXf& dq);
  void ComputeKinematics();
  void ComputeDynamics();
  Eigen::VectorXf ArmJoints(const Eigen::VectorXf& q) const;
  Eigen::Matrix4f FrameTransform(const Eigen::VectorXf& q, pinocchio::FrameIndex frame) const;

 private:
  mutable std::mutex mutex_;
  int dof_num_;
  float rou_;
  std::string arm_name_;
  Eigen::Matrix<float, -1, 1> q_, dq_, q_init_;
  Eigen::Matrix<float, 6, 1> tcp_vel_, tcp_acc_;  // Task
  Eigen::Matrix<float, -1, -1> J_, dJ_, M_, C_, M_inv_;
  Eigen::Matrix<float, -1, 1> B_, G_;
  Eigen::Matrix<float, 7, 1> tcp_pose_, tcp_pose_init_;
  pinocchio::ModelTpl<float> model_;
  std::shared_ptr<const ArmAnalyticalIK> analytical_ik_;
  pinocchio::DataTpl<float> data_;
  pinocchio::FrameIndex j6_frame_id_, tcp_frame_id_;
};


}  // namespace cm1_skill
#endif  // CM1SKILL_ARM_KINEMATICS_H
