#ifndef CM1_ARM_ANALYTICAL_IK_H_
#define CM1_ARM_ANALYTICAL_IK_H_

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <vector>

namespace cm1_skill {


namespace cm1_tool {
// Fixed TCP translations in J6_Link axes, metres; TCP axes match J6_Link.
// The gripper TCP is the overlapping contact-face centroid at J7=0, rounded
// from the STL geometry and symmetrized about Y=0. It does not follow opening.
inline Eigen::Vector3d TcpOffset(bool with_gripper) {
  return with_gripper ? Eigen::Vector3d(.268552, 0., -.012)
                      : Eigen::Vector3d(.167, 0., 0.);
}
}  // namespace cm1_tool

// Closed-form IK for CM1 geometry, J1-J6 only.
// Input: base_link -> TCP, metres; output: URDF joint angles, radians.
// TCP is a fixed translation from J6_Link, with the same axes; see TcpOffset above.
// J7 is the gripper and is not an IK variable.
class ArmAnalyticalIK {
 public:
  using JointVector = Eigen::Matrix<double, 6, 1>;
  ArmAnalyticalIK();
  ArmAnalyticalIK(const JointVector& lower, const JointVector& upper,
                  const Eigen::Vector3d& tool_offset = cm1_tool::TcpOffset(true));

  // q is the reference and output. Failure leaves q unchanged.
  bool Solve(const Eigen::Matrix4d& target, JointVector& q) const;
  bool Solve(const Eigen::Matrix4f& target, Eigen::Matrix<float, 6, 1>& q) const;

  std::vector<JointVector> SolveAll(const Eigen::Matrix4d& target, const JointVector& q_ref) const;

 private:
  Eigen::Matrix4d Forward(const JointVector& q) const;
  std::vector<double> BaseAxisAngles(double q23, const Eigen::Matrix3d& rotation, double reference) const;
  JointVector lower_, upper_;
  Eigen::Vector3d tool_offset_ = cm1_tool::TcpOffset(true);
};


}  // namespace cm1_skill
#endif
