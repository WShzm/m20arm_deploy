#include "arm_kinematics.h"
#include "arm_analytical_ik.h"
#include "basic.h"

int main(int argc, char const* argv[]) {
  std::shared_ptr<ArmAnalyticalIK> ik_ptr = nullptr;
  ik_ptr = std::make_shared<ArmAnalyticalIK>();
  std::shared_ptr<ArmKinematics> kin_ptr = nullptr;
  kin_ptr = std::make_shared<ArmKinematics>();

  Eigen::Matrix<float, 6, 1> q = Eigen::Matrix<float, 6, 1>::Zero();
  // q << 0.00000, 1.38728, 0.00000, 0.00000, -1.30000, 0.00000;
  Eigen::Matrix<float, 7, 1> pose;
  // pose << 0.301581, 0., 0.171992, 0., 0., 0., 1.;
  pose << 0.401581, 0., 0.171992, 0., 0., 0., 1.;
  Eigen::Matrix4f T = Pose2TF(pose);
  std::cout << "Goal T: \n" << T << std::endl;
  bool flag = ik_ptr->Solve(T, q);
  // std::cout << "Goal Pose:\n" << pose.transpose() << std::endl;
  std::cout << "Solve Joint Pos:\n" << q.transpose() << std::endl;
  pose = kin_ptr->ForwardKinematics(q);
  std::cout << "Goal T Check: \n" << Pose2TF(pose) << std::endl;
  return 0;
}