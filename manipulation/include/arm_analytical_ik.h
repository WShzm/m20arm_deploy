#ifndef __ARM_ANALYTICAL_IK_H__
#define __ARM_ANALYTICAL_IK_H__

#include "basic.h"

class ArmAnalyticalIK {
 private:
  float l1_, l2_, l3_, lb_, le_, min_distance_, max_distance_;
  Eigen::Matrix<float, 6, 1> q_result_, q_zero_, q_delta_, joints_pos_min_, joints_pos_max_;
  Eigen::Matrix<float, 7, 1> pose_zero_;
  Eigen::Matrix4f T6E_, T0E_, TB0_;

 public:
  ArmAnalyticalIK();
  ~ArmAnalyticalIK();
  bool Solve(Eigen::Matrix4f T0E, Eigen::Matrix<float, 6, 1> &q_in_out);
  bool SolveOld(Eigen::Matrix4f T0E, Eigen::Matrix<float, 6, 1> &q_in_out);
};

#endif  // __ARM_ANALYTICAL_IK_H__
