// #include "policy_runner.hpp"
// #include "jueying_policy_runner.h"
#include "policy_runner_base.hpp"
#include "jueying_common_policy_runner.hpp"

// int main(){
//     const std::string p = "/home/mzw/ysc_code/rl/controller/config/policy/policy_waq_v4.77-5history------.pt";
//     JueyingPolicyRunner jypr("common", p, 45, 5);
//     // jypr.UpdateObservation = [&jypr](const RobotBasicState& rb){
//     //     jypr.current_observation_.setZero(jypr.obs_dim_);
//     // };
//     RobotBasicState rbs;
//     rbs.base_rpy << 0.1, 0.2, 0.3;
//     rbs.base_rot_mat.setIdentity();
//     rbs.joint_pos = VecXf::Random(12);
//     rbs.joint_vel = VecXf::Zero(12);
//     rbs.joint_tau = VecXf::Zero(12);
//     // VecXf action = jypr.GetPolicyOutput(rbs);
//     // std::cout << "action: " << action.transpose() << std::endl;
//     return 0;
// }