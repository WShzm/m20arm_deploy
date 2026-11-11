#ifndef _CONTROL_PARAMETERS_H_
#define _CONTROL_PARAMETERS_H_

#include "common_types.h"
#include "custom_types.h"
#include "skill_types.h"
#include <filesystem>
#include <stdexcept>

namespace cm1_skill {


using namespace types;

class ControlParameters {
 private:
  void GenerateCM1Parameters();

 public:
  explicit ControlParameters(RobotName robot_name);

  ~ControlParameters() {}

  RobotName robot_name_;
  std::string robot_name_string_;
  std::string model_path_;
  Eigen::VectorXf joint_pos_home_;
  /**
   * @brief robot dof numbers
   */
  int dof_num_;
  int arm_dof_num_;
  int hand_dof_num_;

  /**
   * @brief robot joint names
   */
  std::vector<std::string> joint_name_;

  /**
   * @brief CM1 joint parameters
   */
  VecXf joint_pos_lower_, joint_pos_upper_;
  VecXf joint_vel_limit_, joint_tor_limit_;
  VecXf kp_, kd_;
  SkillParameters skill_parameters_;

};


}  // namespace cm1_skill
#endif  // _CONTROL_PARAMETERS_H_
