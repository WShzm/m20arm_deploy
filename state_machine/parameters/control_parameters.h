/**
 * @file control_parameters.h
 * @brief basic control parameters
 * @author mazunwang
 * @version 1.0
 * @date 2024-05-29
 *
 * @copyright Copyright (c) 2024  DeepRobotics
 *
 */
#ifndef CONTROL_PARAMETERS_HPP_
#define CONTROL_PARAMETERS_HPP_

#include "common_types.h"
#include "custom_types.h"

using namespace types;

class ControlParameters {
 private:
  void GenerateX30Parameters();
  void GenerateP50Parameters();
  void GenerateLite3Parameters();
  void GenerateM20Parameters();
  void GenerateK7Parameters();
  void GenerateM20ArmParameters();

 public:
  ControlParameters(RobotName robot_name) {
    if (robot_name == RobotName::X30)
      GenerateX30Parameters();
    else if (robot_name == RobotName::P50)
      GenerateP50Parameters();
    else if (robot_name == RobotName::Lite3)
      GenerateLite3Parameters();
    else if (robot_name == RobotName::M20)
      GenerateM20Parameters();
    else if (robot_name == RobotName::K7)
      GenerateK7Parameters();
    else if (robot_name == RobotName::M20Arm)
      GenerateM20ArmParameters();
    else {
      std::cerr << "Not Deafult Robot" << std::endl;
    }
  }
  ~ControlParameters() {}

  /**
   * @brief robot link length
   */
  float body_len_x_, body_len_y_;
  float hip_len_, thigh_len_, shank_len_;

  /**
   * @brief stand height configure
   */
  float pre_height_, stand_height_;

  /**
   * @brief one leg joint PD gain
   */
  Vec3f swing_leg_kp_, swing_leg_kd_;

  /**
   * @brief joint position limitation
   */
  Vec3f fl_joint_lower_, fl_joint_upper_;

  /**
   * @brief joint velocity limitation
   */
  VecXf joint_vel_limit_;

  /**
   * @brief joint torque limitation
   */
  VecXf torque_limit_;

  /**
   * @brief stand up duration
   */
  float stand_duration_ = 1.5;

  /**
   * @brief lie down duration
   */
  float liedown_duration_ = 2.0;

  /**
   * @brief wheel vel limit for wheel-legged robot
   */
  float wheel_vel_limit_ = 100;

  /**
   * @brief wheel link length to shank
   */
  float wheel_link_len_ = 0.040575;

  /**
   * @brief arm joint position limitation
   */
  VecXf arm_joint_lower_, arm_joint_upper_;

  /**
   * @brief arm joint kp
   */
  VecXf arm_kp;

  /**
   * @brief arm joint kd
   */
  VecXf arm_kd;

  /**
   * @brief arm link length
   */
  VecXf arm_link_len_;
  ;

  /**
   * @brief hand link length
   */
  float hand_link_len_;
  ;

  /**
   * @brief policy path
   */
  std::string common_policy_path_;
  Vec3f common_policy_p_gain_, common_policy_d_gain_;

  /**
   * @brief one leg joint PD gain
   */
  VecXf arm_kp_, arm_kd_;

  // std::string speed_policy_path_;
  // Vec3f speed_policy_p_gain_, speed_policy_d_gain_;

  // std::string tumbler_policy_path_;
  // Vec3f tumbler_policy_p_gain_, tumbler_policy_d_gain_;
};

#endif