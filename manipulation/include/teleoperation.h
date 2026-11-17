#ifndef _TELEOPERATION_H_
#define _TELEOPERATION_H_

#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>
#include <string>
#include <array>
#include <Eigen/Dense>
#include <atomic>
#include <mutex>
#include <json.hpp>

#include "basic.h"
#include "arm_ik_pin.h"
#include "PXREARobotSDK.h"
#include "common_types.h"
#include "filter.hpp"
#include "vr_data.h"
#include "drdds/core/common_type.h"

using namespace types;
using json = nlohmann::json;

namespace Trajectory {

constexpr double TELEOP_TRIGGER_THRESHOLD = 0.5;
constexpr double TRANS_THRESHOLD = 0.02;
constexpr double TRANS_MAX_STEP = 0.10;   // 帧间 VR 位移超过此值视为网络跳变，丢弃
constexpr float TELEOP_TRIGGER_MIN = 0.0f;
constexpr float TELEOP_TRIGGER_MAX = 1.0f;
constexpr float TELEOP_GRIPPER_JOINT_MIN = -1.1868f;
constexpr float TELEOP_GRIPPER_JOINT_MAX = 0.0f;
constexpr float TELEOP_MAX_XY_VEL = 1.0f;
constexpr float TELEOP_MAX_YAW_VEL = 1.0f;


void OnPXREAClientCallback(void* context, PXREAClientCallbackType type, int status, void* userData);

class HandController {
public:
  HandController();
  ~HandController();
public:

};

class Teleoperation {
public:
  
private:
  std::shared_ptr<ArmIK>                ik_solver_;
  std::shared_ptr<WeightedMovingFilter> filter_;
  std::shared_ptr<Smoother>             smoother_;

  VecXd current_q_;
  VecXd current_v_;
  VecXd current_t_;
  Mat4d target_pose_;

  int test_cnt = 0;

  int dof_;
    
  std::vector<std::string> active_joint_names_;
  std::vector<std::string> locked_joint_names_;

  std::string ee_name_;

  Vec3d initial_vr_pos_;
  Mat3d initial_vr_rot_;
  Vec3d initial_ee_pos_;
  Mat3d initial_ee_rot_;
  Vec3d vr_prev_accepted_pos_;  // 上一帧被接受的 VR 位置，用于帧间跳变检测

  // 上升沿检查
  bool right_grip_engaged_;
  bool right_primarybtn_last_;
  bool right_secondarybtn_last_;
  bool left_grip_engaged_;
  bool left_primarybtn_last_;
  bool left_secondarybtn_last_;

  std::mutex state_mutex_;

  bool is_tracker_mode_;
  bool is_force_y_mode_;
  bool is_right_arm_mode_;

  // hand data
  int dof_hand_;
  VecXf right_hand_angle_;
  VecXf right_hand_force_;
  VecXf right_hand_velocity_;

  VecXf left_hand_angle_;
  VecXf left_hand_force_;
  VecXf left_hand_velocity_;

  /* test force control */
  VecXf joint_tau_;
  VecXf joint_vel_;
  const double MAX_FORCE_DIST = 0.15;

  Eigen::Matrix3d R_offset_;

  int cnt = 0;
  float tele_gripper_target_;
  ChannelNavCmd* navcmd_pub_ = nullptr;
  
  /* right arm control, left arm follow */
  Mat4d relative_pose_L_in_R_;
  
  Eigen::Matrix3d R_align_;

private:
  void extractActiveJointNames();
  void rightPoseUpdate();
  void updatePose();
  void updateFK(const VecXd& q);
  Mat4d computeEE(const std::string& end_effector_name);
  void PublishDogVelocityCommand();

public:
  Teleoperation();
  ~Teleoperation();

  // void Run(VecXf joint_pos);
  void Run(VecXf joint_pos, VecXf joint_vel);
  VecXd GetTeleJointPositions();
  VecXd GetTeleJointVelocities();
  VecXd GetTeleJointTorque();
  float GetTeleGripperTarget() const;
  void UpdateCurrent(VecXf joint_pos);

  // 获取是否按下按键（第一次按下）
  bool IsRightPrimaryButtonPressed();
  bool IsRightSecondaryButtonPressed();

};

}  // namespace Trajectory

#endif  // _TELEOPERATION_H_
