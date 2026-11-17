#ifndef __MANIPULATION_H__
#define __MANIPULATION_H__

#include "basic.h"
#include "arm_control.h"
#include "hand_control.h"
#include "motion_trajectory.h"
#include "drdds/core/drdds_core.h"

class Manipulation {
 private:
  bool IsDone_, IsGripped_, IsSet_;
  ArmStatus status_;
  PathType path_type_;
  int pick_or_place_;  // Pick:0, Place:1
  int dof_num_, result_;
  float t_, control_peroid_;
  Eigen::Matrix<float, 6, 3> joint_plan_;
  Eigen::Matrix<float, 1, 3> grip_plan_;
  Eigen::Matrix<float, 7, 3> arm_plan_;  // joint + gripper
  Eigen::Matrix<float, 6, 1> joint_pos_goal_, q_init_;
  Eigen::Matrix<float, 7, 1> pose_goal_, task_pose_goal_, pose_object_, pose_tool_cam_, pose_init_, pose_cam_object_;  // x, y, z, qx, qy, qz, qw
  Eigen::Matrix<float, 3, 7> task_plan_;  // task_pose; task_vel; task_acc
  std::shared_ptr<ArmControl> arm_ptr_;
  std::shared_ptr<HandControl> hand_ptr_;
  std::shared_ptr<MotionTrajectory> motion_ptr_;
  std::list<MoveCommand> cmd_list_;
  ChannelDetection3DArray *detection_array_sub_;  // Detection 3d array subscribe

 public:
  Manipulation();
  ~Manipulation();
  void Set();
  bool Pick();
  void Place();
  bool Check();
  bool SetCMD(MoveCommand cmd);
  void Run(float t, Eigen::VectorXf q, Eigen::VectorXf dq);
  void Servo(bool gripper_cmd, Eigen::VectorXf twist_cmd, float t, Eigen::VectorXf q, Eigen::VectorXf dq);
  void Reset();
  Eigen::Matrix<float, 7, 3> Get();
  Eigen::Matrix<float, 7, 1> GetPose();
  int GetResult();
  void Handler(const vision_msgs::msg::Detection3DArray *msg);
  void PrintCMD();
};

#endif /* __MANIPULATION_H__ */