#include "motion_trajectory.h"

MotionTrajectory::MotionTrajectory(MoveCommand cmd)
{
  t_run_ = 0.;
  t_start_ = 0.;
  t_end_ = 0.;
  path_type_ = PathType::IDLE;

  joint_pos_.setZero();
  joint_pos_goal_.setZero();
  task_pose_.setZero();
  task_pose_goal_.setZero();

  joint_plan_.setZero();
  task_plan_.setZero();
  gripper_plan_.setZero();

  joint_pos_ = cmd.joint_pos_goal;
  task_pose_ = cmd.task_pose_goal;
  joint_pos_goal_ = joint_pos_;
  task_pose_goal_ = task_pose_;

  joint_path_ptr_ = std::make_shared<JointPath>();
  task_path_ptr_ = std::make_shared<TaskPath>();
  grip_path_ptr_ = std::make_shared<GripperPath>();
}

MotionTrajectory::~MotionTrajectory() {}

bool MotionTrajectory::Set(MoveCommand cmd)
{
  PathType path_type = cmd.path_type;
  if (path_type == PathType::JOIN)
  {
    joint_pos_goal_ = cmd.joint_pos_goal;
    task_pose_goal_ = cmd.task_pose_goal;
    if (!joint_path_ptr_->Set(joint_pos_, joint_pos_goal_))
    {
      std::cerr << magic_enum::enum_name(path_type) << "CMD Set Failed!" << std::endl;
      return false;
    }
    path_type_ = path_type;
    t_start_ = t_end_;
    t_end_ += joint_path_ptr_->GetPathTime();
  }
  if (path_type == PathType::LINE)
  {
    joint_pos_goal_ = cmd.joint_pos_goal;
    task_pose_goal_ = cmd.task_pose_goal;
    Eigen::Matrix4f T_start = Pose2TF(task_pose_);
    Eigen::Matrix4f T_final = Pose2TF(task_pose_goal_);
    if (!task_path_ptr_->SetLine(T_start, T_final))
    {
      std::cerr << magic_enum::enum_name(path_type) << "CMD Set Failed!" << std::endl;
      return false;
    }
    path_type_ = path_type;
    t_start_ = t_end_;
    t_end_ += task_path_ptr_->GetPathTime();
  }
  if (path_type == PathType::CIRC)
  {
    joint_pos_goal_ = cmd.joint_pos_goal;
    task_pose_goal_ = cmd.task_pose_goal;
    Eigen::Matrix4f T_start = Pose2TF(task_pose_);
    Eigen::Matrix4f T_final = Pose2TF(task_pose_goal_);
    Eigen::Matrix4f T_core = Pose2TF(cmd.task_pose_core);
    if (!task_path_ptr_->SetCircle(T_start, T_core, T_final))
    {
      std::cerr << magic_enum::enum_name(path_type) << "CMD Set Failed!" << std::endl;
      return false;
    }
    path_type_ = path_type;
    t_start_ = t_end_;
    t_end_ += task_path_ptr_->GetPathTime();
  }
  if (path_type == PathType::GRIP)
  {
    if (!grip_path_ptr_->Set(cmd.gripper_cmd))
    {
      std::cerr << magic_enum::enum_name(path_type) << "CMD Set Failed!" << std::endl;
      return false;
    }
    path_type_ = path_type;
    t_start_ = t_end_;
    t_end_ += grip_path_ptr_->GetPathTime();
  }
  return true;
}

bool MotionTrajectory::Run(float t)
{
  t_run_ = t - t_start_;
  if (path_type_ == PathType::IDLE)
  {
  }
  if (path_type_ == PathType::JOIN)
  {
    if (!joint_path_ptr_->Run(t_run_))
    {
      joint_plan_ = joint_path_ptr_->Get();
      return false;
    }
    else
    {
      path_type_ = PathType::IDLE;
      joint_plan_.setZero();
      joint_plan_.col(0) = joint_pos_goal_;
      joint_pos_ = joint_pos_goal_;
      task_pose_ = task_pose_goal_;
    }
  }
  if (path_type_ == PathType::LINE || path_type_ == PathType::CIRC)
  {
    if (!task_path_ptr_->Run(t_run_))
    {
      task_plan_ = task_path_ptr_->Get();
      return false;
    }
    else
    {
      path_type_ = PathType::IDLE;
      task_plan_.setZero();
      task_plan_.row(0) = task_pose_goal_.transpose();
      joint_pos_ = joint_pos_goal_;
      task_pose_ = task_pose_goal_;
    }
  }
  if (path_type_ == PathType::GRIP)
  {
    if (!grip_path_ptr_->Run(t_run_))
    {
      gripper_plan_ = grip_path_ptr_->Get();
      return false;
    }
    else
    {
      path_type_ = PathType::IDLE;
      joint_pos_ = joint_pos_goal_;
      task_pose_ = task_pose_goal_;
    }
  }
  // for (int i = 0; i < poses_.size(); ++i) {
  //   path_pub_->data_->header().frame_id() = "path";
  // }
  // path_pub_->Write();
  return true;
}

void MotionTrajectory::Reset(MoveCommand cmd)
{
  t_run_ = 0.;
  t_start_ = 0.;
  t_end_ = 0.;
  path_type_ = PathType::JOIN;

  joint_pos_.setZero();
  joint_pos_goal_.setZero();
  task_pose_.setZero();
  task_pose_goal_.setZero();

  joint_plan_.setZero();
  task_plan_.setZero();
  gripper_plan_.setZero();

  joint_pos_ = cmd.joint_pos_goal;
  task_pose_ = cmd.task_pose_goal;
  joint_pos_goal_ = joint_pos_;
  task_pose_goal_ = task_pose_;

  joint_path_ptr_->Reset();
  task_path_ptr_->Reset();
  grip_path_ptr_->Reset();
}

float MotionTrajectory::GetTime() { return t_end_; }

PathType MotionTrajectory::GetPathType() { return path_type_; }

Eigen::Matrix<float, 6, 3> MotionTrajectory::GetJointPlan() { return joint_plan_; }

Eigen::Matrix<float, 3, 7> MotionTrajectory::GetTaskPlan() { return task_plan_; }

Eigen::Matrix<float, 1, 3> MotionTrajectory::GetGripperPlan() { return gripper_plan_; }
