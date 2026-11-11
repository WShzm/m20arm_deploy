#include "manipulation.h"

#include <utility>

namespace cm1_skill {


Manipulation::Manipulation(ArmType arm_type, std::shared_ptr<ArmKinematics> kine_ptr, int hand_dof)
    : logger_("Manipulation") {
  module_name_ = "Manipulation";
  if (!kine_ptr) throw std::invalid_argument("Manipulation requires a shared kinematics model");
  if (hand_dof < 0) throw std::invalid_argument("Hand DOF must be nonnegative");
  hand_dof_num_ = hand_dof;
  arm_ptr_ = std::make_shared<ArmControl>(arm_type, std::move(kine_ptr));
  if (hand_dof_num_ > 0) hand_ptr_ = std::make_shared<HandControl>(HandType::GRIPPER);

  IsInit_ = false;
  status_ = Status::Idle;
  t_ = 0.0;
  arm_dof_num_ = 6;
  dof_num_ = arm_dof_num_ + hand_dof_num_;

  arm_pos_init_ = arm_ptr_->Get().row(0).transpose();
  arm_pos_goal_ = arm_pos_init_;
  arm_pose_init_ = arm_ptr_->GetPose();
  arm_pose_goal_ = arm_pose_init_;

  joint_plan_ = Eigen::Matrix<float, 3, -1>::Zero(3, dof_num_);
  joint_plan_.leftCols(arm_dof_num_) = arm_ptr_->Get();
  if (hand_dof_num_ > 0) joint_plan_.rightCols(hand_dof_num_) = hand_ptr_->Get();
  joint_pos_init_ = joint_plan_.row(0).transpose();

  motion_ptr_ = std::make_shared<MotionPlan>();
}

Manipulation::~Manipulation() {}

void Manipulation::Initialize(double t, const Eigen::VectorXf& q, const Eigen::VectorXf& dq,
                              const Eigen::VectorXf& position_target) {
  if (!std::isfinite(t) || q.size() != dof_num_ || dq.size() != dof_num_ || !q.allFinite() || !dq.allFinite())
    throw std::invalid_argument("CM1 task initialization expects finite feedback matching the configured DOF");
  if (position_target.size() != 0 && (position_target.size() != dof_num_ || !position_target.allFinite()))
    throw std::invalid_argument("CM1 task initialization expects a finite target matching the configured DOF");
  Reset();
  arm_ptr_->Update(q.head<6>(), dq.head<6>());
  if (hand_dof_num_ > 0) hand_ptr_->Update(q.tail(hand_dof_num_), dq.tail(hand_dof_num_));
  InitializeHold(t, position_target.size() == 0 ? q : position_target);
}

bool Manipulation::Set(MoveCommand cmd) {
  if (cmd.path_type == PathType::GRIP && hand_dof_num_ == 0) return false;
  if (cmd.path_type == PathType::GRIP &&
      (!std::isfinite(cmd.hand_pos_cmd) || cmd.hand_pos_cmd < -1.1868f || cmd.hand_pos_cmd > 0.f)) return false;
  if (cmd.path_type == PathType::JOIN) {
    cmd.cart_pose_cmd = arm_ptr_->FK(cmd.joint_pos_cmd.head<6>());
  }
  if (cmd.path_type == PathType::CIRC && !MotionPlan::PrepareCircleTarget(motion_ptr_->GetGoalPose(), cmd)) return false;
  if (cmd.path_type == PathType::LINE || cmd.path_type == PathType::CIRC) {
    cmd.joint_pos_cmd.head<6>() = arm_ptr_->Get().row(0).transpose();
    if (cmd.path_type == PathType::CIRC) cmd.joint_pos_cmd.head<6>() = motion_ptr_->GetGoalJoints();
    if (!arm_ptr_->IK(cmd.cart_pose_cmd, cmd.joint_pos_cmd.head<6>())) {
      std::cerr << "Cartesian command rejected: target IK has no solution" << std::endl;
      return false;
    }
  }
  return motion_ptr_->Set(cmd);
}

bool Manipulation::SetPose(const Eigen::Matrix<float, 7, 1>& pose) {
  if (!pose.allFinite()) return false;
  Eigen::Quaternionf quaternion(pose(3), pose(4), pose(5), pose(6));
  if (!std::isfinite(quaternion.norm()) || quaternion.norm() < 1e-8f) return false;
  quaternion.normalize();

  MoveCommand command;
  command.path_type = PathType::JOIN;
  command.cart_pose_cmd = pose;
  SetPoseQuaternion(command.cart_pose_cmd, quaternion);
  command.joint_pos_cmd.head<6>() = arm_ptr_->Get().row(0).transpose();
  command.hand_pos_cmd = hand_dof_num_ > 0 ? joint_plan_(0, arm_dof_num_) : 0.f;
  if (!arm_ptr_->IK(command.cart_pose_cmd, command.joint_pos_cmd.head<6>())) {
    std::cerr << "Cartesian target IK failed: " << command.cart_pose_cmd.transpose() << std::endl;
    return false;
  }
  std::cout << "Cartesian target IK succeeded: " << command.joint_pos_cmd.head<6>().transpose() << std::endl;
  return Set(command);
}

void Manipulation::Run(double t, Eigen::Matrix<float, -1, 1> q, Eigen::Matrix<float, -1, 1> dq) {
  if (q.size() != dof_num_ || dq.size() != dof_num_ || !q.allFinite() || !dq.allFinite())
    throw std::invalid_argument("CM1 Manipulation expects finite feedback matching the configured DOF");
  t_ = t;
  arm_ptr_->Update(q.head(arm_dof_num_), dq.head(arm_dof_num_));
  if (hand_dof_num_ > 0) hand_ptr_->Update(q.segment(arm_dof_num_, hand_dof_num_), dq.segment(arm_dof_num_, hand_dof_num_));

  if (!IsInit_) InitializeHold(t, q);

  motion_ptr_->Run(t);
  status_ = motion_ptr_->GetStatus();
  if (status_ == Status::Error) return;
  if (motion_ptr_->Get().cols() != 0) {
    auto motion_plan = motion_ptr_->Get();
    if (motion_ptr_->GetPathType() == PathType::GRIP) {
      if (!hand_ptr_->Run(motion_plan)) {
        status_ = Status::Error;
        return;
      }
    } else {
      // ROTA is precomputed as a joint trajectory by RotationJointTrajectory.
      const auto path_type = motion_ptr_->GetPathType();
      const auto control_path_type = path_type == ROTA ? JOIN : path_type;
      if (!arm_ptr_->Run(motion_plan, control_path_type)) {
        status_ = Status::Error;
        return;
      }
    }
  }
  joint_plan_.leftCols(arm_dof_num_) = arm_ptr_->Get();
  if (hand_dof_num_ > 0) joint_plan_.rightCols(hand_dof_num_) = hand_ptr_->Get();
}

void Manipulation::Reset() {
  arm_ptr_->Reset();
  if (hand_dof_num_ > 0) hand_ptr_->Reset();

  IsInit_ = false;
  status_ = Status::Idle;
  t_ = 0.;
  arm_pos_goal_ = arm_pos_init_;
  arm_pose_goal_ = arm_pose_init_;
  joint_plan_ = Eigen::Matrix<float, 3, -1>::Zero(3, dof_num_);
  joint_plan_.row(0) = joint_pos_init_;

  MoveCommand cmd;
  cmd.joint_pos_cmd.head<6>() = arm_pos_goal_;
  cmd.cart_pose_cmd = arm_pose_goal_;
  motion_ptr_->Reset(cmd);
}

Status Manipulation::GetStatus() { return status_; }

bool Manipulation::GetInit() { return IsInit_; }

int Manipulation::GetDoF() { return dof_num_; }

int Manipulation::GetArmDoF() { return arm_dof_num_; }

int Manipulation::GetHandDoF() { return hand_dof_num_; }

Eigen::Matrix<float, 3, -1> Manipulation::Get() { return joint_plan_; }

Eigen::Matrix<float, 7, 1> Manipulation::GetPose() { return arm_pose_goal_; }

void Manipulation::InitializeHold(double t, const Eigen::VectorXf& position_target) {
  Eigen::Matrix<float, 3, 6> arm_hold = Eigen::Matrix<float, 3, 6>::Zero();
  arm_hold.row(0) = position_target.head<6>().transpose();
  arm_ptr_->Run(arm_hold, JOIN);

  if (hand_dof_num_ > 0) {
    MotionData hand_hold = MotionData::Zero(3, 1);
    hand_hold(0, 0) = position_target(6);
    hand_ptr_->Run(hand_hold);
  }

  MoveCommand initial;
  initial.joint_pos_cmd.head<6>() = position_target.head<6>();
  initial.cart_pose_cmd = arm_ptr_->FK(initial.joint_pos_cmd.head<6>());
  initial.hand_pos_cmd = hand_dof_num_ > 0 ? hand_ptr_->Get()(0, 0) : 0.f;
  motion_ptr_->Reset(initial);

  arm_pos_init_ = initial.joint_pos_cmd.head<6>();
  arm_pos_goal_ = arm_pos_init_;
  arm_pose_init_ = initial.cart_pose_cmd;
  arm_pose_goal_ = arm_pose_init_;
  joint_pos_init_ = position_target;
  joint_plan_.leftCols<6>() = arm_ptr_->Get();
  if (hand_dof_num_ > 0) joint_plan_.rightCols(hand_dof_num_) = hand_ptr_->Get();
  t_ = t;
  status_ = Status::Idle;
  IsInit_ = true;
}

}  // namespace cm1_skill
