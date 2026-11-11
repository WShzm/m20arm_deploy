#include "arm_control.h"

#include <utility>

namespace cm1_skill {


ArmControl::ArmControl(ArmType arm_type, std::shared_ptr<ArmKinematics> kine_ptr)
    : kine_ptr(std::move(kine_ptr)),
      logger_("Manipulation") {
  if (arm_type != ArmType::CM1ARM) throw std::invalid_argument("ArmControl supports the CM1 single arm only");
  if (!this->kine_ptr) throw std::invalid_argument("ArmControl requires a shared kinematics model");
  module_name_ = "ArmControl";
  status_ = Status::Idle;
  joint_plan_.setZero();
  joint_plan_.row(0).head(6) = this->kine_ptr->GetJointsPosInit().transpose();
  joint_tor_ffd_.setZero();
  joint_tor_gra_.setZero();
}

ArmControl::~ArmControl() {}

void ArmControl::Update(Eigen::Matrix<float, 6, 1> q, Eigen::Matrix<float, 6, 1> dq) {
  joint_tor_gra_ = kine_ptr->ComputeGravity(q, dq);
}

bool ArmControl::Run(MotionData motion_plan, PathType path_type) {
  if (motion_plan.rows() != 3) {
    status_ = Status::Error;
    return false;
  }
  const bool cartesian = path_type == LINE || path_type == CIRC || path_type == ROTA;
  if (cartesian) {
    if (motion_plan.cols() != 7 || !IsValidPose(motion_plan.row(0).transpose()) ||
        !motion_plan.block<2, 6>(1, 0).allFinite()) {
      status_ = Status::Error;
      return false;
    }
    // Cartesian Space Plan
    Eigen::Matrix<float, 3, 6> solved = joint_plan_;
    if (!kine_ptr->InverseKinematicsDifferential(motion_plan, solved)) {
      status_ = Status::Error;
      std::cerr << "CM1ARM Arm IK Fail!" << std::endl;
      std::cerr << "Cartesian Pose to Solve:\n" << Pose2TF(motion_plan.row(0).transpose()) << std::endl;
      return false;
    }
    joint_plan_ = solved;
  } else if (path_type == JOIN && motion_plan.cols() == 6 && motion_plan.allFinite()) {
    // Joint Space Plan
    joint_plan_ = motion_plan;
  } else {
    status_ = Status::Error;
    return false;
  }
  status_ = Status::Work;
  return true;
}

Eigen::Matrix<float, 3, 6> ArmControl::Get() {
  Eigen::Matrix<float, 3, 6> joint_cmd = Eigen::Matrix<float, 3, 6>::Zero();
  joint_cmd.row(0) = joint_plan_.row(0);
  joint_cmd.row(1) = joint_plan_.row(1);
  joint_cmd.row(2) = (joint_tor_gra_ + joint_tor_ffd_).transpose();
  return joint_cmd;
}

void ArmControl::Reset() {
  status_ = Status::Idle;
  joint_plan_.setZero();
  joint_plan_.row(0).head(6) = kine_ptr->GetJointsPosInit().transpose();
  joint_tor_ffd_.setZero();
  joint_tor_gra_.setZero();
}

Status ArmControl::GetStatus() { return status_; }

Eigen::Matrix<float, 7, 1> ArmControl::GetPose() { return kine_ptr->ForwardKinematics(joint_plan_.row(0).transpose()); }

Eigen::Matrix<float, 7, 1> ArmControl::FK(Eigen::Matrix<float, 6, 1> q) { return kine_ptr->ForwardKinematics(q); }

bool ArmControl::IK(Eigen::Matrix<float, 7, 1> pose, Eigen::Ref<Eigen::Matrix<float, 6, 1>> q) {
  if (kine_ptr->InverseKinematics(pose, q)) {
    return true;
  }
  logger_.error(module_name_ + " | IK Solve No Result!");
  return false;
}

}  // namespace cm1_skill
