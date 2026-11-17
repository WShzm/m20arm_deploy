#include "gripper_path.h"

GripperPath::GripperPath() {
  cmd_ = GripperCommand::Close;
  path_type_ = PathType::GRIP;
  t_path_ = 2.0;
  gripper_max_pos_ = 0.07;  // Meter
  gripper_max_vel_ = 0.5;   // 具体数值待确定, Meter per second: m/s
  gripper_max_tor_ = 30.;   // Newton meter: N*m
  gripper_pos_start_ = 0.;
  gripper_pos_final_ = 0.;
  gripper_pos_plan_ = 0.;
  gripper_vel_plan_ = 0.;
  gripper_tor_plan_ = 0.;
  gripper_plan_.setZero();
}

GripperPath::~GripperPath() {}

bool GripperPath::Set(GripperCommand cmd) {
  if (cmd_ != cmd) {
    cmd_ = cmd;
    if (cmd_ == GripperCommand::Open) {
      gripper_pos_start_ = 0.0;
      gripper_pos_final_ = gripper_max_pos_;
      gripper_tor_plan_ = 0.0;
    } else {
      gripper_pos_start_ = gripper_max_pos_;
      gripper_pos_final_ = 0.0;
      gripper_tor_plan_ = gripper_max_tor_;
    }
    return true;
  }
  return false;
}

bool GripperPath::Run(float t) {
  if (t > t_path_) {
    return true;
  }
  gripper_pos_plan_ = CubicSplinePosition(gripper_pos_start_, 0.0, gripper_pos_final_, 0.0, t, t_path_);
  gripper_vel_plan_ = CubicSplineVelocity(gripper_pos_start_, 0.0, gripper_pos_final_, 0.0, t, t_path_);
  gripper_plan_ << gripper_pos_plan_, gripper_vel_plan_, gripper_tor_plan_;
  return false;
}

void GripperPath::Reset() {
  cmd_ = GripperCommand::Close;
  gripper_pos_start_ = 0.;
  gripper_pos_final_ = 0.;
  gripper_pos_plan_ = 0.;
  gripper_vel_plan_ = 0.;
  gripper_tor_plan_ = 0.;
  gripper_plan_.setZero();
}

Eigen::Matrix<float, 1, 3> GripperPath::Get() { return gripper_plan_; }

float GripperPath::GetPathTime() { return t_path_; }