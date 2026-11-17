#include "teleoperation.h"
#include "arm_model_config.h"

#include <filesystem>

namespace Trajectory {

namespace {

float ClampTriggerValue(double trigger) {
  return std::clamp(static_cast<float>(trigger), TELEOP_TRIGGER_MIN, TELEOP_TRIGGER_MAX);
}

float ClampSignedValue(float value, float abs_limit) {
  return std::clamp(value, -abs_limit, abs_limit);
}

// float MapTriggerToGripperJoint(double trigger) {
//   const float clamped_trigger = ClampTriggerValue(trigger);
//   return TELEOP_GRIPPER_JOINT_MIN +
//          (TELEOP_GRIPPER_JOINT_MAX - TELEOP_GRIPPER_JOINT_MIN) * clamped_trigger;
// }
float MapTriggerToGripperJoint(double trigger) {
  const float clamped_trigger = ClampTriggerValue(trigger);
  return TELEOP_GRIPPER_JOINT_MAX - 
         (TELEOP_GRIPPER_JOINT_MAX - TELEOP_GRIPPER_JOINT_MIN) * clamped_trigger;
}

}  // namespace

Teleoperation::Teleoperation() {
  std::filesystem::path urdf_path = arm_model_config::ResolveUrdfPath();
  
  R_align_ <<  0,  0,  -1,
              -1,  0,   0,
               0,  1,   0;

  R_offset_ << -1,   0,   0,
                0,   0,  -1,
                0,  -1,   0;
  
  ee_name_ = "ee";
  
  if (!std::filesystem::exists(urdf_path)) {
    std::cerr << arm_model_config::ModelName() << " URDF file not exist! " << std::endl;
    std::cout << "File path: " << urdf_path.string() << std::endl;
    std::exit(0);
  } else {
    std::cout << arm_model_config::ModelName() << " URDF file path: " << urdf_path.string() << std::endl;
  }

  try {
    ik_solver_ = std::make_shared<ArmIK>(urdf_path.string(), ee_name_);
    std::cout << "IK solver initialized successfully." << std::endl;
  } catch (const std::exception &e) {
    std::cerr << "Error initializing IK solver: " << e.what() << std::endl;
    return;
  }
  filter_           = std::make_shared<WeightedMovingFilter>(std::vector<double>{0.1, 0.2, 0.3, 0.4}, 6);
  smoother_         = std::make_shared<Smoother>(0.001, 80, 6);  // omega: 30→80, 延迟从~160ms降至~50ms

  dof_ = 6;
  
  current_q_ = VecXd::Zero(dof_);
  current_v_ = VecXd::Zero(dof_);
  current_t_ = VecXd::Zero(dof_);
  extractActiveJointNames();

  // test: initial pose 
  // current_q_(4) = -M_PI / 2;
  // current_q_(11) = M_PI / 2;

  updateFK(current_q_);
  target_pose_ = computeEE(ee_name_);

  // CR1_UPPER
  locked_joint_names_ = { };

  right_grip_engaged_       = false;
  right_primarybtn_last_    = false;
  right_secondarybtn_last_  = false;
  tele_gripper_target_      = TELEOP_GRIPPER_JOINT_MIN;
  navcmd_pub_               = new ChannelNavCmd("/NAV_CMD", 0);
  
  joint_tau_ = VecXf::Zero(dof_);
  joint_vel_ = VecXf::Zero(dof_);
}

Teleoperation::~Teleoperation() {
  delete navcmd_pub_;
  navcmd_pub_ = nullptr;
}

bool Teleoperation::IsRightPrimaryButtonPressed() {
  bool current_state = VrData::right_primarybtn_.load();
  bool is_pressed = (current_state && !right_primarybtn_last_);
  right_primarybtn_last_ = current_state;
  return is_pressed;
}
bool Teleoperation::IsRightSecondaryButtonPressed() {
  bool current_state = VrData::right_secondarybtn_.load();
  bool is_pressed = (current_state && !right_secondarybtn_last_);
  right_secondarybtn_last_ = current_state;
  return is_pressed;
}

VecXd Teleoperation::GetTeleJointPositions() { return current_q_; }

VecXd Teleoperation::GetTeleJointVelocities() { return current_v_; }

VecXd Teleoperation::GetTeleJointTorque() { return current_t_; }

float Teleoperation::GetTeleGripperTarget() const { return tele_gripper_target_; }

Eigen::Matrix4d Teleoperation::computeEE(const std::string& end_effector_name) {
  // TODO: 从ik_solver中获取
  pinocchio::FrameIndex frame_id = ik_solver_->reduced_model_.getFrameId(end_effector_name);
  if (frame_id) {
    return ik_solver_->reduced_data_.oMf[frame_id].toHomogeneousMatrix();
  } else {
    throw std::runtime_error("End effector frame not found: " + end_effector_name);
  }
}

void Teleoperation::UpdateCurrent(VecXf joint_pos) {
  current_q_ = joint_pos.cast<double>();
  updateFK(joint_pos.cast<double>());
  target_pose_ = computeEE(ee_name_);

  // 重置 filter 和 smoother，避免旧内部状态导致 grip 激活后第一帧位置跳变
  std::vector<double> q_vec(current_q_.data(), current_q_.data() + current_q_.size());
  filter_->reset(q_vec);
  smoother_->reset(current_q_);
}

void Teleoperation::Run(VecXf joint_pos, VecXf joint_vel) {
  if (!ik_solver_) return;
  joint_vel_ = joint_vel;
  const VecXd q_actual = joint_pos.cast<double>();
  updateFK(q_actual);
  updatePose();
  PublishDogVelocityCommand();

  // 用实际关节位置作为 IK 初始解，避免 smoother 滞后导致位置无法跟随
  Eigen::VectorXd new_q = ik_solver_->computIK(target_pose_, q_actual);

  filter_->addData(std::vector<double>(new_q.data(), new_q.data() + new_q.size()));
  std::vector<double> filtered_data = filter_->filteredData();
  VecXd q_raw = Eigen::Map<Eigen::VectorXd, Eigen::Unaligned>(filtered_data.data(), filtered_data.size());
  smoother_->update(q_raw, current_q_, current_v_);

  if(IsRightPrimaryButtonPressed()) { }
  if(IsRightSecondaryButtonPressed()) { }
}

void Teleoperation::PublishDogVelocityCommand() {
  if (navcmd_pub_ == nullptr || navcmd_pub_->data_ == nullptr) {
    static bool warned_once = false;
    if (!warned_once) {
      std::cout << "[NAV_CMD] publish skipped: publisher not ready." << std::endl;
      warned_once = true;
    }
    return;
  }

  auto& navcmd_msg = *navcmd_pub_->data_;
  const float x_vel = ClampSignedValue(static_cast<float>(VrData::left_axis_[1]) * TELEOP_MAX_XY_VEL,
                                       TELEOP_MAX_XY_VEL);
  const float y_vel = ClampSignedValue(-static_cast<float>(VrData::left_axis_[0]) * TELEOP_MAX_XY_VEL,
                                       TELEOP_MAX_XY_VEL);
  const float yaw_vel = ClampSignedValue(-static_cast<float>(VrData::right_axis_[0]) * TELEOP_MAX_YAW_VEL,
                                         TELEOP_MAX_YAW_VEL);

  navcmd_msg.data().x_vel(x_vel);
  navcmd_msg.data().y_vel(y_vel);
  navcmd_msg.data().yaw_vel(yaw_vel);

  static int print_count = 0;
  if ((++print_count % 500) == 0) {
    std::cout << "[NAV_CMD] publish x_vel=" << x_vel
              << " y_vel=" << y_vel
              << " yaw_vel=" << yaw_vel << "\n";
  }

  navcmd_pub_->Write();
}

// void Teleoperation::SignalHandler(int signum) {
//   std::cout << "Interrupt signal (" << signum << ") received." << std::endl;
//   running_ = false;
//   // std::this_thread::sleep_for(std::chrono::milliseconds(100));
//   std::exit(signum);
// }

void Teleoperation::updateFK(const Eigen::VectorXd& q) {
  ik_solver_->updateFK(q);
}

void Teleoperation::updatePose() {
  cnt++;
  rightPoseUpdate();
}

void Teleoperation::rightPoseUpdate() {
  bool is_passed = false;
  Vec3d vr_current_pos = Vec3d::Zero();
  Mat3d vr_current_rot = Mat3d::Identity();
  const double right_trigger = VrData::right_trigger_.load();
  tele_gripper_target_ = MapTriggerToGripperJoint(right_trigger);

  is_passed = (VrData::right_grip_.load() > TELEOP_TRIGGER_THRESHOLD);
  vr_current_pos = VrData::vr_pos_R_.block<3, 1>(0, 3);
  vr_current_rot = VrData::vr_pos_R_.block<3, 3>(0, 0);

  // std::cout << "VR pos: " << vr_current_pos.transpose() << "\n";

  if (is_passed) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!right_grip_engaged_) {
      // FK 已在 Run() 开头用实际 joint_pos 算好，直接用，不要用 smoother 的 current_q_ 覆盖
      Mat4d current_pose = computeEE(ee_name_);
      initial_ee_pos_ = current_pose.block<3,1>(0,3);
      initial_ee_rot_ = current_pose.block<3,3>(0,0);
      initial_vr_pos_ = vr_current_pos;
      initial_vr_rot_ = vr_current_rot;
      vr_prev_accepted_pos_ = vr_current_pos;
      // 重置 filter/smoother，清除历史残留，避免 grip 重按时前几帧被旧数据拉偏
      std::vector<double> q_vec(current_q_.data(), current_q_.data() + current_q_.size());
      filter_->reset(q_vec);
      smoother_->reset(current_q_);
      right_grip_engaged_ = true;
    }
    // 位置映射：先检测帧间跳变，再计算相对锚点的总位移
    const double step_norm = (vr_current_pos - vr_prev_accepted_pos_).norm();
    if (step_norm > TRANS_MAX_STEP) {
      // 帧间位移超阈值，视为网络跳变，丢弃本帧，vr_prev_accepted_pos_ 不更新
    } else {
      vr_prev_accepted_pos_ = vr_current_pos;
      Vec3d delta_pos_vr = vr_current_pos - initial_vr_pos_;
      Vec3d delta_pos_robot = R_align_ * delta_pos_vr;
      target_pose_.block<3,1>(0,3) = initial_ee_pos_ + delta_pos_robot;
    }

    // 旋转映射
    Mat3d delta_rot_vr = initial_vr_rot_.transpose() * vr_current_rot;
    Mat3d delta_rot_robot = R_align_ * delta_rot_vr * R_align_.transpose();
    // 左乘应用
    target_pose_.block<3, 3>(0, 0) = delta_rot_robot * initial_ee_rot_;
  } else {
    right_grip_engaged_ = false;
  }
}

// TODO: 从ik_solver中获取
void Teleoperation::extractActiveJointNames() {
  const auto& model = ik_solver_->reduced_model_;
  for (pinocchio::JointIndex i = 1; i < model.joints.size(); ++i) {
    if(model.joints[i].nv() > 0) {
      active_joint_names_.push_back(model.names[i]);
    }
  }
}

HandController::HandController() {

}

HandController::~HandController() {

}

};
