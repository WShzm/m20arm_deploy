#include "manipulation.h"

Manipulation::Manipulation() {
  arm_ptr_ = std::make_shared<ArmControl>();
  hand_ptr_ = std::make_shared<HandControl>();

  IsDone_ = true;
  IsGripped_ = false;
  IsSet_ = false;
  status_ = ArmStatus::Idle;
  path_type_ = PathType::IDLE;
  // pick_or_place_ = 0;
  dof_num_ = 6;
  result_ = 0;
  t_ = 0.;
  control_peroid_ = 0.001;
  joint_plan_ = arm_ptr_->Get();
  pose_goal_.setZero();
  pose_goal_ = arm_ptr_->GetPose();
  pose_object_.setZero();
  // pose_object_(6) = 1.;
  task_plan_.setZero();
  task_plan_.row(0) = pose_goal_.transpose();
  grip_plan_.setZero();
  arm_plan_.setZero();
  arm_plan_.topRows(6) = joint_plan_;
  arm_plan_.bottomRows(1) = grip_plan_;
  joint_pos_goal_ = joint_plan_.col(0);
  task_pose_goal_ = pose_goal_;

  MoveCommand cmd;
  cmd.joint_pos_goal = joint_pos_goal_;
  cmd.task_pose_goal = task_pose_goal_;
  motion_ptr_ = std::make_shared<MotionTrajectory>(cmd);
  detection_array_sub_ = new ChannelDetection3DArray(std::bind(&Manipulation::Handler, this, std::placeholders::_1), "/tracking/output", 0);
  pose_tool_cam_ << -0.108946, 0.0407656, 0.0754786, -0.558194, 0.594515, -0.38405, 0.432986;  // x, y, z, qx, qy, qz, qw
  q_init_ << 0.00000, 1.38728, 0.00000, 0.00000, -1.30000, 0.00000;
  pose_init_ << 0.301581, 0., 0.171992, 0., 0., 0., 1.;
  pose_cam_object_.setZero();
}

Manipulation::~Manipulation() {}

void Manipulation::Set() {
  result_ = 0;
  IsGripped_ = Check();
  std::cout << "Is Gripped: " << IsGripped_ << std::endl;
  if (!IsGripped_) {
    if (Pick()) {
      IsSet_ = true;
      // pick_or_place_ = 0;
    } else {
      result_ = -1;
    }
  } else {
    Place();
    IsSet_ = true;
    // pick_or_place_ = 1;
  }
}

bool Manipulation::Pick() {
  Eigen::Matrix<float, 7, 1> grasp_pose = pose_init_;
#ifdef USE_SIMULATION
  std::default_random_engine e(time(NULL));
  // std::uniform_real_distribution<float> random_dist(0.3, 0.75);
  std::uniform_real_distribution<float> random_dist(0.35, 0.75);
  std::uniform_real_distribution<float> random_angle(-1.0471, 1.0471);
  float dist = random_dist(e);
  float angle = random_angle(e);
  std::cout << "Dist: " << dist << " , angle: " << angle << std::endl;
  std::cout << "Goal Pos: " << dist * cos(angle) << " , " << dist * sin(angle) << " , 0.171992" << std::endl;
  grasp_pose << dist * cos(angle), dist * sin(angle), 0.171992, 0., 0., 0., 1.;
#else
  Eigen::Matrix<float, 7, 1> pose_base_tool = arm_ptr_->GetPose();
  Eigen::Matrix4f T_base_object = Eigen::Matrix4f::Identity();
  T_base_object = Pose2TF(pose_base_tool) * Pose2TF(pose_tool_cam_) * Pose2TF(pose_cam_object_);
  pose_object_ = TF2Pose(T_base_object);
  std::cout << "pose_object_: " << pose_object_.transpose() << std::endl;
  std::cout << "pose_object_.norm(): " << pose_object_.norm() << std::endl;
  if (pose_object_.norm() > 1.0) {
    float xy_distance = sqrt(pose_object_(0) * pose_object_(0) + pose_object_(1) * pose_object_(1));
    if (xy_distance < 0.3 || xy_distance > 0.75) {
      std::cout << "XY Distance: " << xy_distance << std::endl;
      std::cout << "Pick Set Failed! " << std::endl;
      return false;
    }
  } else {
    std::cout << "Pick Set Failed! " << std::endl;
    return false;
  }
  // grasp_pose = pose_object_;
  // grasp_pose << pose_object_(0), pose_object_(1), pose_object_(2), 0., 0., 0., 1.;
  grasp_pose << pose_object_(0), pose_object_(1), 0.171992, 0., 0., 0., 1.;
#endif

  MoveCommand cmd;
  cmd.path_type = PathType::GRIP;
  cmd.gripper_cmd = GripperCommand::Open;
  SetCMD(cmd);

  cmd.path_type = PathType::JOIN;
  cmd.joint_pos_goal = q_init_;
  SetCMD(cmd);

  cmd.path_type = PathType::LINE;
  // cmd.task_pose_goal << 0.601581, 0., 0.171992, 0., 0., 0., 1.;
  // cmd.task_pose_goal << 0.701581, 0., 0.171992, 0., 0., 0., 1.;
  // cmd.task_pose_goal << 0.751581, 0., 0.171992, 0., 0., 0., 1.;
  cmd.task_pose_goal = grasp_pose;
  SetCMD(cmd);

  cmd.path_type = PathType::GRIP;
  cmd.gripper_cmd = GripperCommand::Close;
  SetCMD(cmd);

  cmd.path_type = PathType::LINE;
  cmd.task_pose_goal = pose_init_;
  SetCMD(cmd);

  cmd.path_type = PathType::JOIN;
  cmd.joint_pos_goal.setZero();
  SetCMD(cmd);
  PrintCMD();
  return true;
}

void Manipulation::Place() {
  MoveCommand cmd;
  cmd.path_type = PathType::JOIN;
  cmd.joint_pos_goal = q_init_;
  SetCMD(cmd);

  cmd.path_type = PathType::LINE;
  cmd.task_pose_goal << 0.601581, 0., 0.171992, 0., 0., 0., 1.;
  SetCMD(cmd);

  cmd.path_type = PathType::GRIP;
  cmd.gripper_cmd = GripperCommand::Open;
  SetCMD(cmd);

  cmd.path_type = PathType::LINE;
  cmd.task_pose_goal = pose_init_;
  SetCMD(cmd);

  cmd.path_type = PathType::JOIN;
  cmd.joint_pos_goal.setZero();
  SetCMD(cmd);

  cmd.path_type = PathType::GRIP;
  cmd.gripper_cmd = GripperCommand::Close;
  SetCMD(cmd);
  PrintCMD();
}

bool Manipulation::Check() {
  float pos_threshold = 0.02;
  float tor_threshold = 10.;
  std::cout << "Gripper Pos: " << hand_ptr_->GetPos() << " , Tor: " << hand_ptr_->GetTor() << std::endl;
  // if (hand_ptr_->GetPos() > pos_threshold && hand_ptr_->GetTor() > tor_threshold) {
  if (hand_ptr_->GetPos() > pos_threshold) {
    return true;
  }
  return false;
}

bool Manipulation::SetCMD(MoveCommand cmd) {
  if (cmd.path_type == PathType::JOIN) {
    cmd.task_pose_goal = arm_ptr_->FK(cmd.joint_pos_goal);
    joint_pos_goal_ = cmd.joint_pos_goal;
    task_pose_goal_ = cmd.task_pose_goal;
  }
  if (cmd.path_type == PathType::LINE || cmd.path_type == PathType::CIRC) {
    cmd.joint_pos_goal.setZero();
    if (!arm_ptr_->IK(cmd.task_pose_goal, cmd.joint_pos_goal)) {
      std::cerr << "Command Set Fail. IK Solve No Result!" << std::endl;
      return false;
    }
    joint_pos_goal_ = cmd.joint_pos_goal;
    task_pose_goal_ = cmd.task_pose_goal;
  }
  if (cmd.path_type == PathType::GRIP) {
    cmd.joint_pos_goal = joint_pos_goal_;
    cmd.task_pose_goal = task_pose_goal_;
  }
  cmd_list_.emplace_back(cmd);
  return true;
}

void Manipulation::Run(float t, Eigen::VectorXf q, Eigen::VectorXf dq) {
  // std::cout << "Manipulation result: " << result_ << std::endl;
  if (!IsSet_) {
    std::cerr << "Not Set Before Run!" << std::endl;
    joint_plan_.setZero();
    grip_plan_.setZero();
    return;
  }
  t_ = t;
  arm_ptr_->Update(q.segment(0, 6), dq.segment(0, 6));
  hand_ptr_->Update(q.segment(6, 1), dq.segment(6, 1));

  if (cmd_list_.size() != 0) {
    if (IsDone_) {
      bool flag = motion_ptr_->Set(cmd_list_.front());
      cmd_list_.erase(cmd_list_.begin());
    }
  } else {
    if (IsDone_) {
      IsGripped_ = Check();
      if (IsGripped_) {
        result_ = 1;
      } else {
        result_ = -1;
      }
      // if (pick_or_place_){
      //   result_ = 1;
      // }
      return;
    }
  }
  IsDone_ = motion_ptr_->Run(t_);
  // if (!IsDone_) {
  path_type_ = motion_ptr_->GetPathType();
  if (status_ != ArmStatus::Error) {
    if (path_type_ == PathType::JOIN) {
      joint_plan_ = motion_ptr_->GetJointPlan();
      if (!arm_ptr_->Run(joint_plan_)) {
        status_ = ArmStatus::Error;
      }
    }
    if (path_type_ == PathType::LINE || path_type_ == PathType::CIRC) {
      task_plan_ = motion_ptr_->GetTaskPlan();
      if (!arm_ptr_->Run(task_plan_)) {
        status_ = ArmStatus::Error;
      }
    }
    if (path_type_ == PathType::GRIP) {
      grip_plan_ = motion_ptr_->GetGripperPlan();
      if (!hand_ptr_->Run(grip_plan_)) {
        status_ = ArmStatus::Error;
      }
    }
  }
  joint_plan_ = arm_ptr_->Get();
  grip_plan_ = hand_ptr_->Get();
  // }
}

void Manipulation::Servo(bool gripper_cmd, Eigen::VectorXf twist_cmd, float t, Eigen::VectorXf q, Eigen::VectorXf dq) {
  t_ = t;
  arm_ptr_->Update(q.segment(0, 6), dq.segment(0, 6));
  hand_ptr_->Update(q.segment(6, 1), dq.segment(6, 1));
  arm_ptr_->Servo(twist_cmd);
  hand_ptr_->Servo(gripper_cmd);
  joint_plan_ = arm_ptr_->Get();
  grip_plan_ = hand_ptr_->Get();
}

void Manipulation::Reset() {
  result_ = 0;
  arm_ptr_->Reset();
  // hand_ptr_->Reset();

  IsDone_ = true;
  status_ = ArmStatus::Idle;
  path_type_ = PathType::IDLE;
  t_ = 0.;

  joint_plan_ = arm_ptr_->Get();
  pose_goal_.setZero();
  pose_goal_ = arm_ptr_->GetPose();
  pose_object_.setZero();
  task_plan_.setZero();
  task_plan_.row(0) = pose_goal_.transpose();
  // grip_plan_.setZero();
  // arm_plan_.setZero();
  arm_plan_.topRows(6) = joint_plan_;
  arm_plan_.bottomRows(1) = grip_plan_;
  joint_pos_goal_ = joint_plan_.col(0);
  task_pose_goal_ = pose_goal_;

  MoveCommand cmd;
  cmd.joint_pos_goal = joint_pos_goal_;
  cmd.task_pose_goal = task_pose_goal_;
  motion_ptr_->Reset(cmd);
}

Eigen::Matrix<float, 7, 3> Manipulation::Get() {
  arm_plan_.topRows(6) = joint_plan_;
  arm_plan_.bottomRows(1) = grip_plan_;
  return arm_plan_;
}

Eigen::Matrix<float, 7, 1> Manipulation::GetPose() { return pose_goal_; }

void Manipulation::Handler(const vision_msgs::msg::Detection3DArray *msg) {
  auto now = std::chrono::system_clock::now();
  auto duration = now.time_since_epoch();
  auto time = std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count();
  auto diff_time = 1e-6 * time - msg->header().stamp().sec() * 1000.0 - msg->header().stamp().nanosec() / 1000000.0;
  pose_cam_object_(0) = msg->detections().at(0).bbox().center().position().x();
  pose_cam_object_(1) = msg->detections().at(0).bbox().center().position().y();
  pose_cam_object_(2) = msg->detections().at(0).bbox().center().position().z();
  pose_cam_object_(3) = msg->detections().at(0).bbox().center().orientation().x();
  pose_cam_object_(4) = msg->detections().at(0).bbox().center().orientation().y();
  pose_cam_object_(5) = msg->detections().at(0).bbox().center().orientation().z();
  pose_cam_object_(6) = msg->detections().at(0).bbox().center().orientation().w();
  // std::cout << diff_time << " ms: " << pose_cam_object_.transpose() << std::endl;
}

void Manipulation::PrintCMD() {
  int num = 1;
  for (auto it = cmd_list_.begin(); it != cmd_list_.end(); ++it) {
    std::cout << "CMD NO." << num << std::endl;
    std::cout << "CMD Type: " << magic_enum::enum_name(it->path_type) << std::endl;
    std::cout << "Joint Goal:" << std::endl;
    std::cout << it->joint_pos_goal.transpose() << std::endl;
    std::cout << "Task Goal:" << std::endl;
    std::cout << it->task_pose_goal.transpose() << std::endl;
    std::cout << "Gripper CMD: " << magic_enum::enum_name(it->gripper_cmd) << std::endl;
    std::cout << std::endl;
    num++;
  }
}

int Manipulation::GetResult() { return result_; }