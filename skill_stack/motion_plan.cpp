#include "motion_plan.h"
#include "trajectory_cir.h"
#include "trajectory_lin.h"
#include "trajectory_ptp.h"
#include "trajectory_rot.h"
#include "trajectory_joint_replay.h"

namespace cm1_skill {


namespace {

constexpr double kSampleAngle = .5 * M_PI / 180.;
constexpr double kJointSpeed = .4;
constexpr double kJointAcceleration = .2;
constexpr float kMaxSampleJointChange = .10f;
constexpr float kPositionError = .0001f;
constexpr float kOrientationError = .001f;
constexpr double kAngleTolerance = 1e-6;

using Pose = Eigen::Matrix<float, 7, 1>;

KDL::Frame RotationFrame(Pose pose) {
  pose.tail<4>().normalize();
  KDL::Frame frame;
  transformEigenToKDL(Pose2TF(pose).cast<double>(), frame);
  return frame;
}

// Account for float rounding at the 1 degree planning threshold.
Pose RotationGoal(const Pose& start, Pose goal) {
  const Eigen::Quaterniond first(start(3), start(4), start(5), start(6));
  const Eigen::Quaterniond last(goal(3), goal(4), goal(5), goal(6));
  const Eigen::AngleAxisd delta(first.normalized().conjugate() * last.normalized());
  const double min_angle = (M_PI / 180.);
  const double rounded_angle = min_angle + kAngleTolerance * .5;
  if (delta.angle() >= min_angle - kAngleTolerance && delta.angle() < rounded_angle) {
    const Eigen::Quaterniond rounded = first.normalized() * Eigen::AngleAxisd(rounded_angle, delta.axis());
    SetPoseQuaternion(goal, rounded.cast<float>());
  }
  return goal;
}

class RotationJointTrajectory : public TrajectoryBase {
 public:
  static bool PrepareJointPath(const ArmKinematics& kinematics, MoveCommand& start, MoveCommand& goal);
  bool Plan(MoveCommand start, MoveCommand goal) override;
  bool Run(double t) override;
  Eigen::Matrix<float, 3, 7> Get() override { return plan_; }
  void Reset() override;

 private:
  using JointVector = Eigen::Matrix<float, 6, 1>;
  Eigen::Matrix<float, 7, 1> PoseAt(double angle) const;
  bool SetJointProfile(const MoveCommand& start, const MoveCommand& goal);

  ExecutedTrajectory<TrajectoryROT> rotation_;
  KDL::RotationalInterpolation_SingleAxis interpolation_;
  KDL::Vector position_;
  KDL::VelocityProfile_Trap profile_{0., 0.};
  // Each column is a coefficient of the cubic over one angular interval.
  std::vector<Eigen::Matrix<float, 6, 4>> segments_;
  double motion_duration_ = 0., angle_step_ = 0.;
  Eigen::Matrix<float, 3, 7> plan_ = Eigen::Matrix<float, 3, 7>::Zero();
  bool small_rotation_ = false;
};

bool RotationJointTrajectory::Plan(MoveCommand start, MoveCommand goal) {
  Reset();
  if (!IsValidPose(start.cart_pose_cmd) || !IsValidPose(goal.cart_pose_cmd) ||
      (start.cart_pose_cmd.head<3>() - goal.cart_pose_cmd.head<3>()).norm() > kPositionError) return false;
  goal.cart_pose_cmd = RotationGoal(start.cart_pose_cmd, goal.cart_pose_cmd);
  const auto start_frame = RotationFrame(start.cart_pose_cmd);
  interpolation_.SetStartEnd(start_frame.M, RotationFrame(goal.cart_pose_cmd).M);
  position_ = start_frame.p;
  const double angle = interpolation_.Angle();
  if (!std::isfinite(angle) || angle < M_PI / 180. - kAngleTolerance || angle >= M_PI) return false;
  // The unchanged reference ROT starts at 5 degrees. Existing small knob
  // requests keep their 1-degree support and original conservative profile here.
  small_rotation_ = angle < 5. * kDeg2Rad + kAngleTolerance;
  if (small_rotation_) {
    profile_ = KDL::VelocityProfile_Trap(.4, .0625);
    profile_.SetProfile(0., angle);
    motion_duration_ = profile_.Duration();
  } else {
    if (!rotation_.Plan(start, goal)) return false;
    motion_duration_ = rotation_.MotionDuration();
  }
  t_traj_ = motion_duration_;
  t_tail_ = .5;
  if (goal.rotation_joints && !SetJointProfile(start, goal)) {
    Reset();
    return false;
  }
  Run(0.);
  return true;
}

Pose RotationJointTrajectory::PoseAt(double angle) const {
  Eigen::Matrix4d transform;
  transformKDLToEigen(KDL::Frame(interpolation_.Pos(angle), position_), transform);
  return TF2Pose(transform.cast<float>());
}

bool RotationJointTrajectory::PrepareJointPath(const ArmKinematics& kinematics, MoveCommand& start, MoveCommand& goal) {
  RotationJointTrajectory rotation;
  if (goal.rotation_joints || !rotation.Plan(start, goal)) return false;
  const double angle = rotation.interpolation_.Angle();
  const int intervals = static_cast<int>(std::ceil(angle / kSampleAngle));
  const double angle_step = angle / intervals;
  const auto lower = kinematics.GetJointLowerLimits();
  const auto upper = kinematics.GetJointUpperLimits();
  auto joints = std::make_shared<std::vector<JointVector>>(intervals + 1);
  Eigen::VectorXf q = start.joint_pos_cmd.head<6>();
  // Follow the branch from the rotated pose back to the singular start.
  for (int i = intervals; i >= 0; --i) {
    if (!kinematics.InverseKinematics(rotation.PoseAt(i * angle_step), q) ||
        (q.array() < lower.array()).any() || (q.array() > upper.array()).any()) return false;
    if (i < intervals && (q - (*joints)[i + 1]).cwiseAbs().maxCoeff() > kMaxSampleJointChange) return false;
    (*joints)[i] = q;
  }

  MoveCommand prepared_start = start, prepared_goal = goal;
  prepared_start.joint_pos_cmd.head<6>() = joints->front();
  prepared_goal.joint_pos_cmd.head<6>() = joints->back();
  prepared_goal.rotation_joints = joints;
  if (!rotation.SetJointProfile(prepared_start, prepared_goal)) return false;
  for (int i = 0; i < intervals; ++i) {
    const auto& c = rotation.segments_[i];
    for (float u : {0.f, .25f, .5f, .75f, 1.f}) {
      const auto pose = kinematics.ForwardKinematics(c.col(0) + u * (c.col(1) + u * (c.col(2) + u * c.col(3))));
      const auto desired = rotation.PoseAt((i + u) * angle_step);
      const Eigen::Quaternionf actual_q(pose(3), pose(4), pose(5), pose(6));
      const Eigen::Quaternionf desired_q(desired(3), desired(4), desired(5), desired(6));
      if ((pose.head<3>() - desired.head<3>()).norm() > kPositionError ||
          actual_q.angularDistance(desired_q) > kOrientationError) return false;
    }
  }
  start = std::move(prepared_start);
  goal = std::move(prepared_goal);
  return true;
}

bool RotationJointTrajectory::SetJointProfile(const MoveCommand& start, const MoveCommand& goal) {
  const auto& joints = *goal.rotation_joints;
  if (joints.size() < 2 || joints.size() > 361 ||
      !joints.front().isApprox(start.joint_pos_cmd.head<6>(), 1e-5f) ||
      !joints.back().isApprox(goal.joint_pos_cmd.head<6>(), 1e-5f)) return false;
  const std::size_t intervals = joints.size() - 1;
  const double angle = interpolation_.Angle();
  const double rotation_duration = motion_duration_;
  // Read the trapezoid's peak velocity and initial acceleration from the rotation samples.
  double peak_speed, angular_acceleration;
  if (small_rotation_) {
    peak_speed = profile_.Vel(rotation_duration * .5);
    angular_acceleration = profile_.Acc(0.);
  } else {
    rotation_.Run(rotation_duration * .5);
    peak_speed = rotation_.Get().block<1, 3>(1, 3).cast<double>().norm();
    rotation_.Run(0.);
    angular_acceleration = rotation_.Get().block<1, 3>(2, 3).cast<double>().norm();
  }
  if (!std::isfinite(peak_speed) || peak_speed <= 0. ||
      !std::isfinite(angular_acceleration) || angular_acceleration <= 0.) return false;
  angle_step_ = angle / intervals;
  const auto slope = [&](std::size_t i) -> JointVector {
    if (i == 0) return joints[1] - joints[0];
    if (i == intervals) return joints[i] - joints[i - 1];
    const JointVector left = joints[i] - joints[i - 1], right = joints[i + 1] - joints[i];
    JointVector result = JointVector::Zero();
    for (int j = 0; j < result.size(); ++j)
      if (left(j) * right(j) > 0.f) result(j) = 2.f * left(j) * right(j) / (left(j) + right(j));
    return result;
  };
  // Monotone cubic interpolation keeps joints inside the sampled range and
  // shares velocity at each knot. Stretch the rotation profile for joint limits.
  double time_scale = 1.;
  segments_.resize(intervals);
  for (std::size_t i = 0; i < intervals; ++i) {
    auto& c = segments_[i];
    const JointVector delta = joints[i + 1] - joints[i];
    if (!joints[i].allFinite() || !delta.allFinite() || delta.cwiseAbs().maxCoeff() > kMaxSampleJointChange) return false;
    const JointVector m0 = slope(i), m1 = slope(i + 1);
    c.col(0) = joints[i];
    c.col(1) = m0;
    c.col(2) = 3.f * delta - 2.f * m0 - m1;
    c.col(3) = m0 + m1 - 2.f * delta;
    const double angular_speed = std::min(peak_speed, std::sqrt(2. * angular_acceleration *
        std::min((i + 1) * angle_step_, angle - i * angle_step_)));
    for (int j = 0; j < 6; ++j) {
      const double b = c(j, 1), v = c(j, 2), w = c(j, 3);
      double max_slope = std::max(std::abs(b), std::abs(b + 2. * v + 3. * w));
      if (w != 0.) {
        const double u = -v / (3. * w);
        if (u > 0. && u < 1.) max_slope = std::max(max_slope, std::abs(b + u * (2. * v + 3. * w * u)));
      }
      const double dq_dangle = max_slope / angle_step_;
      const double ddq_dangle = std::max(std::abs(2. * v), std::abs(2. * v + 6. * w)) / (angle_step_ * angle_step_);
      const double joint_acceleration = dq_dangle * angular_acceleration + ddq_dangle * angular_speed * angular_speed;
      time_scale = std::max({time_scale, dq_dangle * angular_speed / kJointSpeed, std::sqrt(joint_acceleration / kJointAcceleration)});
    }
  }
  profile_ = KDL::VelocityProfile_Trap(peak_speed, angular_acceleration);
  profile_.SetProfileDuration(0., angle, rotation_duration * time_scale);
  motion_duration_ = profile_.Duration();
  t_traj_ = motion_duration_;
  return true;
}

bool RotationJointTrajectory::Run(double t) {
  if (!std::isfinite(t) || motion_duration_ <= 0.) return false;
  t = std::max(0., t);
  if (segments_.empty()) {
    if (small_rotation_) {
      const bool moving = t < motion_duration_;
      const double angle = moving ? profile_.Pos(t) : interpolation_.Angle();
      const double velocity = moving ? profile_.Vel(t) : 0.;
      const double acceleration = moving ? profile_.Acc(t) : 0.;
      plan_.setZero();
      plan_.row(0) = PoseAt(angle).transpose();
      const auto angular_velocity = interpolation_.Vel(angle, velocity);
      const auto angular_acceleration = interpolation_.Acc(angle, velocity, acceleration);
      for (int axis = 0; axis < 3; ++axis) {
        plan_(1, axis + 3) = angular_velocity[axis];
        plan_(2, axis + 3) = angular_acceleration[axis];
      }
    } else {
      rotation_.Run(std::min(t, GetTrajectoryTime()));
      plan_ = rotation_.Get();
    }
    return t >= GetTrajectoryTime();
  }

  const bool moving = t < motion_duration_;
  const double angle = moving ? profile_.Pos(t) : interpolation_.Angle();
  const double velocity = moving ? profile_.Vel(t) : 0.;
  const double acceleration = moving ? profile_.Acc(t) : 0.;
  plan_.setZero();
  const double sample = std::clamp(angle / angle_step_, 0., static_cast<double>(segments_.size()));
  const std::size_t index = std::min(static_cast<std::size_t>(sample), segments_.size() - 1);
  const float u = static_cast<float>(sample - index);
  const auto& c = segments_[index];
  const JointVector derivative = c.col(1) + u * (2.f * c.col(2) + 3.f * u * c.col(3));
  const float rate = static_cast<float>(velocity / angle_step_);
  plan_.row(0).head<6>() = (c.col(0) + u * (c.col(1) + u * (c.col(2) + u * c.col(3)))).transpose();
  plan_.row(1).head<6>() = (derivative * rate).transpose();
  plan_.row(2).head<6>() = (derivative * static_cast<float>(acceleration / angle_step_) +
                  (2.f * c.col(2) + 6.f * u * c.col(3)) * (rate * rate)).transpose();

  return t >= GetTrajectoryTime();
}

void RotationJointTrajectory::Reset() {
  rotation_.Reset();
  t_traj_ = t_tail_ = motion_duration_ = angle_step_ = 0.;
  small_rotation_ = false;
  segments_.clear();
  plan_.setZero();
}
}  // namespace

MotionPlan::MotionPlan() : logger_("Manipulation") {
  module_name_ = "MotionPlan";
  status_ = Status::Idle;
  path_type_ = PathType::NONE;
  t_start_ = 0.;

  hand_pos = 0.;
  hand_pos_goal_ = 0.;
  joint_pos_.setZero();
  joint_pos_goal_.setZero();
  task_pose_.setZero();
  task_pose_goal_.setZero();

  p2p_traj_ = std::make_shared<ExecutedTrajectory<TrajectoryPTP>>();
  lin_traj_ = CreateLinearTrajectory();
  cir_traj_ = CreateCircleTrajectory();
  rot_traj_ = std::make_shared<RotationJointTrajectory>();
  hand_traj_ = std::make_shared<TrajectoryHand>();
}

MotionPlan::~MotionPlan() {}

std::unique_ptr<TrajectoryBase> MotionPlan::CreateLinearTrajectory() {
  return std::make_unique<ExecutedTrajectory<TrajectoryLIN>>();
}

std::unique_ptr<TrajectoryBase> MotionPlan::CreateCircleTrajectory() {
  return std::make_unique<ExecutedTrajectory<TrajectoryCIR>>();
}

bool MotionPlan::PrepareCircleTarget(const Pose& start, MoveCommand& goal) {
  MoveCommand first;
  first.cart_pose_cmd = start;
  ExecutedTrajectory<TrajectoryCIR> preview;
  if (!preview.Plan(first, goal)) return false;
  preview.Run(preview.GetTrajectoryTime());
  goal.cart_pose_cmd = preview.Get().row(0).transpose();
  return true;
}

bool MotionPlan::PrepareRotation(const ArmKinematics& kinematics, MoveCommand& start, MoveCommand& goal) {
  return RotationJointTrajectory::PrepareJointPath(kinematics, start, goal);
}

void MotionPlan::Initialize(MoveCommand cmd) {
  cmd_ = cmd;
  hand_pos = cmd_.hand_pos_cmd;
  joint_pos_ = cmd_.joint_pos_cmd.head<6>();
  task_pose_ = cmd_.cart_pose_cmd;
  hand_pos_goal_ = hand_pos;
  joint_pos_goal_ = joint_pos_;
  task_pose_goal_ = task_pose_;
}

bool MotionPlan::Set(MoveCommand cmd) {
  PathType path_type = cmd.path_type;
  if (path_type != PathType::JOIN && path_type != PathType::LINE && path_type != PathType::CIRC &&
      path_type != PathType::ROTA && path_type != PathType::GRIP) return false;
  if (!cmd.joint_pos_cmd.allFinite() || cmd.joint_pos_cmd(6) != 0.f || !std::isfinite(cmd.hand_pos_cmd)) return false;
  if (path_type == PathType::LINE &&
      (!cmd.cart_pose_cmd.allFinite() || cmd.cart_pose_cmd.tail<4>().norm() < 1e-8f)) return false;
  if (path_type == PathType::CIRC && !PrepareCircleTarget(task_pose_goal_, cmd)) return false;
  if (path_type == PathType::ROTA &&
      (!cmd.rotation_joints || cmd.rotation_joints->size() < 2 ||
       !cmd.rotation_joints->front().isApprox(joint_pos_goal_, 1e-5f))) return false;
  if (cmd.joint_replay && (path_type != JOIN || cmd.joint_replay->size() < 2 ||
      !cmd.joint_replay->front().joints.isApprox(joint_pos_goal_, 1e-5f))) return false;
  if (path_type == PathType::GRIP) {
    cmd.joint_pos_cmd.head<6>() = joint_pos_goal_;
    cmd.cart_pose_cmd = task_pose_goal_;
    hand_pos_goal_ = cmd.hand_pos_cmd;
  } else {
    cmd.hand_pos_cmd = hand_pos_goal_;
    joint_pos_goal_ = cmd.joint_pos_cmd.head<6>();
    task_pose_goal_ = cmd.cart_pose_cmd;
  }
  cmd_list_.emplace_back(cmd);
  logger_.info(module_name_ + " | Set");
  logger_.info(std::string(SPACE_CHAR_NUM, ' ') + "Path Type: " + std::string(magic_enum::enum_name(cmd.path_type)));
  logger_.info(std::string(SPACE_CHAR_NUM, ' ') + "Arm Pos Command: " + vectorToString(cmd.joint_pos_cmd.head<6>()));
  logger_.info(std::string(SPACE_CHAR_NUM, ' ') + "Hand Pos Command: " + std::to_string(cmd.hand_pos_cmd));
  // PrintCMD();
  return true;
}

void MotionPlan::Run(double t) {
  if (status_ == Status::Error || !std::isfinite(t)) return;
  if (cmd_list_.size() != 0) {
    if (status_ == Status::Idle) {
      PathType path_type = cmd_list_.front().path_type;
      if (path_type == PathType::JOIN) {
        if (cmd_list_.front().joint_replay) current_traj_ = std::make_shared<TrajectoryJointReplay>();
        else current_traj_ = p2p_traj_;
      }
      if (path_type == PathType::LINE) {
        current_traj_ = lin_traj_;
      }
      if (path_type == PathType::CIRC) {
        current_traj_ = cir_traj_;
      }
      if (path_type == PathType::ROTA) {
        current_traj_ = rot_traj_;
      }
      if (path_type == PathType::GRIP) {
        current_traj_ = hand_traj_;
      }
      if (!current_traj_->Plan(cmd_, cmd_list_.front())) {
        std::cerr << magic_enum::enum_name(path_type) << " CMD Set Failed!" << std::endl;
        status_ = Status::Error;
        return;
      }
      status_ = Status::Work;
      path_type_ = path_type;
      t_start_ = t;
    }
    if (current_traj_->Run(t - t_start_)) {
      status_ = Status::Idle;
      cmd_ = cmd_list_.front();
      cmd_list_.erase(cmd_list_.begin());
    }
  }
}

void MotionPlan::Reset(MoveCommand cmd) {
  cmd_list_.clear();
  current_traj_.reset();
  path_type_ = PathType::NONE;
  cmd_ = cmd;
  status_ = Status::Idle;
  t_start_ = 0.;

  hand_pos = 0.;
  hand_pos_goal_ = 0.;
  joint_pos_.setZero();
  joint_pos_goal_.setZero();
  task_pose_.setZero();
  task_pose_goal_.setZero();

  hand_pos = cmd.hand_pos_cmd;
  joint_pos_ = cmd.joint_pos_cmd.head<6>();
  task_pose_ = cmd.cart_pose_cmd;
  hand_pos_goal_ = hand_pos;
  joint_pos_goal_ = joint_pos_;
  task_pose_goal_ = task_pose_;

  p2p_traj_->Reset();
  lin_traj_->Reset();
  cir_traj_->Reset();
  rot_traj_->Reset();
  hand_traj_->Reset();
}

double MotionPlan::GetTime() { return t_start_; }

Status MotionPlan::GetStatus() { return status_; }

PathType MotionPlan::GetPathType() { return path_type_; }

MotionData MotionPlan::Get() {
  if (!current_traj_) return MotionData(3, 0);
  const auto output = current_traj_->Get();
  if (path_type_ == GRIP) return output.leftCols<1>();
  // Queued ROTA commands require rotation_joints and produce joint samples.
  if (path_type_ == JOIN || path_type_ == ROTA) return output.leftCols<6>();
  return output;
}

std::vector<Eigen::Matrix<float, 6, 1>> MotionPlan::GetWaypoints() {
  std::vector<Eigen::Matrix<float, 6, 1>> points;
  for (const auto& cmd : cmd_list_) if (cmd.path_type != PathType::GRIP) points.push_back(cmd.joint_pos_cmd.head<6>());
  return points;
}

void MotionPlan::PrintCMD() {
  int num = 1;
  for (auto it = cmd_list_.begin(); it != cmd_list_.end(); ++it) {
    std::cout << "CMD NO." << num << std::endl;
    std::cout << "CMD Type: " << magic_enum::enum_name(it->path_type) << std::endl;
    std::cout << "Joint Goal:" << std::endl;
    std::cout << it->joint_pos_cmd.transpose() << std::endl;
    std::cout << "Task Goal:" << std::endl;
    std::cout << it->cart_pose_cmd.transpose() << std::endl;
    std::cout << "Gripper CMD: " << it->hand_pos_cmd << std::endl;
    std::cout << std::endl;
    num++;
  }
}

}  // namespace cm1_skill
