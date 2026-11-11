#include "arm_kinematics.h"
#include "pinocchio/algorithm/model.hpp"
#include <stdexcept>

namespace cm1_skill {


ArmKinematics::ArmKinematics(ArmType arm_type, const std::string& model_directory, Model model) {
  if (arm_type != ArmType::CM1ARM)
    throw std::invalid_argument("ArmKinematics supports the CM1 single arm only");
  const std::string arm_name = "CM1ARM";
  const auto root = model_directory.empty() ? std::filesystem::path("../model") : std::filesystem::path(model_directory);
  const bool with_gripper = model == Model::WithGripper;
  const auto urdf_path = root / (with_gripper ? "CM1/urdf/CM1_with_gripper.urdf" : "CM1_no_gripper/urdf/CM1.urdf");

  if (!std::filesystem::exists(urdf_path)) {
    std::cout << arm_name << " URDF file not exist! " << std::endl;
    std::cout << "File path: " << urdf_path.string() << std::endl;
    throw std::runtime_error("Arm URDF file not found: " + urdf_path.string());
  } else {
    std::cout << arm_name << " URDF load file path: " << urdf_path.string() << std::endl;
  }

  pinocchio::Model model_double;
  pinocchio::urdf::buildModel(urdf_path.string(), model_double);
  if (with_gripper) {
    if (!model_double.existJointName("gripper_move"))
      throw std::runtime_error("CM1 gripper model is missing gripper_move");
    const auto gripper = model_double.getJointId("gripper_move");
    const Eigen::VectorXd closed = pinocchio::neutral(model_double);
    // Lock the finger in the six-axis calculation while retaining its inertia.
    model_double = pinocchio::buildReducedModel(model_double, {gripper}, closed);
  }
  if (!model_double.existFrame("J6_Link"))
    throw std::runtime_error("CM1 URDF is missing J6_Link");
  const auto parent_frame = model_double.getFrameId("J6_Link");
  const auto& frame = model_double.frames[parent_frame];
  Eigen::Vector3d tool_offset = cm1_tool::TcpOffset(with_gripper);
  if (model_double.existFrame("tcp")) {
    const auto& tcp = model_double.frames[model_double.getFrameId("tcp")];
    if (tcp.parent != frame.parent)
      throw std::runtime_error("CM1 tcp must be fixed to J6_Link");
    const auto placement = frame.placement.actInv(tcp.placement);
    if (!placement.rotation().isApprox(Eigen::Matrix3d::Identity()))
      throw std::runtime_error("CM1 tcp axes must align with J6_Link");
    tool_offset = placement.translation();
  } else {
    model_double.addFrame(pinocchio::Frame("tcp", frame.parent, parent_frame,
        frame.placement * pinocchio::SE3(Eigen::Matrix3d::Identity(), tool_offset), pinocchio::OP_FRAME));
  }
  if (model_double.nq != 6 || model_double.nv != 6)
    throw std::runtime_error("CM1 arm model must have six active joints");
  for (int i = 1; i <= 6; ++i)
    if (model_double.names[i] != "J" + std::to_string(i))
      throw std::runtime_error("Unexpected CM1 joint ordering");
  analytical_ik_ = std::make_shared<ArmAnalyticalIK>(
    model_double.lowerPositionLimit.head<6>(), model_double.upperPositionLimit.head<6>(), tool_offset);
  model_ = model_double.cast<float>();
  j6_frame_id_ = model_.getFrameId("J6_Link");
  data_ = pinocchio::DataTpl<float>(model_);
  dof_num_ = model_.nq;
  rou_ = 0.0001;
  arm_name_ = model_.name;
  q_ = Eigen::Matrix<float, -1, 1>::Zero(dof_num_);
  dq_ = Eigen::Matrix<float, -1, 1>::Zero(dof_num_);
  q_init_ = Eigen::Matrix<float, -1, 1>::Zero(dof_num_);
  q_init_ << 0.f, -1.f, 1.f, 0.f, 0.f, 0.f;
  if (model_.existFrame("tcp")) {
    tcp_frame_id_ = model_.getFrameId("tcp");
  } else {
    std::cerr << "TCP frame not exist!" << std::endl;
    throw std::runtime_error("Arm URDF has no tcp frame");
  }

  tcp_vel_.setZero();
  tcp_acc_.setZero();
  J_ = Eigen::Matrix<float, -1, -1>::Zero(6, model_.nv);
  dJ_ = Eigen::Matrix<float, -1, -1>::Zero(6, model_.nv);
  tcp_pose_.setZero();
  tcp_pose_init_.setZero();
  UpdateUnlocked(q_init_, Eigen::Matrix<float, -1, 1>::Zero(model_.nv));
}

ArmKinematics::~ArmKinematics() {}

void ArmKinematics::Update(Eigen::Matrix<float, -1, 1> q, Eigen::Matrix<float, -1, 1> dq) {
  std::lock_guard<std::mutex> lock(mutex_);
  UpdateUnlocked(q, dq);
}

void ArmKinematics::UpdateUnlocked(const Eigen::VectorXf& q, const Eigen::VectorXf& dq) {
  const Eigen::VectorXf next_q = ArmJoints(q), next_dq = ArmJoints(dq);
  q_ = next_q;
  dq_ = next_dq;
  ComputeKinematics();
  ComputeDynamics();
}

void ArmKinematics::Reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  tcp_pose_.setZero();
  tcp_pose_init_.setZero();
  UpdateUnlocked(q_init_, Eigen::Matrix<float, -1, 1>::Zero(model_.nv));
}

Eigen::VectorXf ArmKinematics::ComputeGravity(const Eigen::VectorXf& q, const Eigen::VectorXf& dq) {
  std::lock_guard<std::mutex> lock(mutex_);
  UpdateUnlocked(q, dq);
  return G_;
}

Eigen::Matrix<float, 7, 1> ArmKinematics::ForwardKinematics(Eigen::Matrix<float, -1, 1> q) const {
  return TF2Pose(FrameTransform(q, tcp_frame_id_));
}

Eigen::Matrix4d ArmKinematics::J6Transform(const Eigen::VectorXf& q) const {
  return FrameTransform(q, j6_frame_id_).cast<double>();
}

Eigen::Matrix4f ArmKinematics::FrameTransform(const Eigen::VectorXf& q, pinocchio::FrameIndex frame) const {
  const Eigen::VectorXf joints = ArmJoints(q);
  pinocchio::DataTpl<float> data(model_);
  pinocchio::forwardKinematics(model_, data, joints);
  return pinocchio::updateFramePlacement(model_, data, frame).toHomogeneousMatrix();
}

bool ArmKinematics::InverseKinematics(Eigen::Matrix<float, 7, 1> pose, Eigen::Ref<Eigen::VectorXf> q) const {
  const auto solutions = InverseKinematicsSolutions(pose, q);
  if (solutions.empty()) return false;
  q = solutions.front().cast<float>();
  return true;
}

std::vector<ArmAnalyticalIK::JointVector> ArmKinematics::InverseKinematicsSolutions(
    const Eigen::Matrix<float, 7, 1>& pose, const Eigen::Ref<const Eigen::VectorXf>& q_ref) const {
  if (q_ref.size() != 6 || !q_ref.allFinite() || !pose.allFinite()) return {};
  Eigen::Quaterniond orientation(pose(3), pose(4), pose(5), pose(6));
  if (orientation.norm() < 1e-8) return {};
  orientation.normalize();
  Eigen::Matrix4d target = Eigen::Matrix4d::Identity();
  target.block<3, 3>(0, 0) = orientation.toRotationMatrix();
  target.block<3, 1>(0, 3) = pose.head<3>().cast<double>();
  return analytical_ik_->SolveAll(target, q_ref.cast<double>());
}

bool ArmKinematics::InverseKinematicsDifferential(Eigen::Matrix<float, 3, 7> cartesian, Eigen::Matrix<float, 3, 6> &joint) const {
  Eigen::Matrix<float, 7, 1> pose = cartesian.row(0).transpose();
  Eigen::VectorXf q = joint.row(0).transpose();
  if (!q.allFinite()) q = GetJointsPos();
  const auto previous = joint;
  if (InverseKinematics(pose, q)) {
    if (!cartesian.block<2, 6>(1, 0).allFinite()) return false;
    pinocchio::DataTpl<float> data(model_);
    auto jacobian = ComputeJacobian(q);
    Eigen::Matrix<float, 6, 6> normal = jacobian * jacobian.transpose();
    normal.diagonal().array() += 1e-6f;
    Eigen::VectorXf dq = jacobian.transpose() * normal.ldlt().solve(cartesian.row(1).head<6>().transpose());
    Eigen::MatrixXf derivative = Eigen::MatrixXf::Zero(6, dof_num_);
    pinocchio::computeJointJacobiansTimeVariation(model_, data, q, dq);
    pinocchio::updateFramePlacements(model_, data);
    pinocchio::getFrameJacobianTimeVariation(model_, data, tcp_frame_id_, pinocchio::LOCAL_WORLD_ALIGNED, derivative);
    Eigen::VectorXf ddq = jacobian.transpose() * normal.ldlt().solve(cartesian.row(2).head<6>().transpose() - derivative * dq);
    if (!dq.allFinite() || !ddq.allFinite()) return false;
    joint.row(0) = q.transpose();
    joint.row(1) = dq.transpose();
    joint.row(2) = ddq.transpose();
    return true;
  }
  joint = previous;
  return false;
}

Eigen::Matrix<float, -1, -1> ArmKinematics::ComputeJacobian(Eigen::Matrix<float, -1, 1> q) const {
  Eigen::Matrix<float, -1, -1> J = Eigen::Matrix<float, -1, -1>::Zero(6, model_.nv);
  pinocchio::DataTpl<float> data(model_);
  const Eigen::VectorXf joints = ArmJoints(q);
  pinocchio::computeFrameJacobian(model_, data, joints, tcp_frame_id_, pinocchio::LOCAL_WORLD_ALIGNED, J);
  return J;
}

Eigen::VectorXf ArmKinematics::ArmJoints(const Eigen::VectorXf& q) const {
  if (q.size() != dof_num_ || !q.allFinite())
    throw std::invalid_argument("Invalid arm joint vector: expected " + std::to_string(dof_num_) + " finite joint angles");
  return q;
}

std::string ArmKinematics::GetArmName() const { return arm_name_; }

Eigen::Matrix<float, 7, 1> ArmKinematics::GetTCPPose() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return tcp_pose_;
}

Eigen::Matrix<float, 6, 1> ArmKinematics::GetTCPVel() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return tcp_vel_;
}

int ArmKinematics::GetJointsNum() const { return dof_num_; }

Eigen::Matrix<float, -1, 1> ArmKinematics::GetJointsPos() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return q_;
}

Eigen::Matrix<float, -1, 1> ArmKinematics::GetJointsPosInit() const { return q_init_; }

Eigen::Matrix<float, -1, 1> ArmKinematics::GetJointsVel() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return dq_;
}

Eigen::Matrix<float, -1, 1> ArmKinematics::GetJointsGravity() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return G_;
}

Eigen::Matrix<float, -1, -1> ArmKinematics::GetJacobian() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return J_;
}

Eigen::Matrix<float, -1, -1> ArmKinematics::GetJacobianDerivative() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return dJ_;
}

void ArmKinematics::ComputeKinematics() {
  pinocchio::forwardKinematics(model_, data_, q_, dq_);
  pinocchio::updateFramePlacements(model_, data_);
  Eigen::Matrix<float, 4, 4> T_tcp = Eigen::Matrix<float, 4, 4>::Identity();
  T_tcp.block<3, 3>(0, 0) = data_.oMf[tcp_frame_id_].rotation();
  T_tcp.block<3, 1>(0, 3) = data_.oMf[tcp_frame_id_].translation();
  tcp_pose_ = TF2Pose(T_tcp);
  J_.setZero();
  dJ_.setZero();
  pinocchio::computeFrameJacobian(model_, data_, q_, tcp_frame_id_, pinocchio::LOCAL_WORLD_ALIGNED, J_);
  pinocchio::computeJointJacobiansTimeVariation(model_, data_, q_, dq_);
  pinocchio::getFrameJacobianTimeVariation(model_, data_, tcp_frame_id_, pinocchio::LOCAL_WORLD_ALIGNED, dJ_);
  tcp_vel_.segment(0, 3) = pinocchio::getFrameVelocity(model_, data_, tcp_frame_id_, pinocchio::LOCAL_WORLD_ALIGNED).linear();
  tcp_vel_.segment(3, 3) = pinocchio::getFrameVelocity(model_, data_, tcp_frame_id_, pinocchio::LOCAL_WORLD_ALIGNED).angular();
}

void ArmKinematics::ComputeDynamics() {
  pinocchio::crba(model_, data_, q_);
  data_.M.triangularView<Eigen::Lower>() = data_.M.transpose().triangularView<Eigen::Lower>();
  M_ = data_.M;
  pinocchio::computeMinverse(model_, data_, q_);
  data_.Minv.triangularView<Eigen::Lower>() = data_.Minv.transpose().triangularView<Eigen::Lower>();
  M_inv_ = data_.Minv;
  pinocchio::computeCoriolisMatrix(model_, data_, q_, dq_);
  C_ = data_.C;
  pinocchio::computeGeneralizedGravity(model_, data_, q_);
  G_ = data_.g;
  B_ = C_ * dq_ + G_;
}

}  // namespace cm1_skill
