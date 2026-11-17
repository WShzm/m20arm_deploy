#include "arm_ik_pin.h"
#include "arm_model_config.h"

#include <stdexcept>

ArmIK::ArmIK(const std::string urdf_path, const std::string& ee_name) : ee_name_(ee_name) {
  pinocchio::Model full_model;
  pinocchio::urdf::buildModel(urdf_path, full_model);

  std::vector<pinocchio::JointIndex> tolock_jointsID;

  std::vector<std::string> tolock_jointsName = {
    arm_model_config::LockedJointName()
  };

  for(const auto& name : tolock_jointsName) {
    if(full_model.existJointName(name)) {
      tolock_jointsID.push_back(full_model.getJointId(name));
    } else {
      std::cerr << "Warning: Joint " << name << " not found!" << std::endl;
    }
  }

  reduced_model_ = pinocchio::buildReducedModel(full_model, tolock_jointsID, Eigen::VectorXd::Zero(full_model.nq));

  const std::string tool_parent_frame = arm_model_config::ToolParentFrame();
  if (!reduced_model_.existFrame(tool_parent_frame)) {
    throw std::runtime_error("Cannot find tool parent frame: " + tool_parent_frame);
  }
  pinocchio::FrameIndex tool_parent_frame_id = reduced_model_.getFrameId(tool_parent_frame);
  reduced_model_.addFrame(pinocchio::Frame(
    ee_name_,
    reduced_model_.frames[tool_parent_frame_id].parent,
    tool_parent_frame_id,
    pinocchio::SE3(Eigen::Matrix3d::Identity(), arm_model_config::ToolOffsetDouble()),
    pinocchio::OP_FRAME
  ));

  reduced_data_ = pinocchio::Data(reduced_model_);
  Eigen::VectorXd q_current = pinocchio::neutral(reduced_model_);
  R_id_ = reduced_model_.getFrameId(ee_name_);
}

ArmIK::ArmIK(const std::string urdf_path, const std::string& ee_name, const Eigen::VectorXd& q_init) : ArmIK(urdf_path, ee_name) {
  Eigen::VectorXd q_current = q_init;
  pinocchio::forwardKinematics(reduced_model_, reduced_data_, q_current);
  pinocchio::updateFramePlacements(reduced_model_, reduced_data_);
}

double ArmIK::getDistance(const std::string& joint_1, const std::string& joint_2, Eigen::VectorXd q_current) {
  pinocchio::FrameIndex id1 = reduced_model_.getFrameId(joint_1);
  pinocchio::FrameIndex id2 = reduced_model_.getFrameId(joint_2);

  pinocchio::forwardKinematics(reduced_model_, reduced_data_, q_current);
  pinocchio::updateFramePlacements(reduced_model_, reduced_data_);

  Eigen::Vector3d pos1 = reduced_data_.oMf[id1].translation();
  Eigen::Vector3d pos2 = reduced_data_.oMf[id2].translation();

  return (pos1 - pos2).norm();
}

void ArmIK::updateFK(const Eigen::VectorXd& q) {
  pinocchio::forwardKinematics(reduced_model_, reduced_data_, q);
  pinocchio::updateFramePlacements(reduced_model_, reduced_data_);
}

Eigen::VectorXd ArmIK::computIK(const Eigen::Matrix4d& Tl,
                                const Eigen::VectorXd& q_last) {

  Eigen::VectorXd q = q_last;

  pinocchio::SE3 target_L(Tl.block<3,3>(0,0), Tl.block<3,1>(0,3));

  double w_pos = 50.0;
  double w_rot = 1.0;
  double w_reg_q = 0.02;
  double w_reg_diff = 0.1;

  pinocchio::Data::Matrix6x J_L(6, reduced_model_.nv);
  J_L.setZero();

  for (int k = 0; k < max_iter; ++k) {
    pinocchio::forwardKinematics(reduced_model_, reduced_data_, q);
    pinocchio::updateFramePlacements(reduced_model_, reduced_data_);

    pinocchio::computeFrameJacobian(reduced_model_, reduced_data_, q, R_id_, pinocchio::LOCAL, J_L);

    const pinocchio::SE3& current_L = reduced_data_.oMf[R_id_];

    pinocchio::SE3 dM_L = current_L.actInv(target_L);

    Eigen::VectorXd err_L = pinocchio::log6(dM_L).toVector();

    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(reduced_model_.nv, reduced_model_.nv);
    Eigen::VectorXd g = Eigen::VectorXd::Zero(reduced_model_.nv);

    for (int i=0; i < 6; ++i) {
      double w = (i < 3) ? w_pos : w_rot;
      H += w * J_L.row(i).transpose() * J_L.row(i);
      g += w * J_L.row(i).transpose() * err_L(i);
    }

    H.diagonal().array() += (w_reg_q + w_reg_diff + damp);

    g -= w_reg_q * q;
    g -= w_reg_diff * (q - q_last);

    Eigen::VectorXd dq = H.ldlt().solve(g);

    double max_step_norm = 0.2;
    if (dq.norm() > max_step_norm) {
      dq = dq.normalized() * max_step_norm;
    }

    q = pinocchio::integrate(reduced_model_, q, dq * dt);

    for(int i = 0; i < reduced_model_.nq; ++i) {
      q[i] = std::max(reduced_model_.lowerPositionLimit[i],
              std::min(reduced_model_.upperPositionLimit[i], q[i]));
    }

    if (dq.norm() < tol && err_L.norm() < 1e-2) {
      break;
    }
  }

  return q;
}
