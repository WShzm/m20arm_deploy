#include "arm_kinematics.h"
#include "arm_model_config.h"

#include <stdexcept>

ArmKinematics::ArmKinematics() {
  
  arm_name_ = arm_model_config::ModelName();
  urdf_path_ = arm_model_config::ResolveUrdfPath().string();
  pinocchio::Model model_double;
  pinocchio::urdf::buildModel(urdf_path_, model_double);
  const std::string tool_parent_frame = arm_model_config::ToolParentFrame();
  if (!model_double.existFrame(tool_parent_frame)) {
    throw std::runtime_error("Cannot find tool parent frame: " + tool_parent_frame);
  }
  pinocchio::FrameIndex tool_parent_fid = model_double.getFrameId(tool_parent_frame);

  model_double.addFrame(pinocchio::Frame(
    "ee",
    model_double.frames[tool_parent_fid].parent, // parent joint
    tool_parent_fid,                             // parent frame
    pinocchio::SE3(
      Eigen::Matrix3d::Identity(),
      arm_model_config::ToolOffsetDouble()
    ),
    pinocchio::OP_FRAME
  ));

  // lock最后一个
  const std::string gripper_joint_name = arm_model_config::LockedJointName();
  if (!model_double.existJointName(gripper_joint_name)) {
    throw std::runtime_error("Cannot find gripper joint: " + gripper_joint_name);
  }
  pinocchio::JointIndex jid = model_double.getJointId(gripper_joint_name);
  std::vector<pinocchio::JointIndex> to_lock{ jid };
  Eigen::VectorXd q_ref = pinocchio::neutral(model_double);
  pinocchio::Model model_reduced;
  pinocchio::buildReducedModel(model_double, to_lock, q_ref, model_reduced);

  // model_ = model_double.cast<float>();
  model_ = model_reduced.cast<float>();
  data_ = pinocchio::DataTpl<float>(model_);

  rou_ = 0.0001;
  TB0_.setIdentity();
  T6E_.setIdentity();
  q_zero_.setZero();
  // q_zero_ << 0.00000, 1.38728, 0.00000, 0.00000, -1.30000, 0.00000;
  TB0_.block<3, 1>(0, 3) = Eigen::Vector3f(0., 0., 0.);
  // T6E_.block<3, 1>(0, 3) = Eigen::Vector3f(0.2268, 0., 0.);  // 0.1358 + 0.091

  q_.setZero();
  dq_.setZero();
  ddq_.setZero();
  T0E_.setIdentity();
  J_.setZero();
  dJ_.setZero();

  analytical_ik_ = std::make_shared<ArmAnalyticalIK>();
  tool_id_ = model_.getFrameId("ee");
  Update(q_zero_);


  std::cout << "==================================================" << std::endl;
  std::cout << "        Pinocchio Model Information Summary       " << std::endl;
  std::cout << "==================================================" << std::endl;

  // 打印模型的名称
  std::cout << "Robot Name: " << model_double.name << std::endl;

  // 打印模型的关键尺寸
  std::cout << "Number of Joints (NJ): " << model_double.nq << std::endl;
  std::cout << "Number of Degrees of Freedom (NV): " << model_double.nv << std::endl;
  std::cout << "Total Number of Bodies/Links: " << model_double.nframes << std::endl;

  // 打印所有关节的名称
  std::cout << "\n--- Joint Names ---" << std::endl;
  for (pinocchio::JointIndex i = 1; i < (pinocchio::JointIndex)model_double.njoints; ++i) 
  {
      std::cout << i << ": " << model_double.names[i] << std::endl;
  }

  // 打印所有连杆 (Frame) 的名称
  std::cout << "\n--- Frame (Link/End-effector) Names ---" << std::endl;
  // Pinocchio 的 frame 包含了 joints, fixed bodies, and end-effectors
  for (pinocchio::FrameIndex i = 0; i < (pinocchio::FrameIndex)model_double.nframes; ++i)
  {
      // 打印 Frame 名称和它连接到的 Joint ID
      std::cout << i << ": " << model_double.frames[i].name 
                << " (Joint ID: " << model_double.frames[i].parent << ")" << std::endl;
  }

  // 3. 打印连杆的惯性信息 (质量和质心)
  std::cout << "\n--- Body/Joint Inertia Information ---" << std::endl;
  // 从 Joint ID 1 开始遍历，因为 Joint 0 对应基座（世界）
  for (pinocchio::JointIndex i = 1; i < (pinocchio::JointIndex)model_double.njoints; ++i) 
  {
      const pinocchio::Inertia & inertia = model_double.inertias[i];

      // Pinocchio 的模型惯性信息是按关节索引存储的。
      // model.names[i] 是连接到该连杆的关节名称。
      std::cout << "Joint/Body: " << model_double.names[i] << std::endl;

      // 打印质量 (Mass)
      std::cout << "  - Mass: " << inertia.mass() << " kg" << std::endl;

      // 打印质心 (Center of Mass, CoM) 
      // .lever() 返回的是质心相对于连杆关节坐标系的平移向量 (x, y, z)
      std::cout << "  - CoM (x, y, z): " << inertia.lever().transpose() << " m" << std::endl;

      std::cout << "--------------------" << std::endl;
  }

  std::cout << "==================================================" << std::endl;

}

ArmKinematics::~ArmKinematics() {}

void ArmKinematics::Update(Eigen::Matrix<float, 6, 1> q, Eigen::Matrix<float, 6, 1> dq, Eigen::Matrix<float, 6, 1> ddq) {
  q_ = q;
  dq_ = dq;
  ddq_ = ddq;
  ComputeKinematics();
  ComputeDynamics();
  ComputeTCP();
  // DebugPrintEEFwd(200);
}

Eigen::Matrix<float, 7, 1> ArmKinematics::ForwardKinematics(Eigen::Matrix<float, 6, 1> q) {
  Eigen::Matrix4f T0E = Eigen::Matrix4f::Identity();
  pinocchio::forwardKinematics(model_, data_, q);
  T0E = pinocchio::updateFramePlacement(model_, data_, tool_id_);
  Eigen::Matrix<float, 7, 1> pose = TF2Pose(T0E);
  return pose;
}

// bool ArmKinematics::InverseKinematics(Eigen::Matrix<float, 7, 1> pose, Eigen::Matrix<float, 6, 1> &q_in_out) {
//   Eigen::Matrix4f T0E = Pose2TF(pose);
//   // std::cout << "IK q in:\n" << q_in_out.transpose() << std::endl;
//   // std::cout << "IK T:\n" << T0E << std::endl;
//   bool flag = analytical_ik_->Solve(T0E, q_in_out);
//   // std::cout << "IK q out:\n" << q_in_out.transpose() << std::endl;
//   return flag;
// }

#ifndef IK_DEBUG
#define IK_DEBUG 1
#endif

bool ArmKinematics::InverseKinematics(const Eigen::Matrix<float,7,1> &pose,
                                      Eigen::Matrix<float,6,1>& q_in_out)
{
  // -------------------- 参数（可调） --------------------
  const int   max_iter    = 120;
  const int   max_ls      = 12;
  const float eps_pos     = 1e-3f;   // m
  const float eps_rot = 2e-2f;

  const float w_rot       = 1.0f;
  const float w_pos       = 5.0f;

  float lambda0           = 1e-2f;   // 初始阻尼
  const float lambda_min  = 1e-6f;
  const float lambda_max  = 10.0f;

  const float dq_max      = 0.20f;
  const float margin      = 1e-4f;
  const float k_seed      = 0.05f;   // seed 正则（越大越贴 seed）

  // -------------------- target --------------------
  Eigen::Vector3f p_des = pose.head<3>();
  Eigen::Quaternionf q_des(pose(6), pose(3), pose(4), pose(5)); // w,x,y,z
  q_des.normalize();
  if (q_des.w() < 0.f) q_des.coeffs() *= -1.f; // 统一四元数符号（减少跳变）

  const pinocchio::SE3Tpl<float> T_des(q_des.toRotationMatrix(), p_des);

  // clamp 并统计是否触发
  auto clamp_q = [&](Eigen::Matrix<float,6,1>& q, int* clamp_cnt=nullptr)->void {
    int cnt = 0;
    for (int i = 0; i < 6; ++i) {
      const float lo = static_cast<float>(model_.lowerPositionLimit[i]) + margin;
      const float hi = static_cast<float>(model_.upperPositionLimit[i]) - margin;
      float old = q[i];
      if (q[i] < lo) q[i] = lo;
      if (q[i] > hi) q[i] = hi;
      if (std::abs(q[i] - old) > 1e-9f) cnt++;
    }
    if (clamp_cnt) *clamp_cnt = cnt;
  };

  // 误差：body error (T_cur^{-1} * T_des)，与 Jacobian 的 LOCAL 对应
  auto compute_err_cost = [&](const Eigen::Matrix<float,6,1>& q,
                              Eigen::Matrix<float,6,1>& err_w,
                              float& rot_norm,
                              float& pos_norm) -> float
  {
    pinocchio::forwardKinematics(model_, data_, q);
    pinocchio::updateFramePlacements(model_, data_);

    const pinocchio::SE3Tpl<float>& T_cur = data_.oMf[tool_id_];
    const pinocchio::SE3Tpl<float>  T_err = T_cur.inverse() * T_des;

    Eigen::Matrix<float,6,1> err = pinocchio::log6(T_err).toVector(); // [omega; v]
    rot_norm = err.head<3>().norm();
    pos_norm = err.tail<3>().norm();

    // 加权（位置通常更重要/更难）
    err.head<3>() *= w_rot;
    err.tail<3>() *= w_pos;

    err_w = err;
    return err_w.squaredNorm();
  };

  // 打印 Jacobian 病态程度（条件数）
  auto jacobian_condition = [&](const Eigen::Matrix<float,6,6>& Jw)->float {
    Eigen::JacobiSVD<Eigen::Matrix<float,6,6>> svd(Jw);
    float smax = svd.singularValues()(0);
    float smin = svd.singularValues()(5);
    smin = std::max(smin, 1e-12f);
    return smax / smin;
  };

  auto solve_one_seed = [&](const Eigen::Matrix<float,6,1>& q_seed_in,
                          Eigen::Matrix<float,6,1>& q_out,
                          const char* seed_tag) -> bool
{
    Eigen::Matrix<float,6,1> q_seed = q_seed_in;
    int clamp0 = 0;
    clamp_q(q_seed, &clamp0);

    Eigen::Matrix<float,6,1> q = q_seed;

    Eigen::Matrix<float,6,1> err_w;
    float rot_norm = 0.f, pos_norm = 0.f;
    float cost = compute_err_cost(q, err_w, rot_norm, pos_norm);

    float lam = lambda0;

    Eigen::Matrix<float,6,1> best_q = q;
    float best_cost = cost;
    float best_rot  = rot_norm;
    float best_pos  = pos_norm;

    const float eps_pos_relax = 1e-3f;   // 1mm
    const float eps_rot_relax = 2e-2f;   // ~1.15deg
    const float cost_relax    = 1e-6f;   // 代价很小也可接受

    const float cost_eps = 1e-12f;

    if (IK_DEBUG) {
      std::cout << "[IK] try seed=" << seed_tag
                << " clamp_cnt=" << clamp0
                << " rot=" << rot_norm << " pos=" << pos_norm
                << " cost=" << cost << " lambda0=" << lam << "\n";
    }

    for (int it = 0; it < max_iter; ++it)
    {
      // ---- 强成功条件（严格）----
      if (rot_norm < eps_rot && pos_norm < eps_pos) {
        q_out = q;
        if (IK_DEBUG) std::cout << "[IK] SUCCESS(strict) seed=" << seed_tag << " iter=" << it << "\n";
        return true;
      }

      // ---- 记录 best ----
      if (cost < best_cost) {
        best_cost = cost;
        best_q    = q;
        best_rot  = rot_norm;
        best_pos  = pos_norm;
      }

      Eigen::Matrix<float,6,6> J;
      J.setZero();
      pinocchio::computeFrameJacobian(model_, data_, q, tool_id_, pinocchio::LOCAL, J);

      Eigen::Matrix<float,6,6> Jw = J;
      Jw.topRows<3>()    *= w_rot;
      Jw.bottomRows<3>() *= w_pos;

      float cond = jacobian_condition(Jw);

      Eigen::Matrix<float,6,6> H = Jw.transpose() * Jw;
      H.diagonal().array() += (lam*lam + k_seed*k_seed);

      Eigen::Matrix<float,6,1> g = Jw.transpose() * err_w - k_seed*k_seed * (q - q_seed);
      Eigen::Matrix<float,6,1> dq = H.ldlt().solve(g);

      float max_abs = dq.cwiseAbs().maxCoeff();
      if (max_abs > dq_max) dq *= (dq_max / max_abs);

      bool accepted = false;
      float alpha = 1.0f;

      for (int ls = 0; ls < max_ls; ++ls)
      {
        Eigen::Matrix<float,6,1> q_try = pinocchio::integrate(model_, q, (alpha * dq));
        int clamp_ls = 0;
        clamp_q(q_try, &clamp_ls);

        Eigen::Matrix<float,6,1> err_try;
        float rot_try = 0.f, pos_try = 0.f;
        float cost_try = compute_err_cost(q_try, err_try, rot_try, pos_try);

        // --------- 4) 改：允许“几乎不变但略有改善”的接受（平台期救命）---------
        // 1) 明显下降
        if (cost_try < cost - cost_eps) {
          accepted = true;
        }
        // 2) cost几乎不变，但 rot/pos 至少一个变好（避免 float 下 cost 比较抖）
        else if (std::abs(cost_try - cost) <= cost_eps &&
                (rot_try < rot_norm || pos_try < pos_norm)) {
          accepted = true;
        }

        if (accepted) {
          q = q_try;
          err_w = err_try;
          cost = cost_try;
          rot_norm = rot_try;
          pos_norm = pos_try;

          lam = std::max(lam * 0.5f, lambda_min);
          break;
        }

        alpha *= 0.5f;
      }

      if (IK_DEBUG && (it % 10 == 0)) {
        std::cout << "[IK] seed=" << seed_tag
                  << " it=" << it
                  << " rot=" << rot_norm
                  << " pos=" << pos_norm
                  << " cost=" << cost
                  << " lambda=" << lam
                  << " cond=" << cond
                  << (accepted ? " acc=1" : " acc=0")
                  << "\n";
      }

      if (!accepted) {
        lam = std::min(lam * 10.0f, lambda_max);
        if (IK_DEBUG) std::cout << "[IK] no descent -> increase lambda to " << lam << "\n";

        if (lam >= lambda_max) {
          // --------- 5) 改：lambda顶爆时，不要立刻FAIL，优先返回best ---------
          if (best_pos < eps_pos_relax && best_rot < eps_rot_relax) {
            q_out = best_q;
            if (IK_DEBUG) {
              std::cout << "[IK] SUCCESS(relax-best) seed=" << seed_tag
                        << " best_rot=" << best_rot << " best_pos=" << best_pos
                        << " best_cost=" << best_cost << "\n";
            }
            return true;
          }
          if (best_cost < cost_relax) {
            q_out = best_q;
            if (IK_DEBUG) std::cout << "[IK] SUCCESS(cost-best)\n";
            return true;
          }

          if (IK_DEBUG) {
            std::cout << "[IK] FAIL seed=" << seed_tag
                      << " reason=lambda hit max (stuck near singular/precision plateau)\n";
          }
          break;
        }
      }
    }

    // 迭代结束也给一次 best 的机会
    if (best_pos < eps_pos_relax && best_rot < eps_rot_relax) {
      q_out = best_q;
      if (IK_DEBUG) std::cout << "[IK] SUCCESS(relax-end) seed=" << seed_tag << "\n";
      return true;
    }

    return false;
  };

  Eigen::Matrix<float,6,1> q_seed0 = q_in_out; clamp_q(q_seed0);
  Eigen::Matrix<float,6,1> q_zero  = q_zero_;  clamp_q(q_zero);
  Eigen::Matrix<float,6,1> q_mid   = 0.5f * (q_seed0 + q_zero); clamp_q(q_mid);

  Eigen::Matrix<float,6,1> q_eps = q_seed0;
  q_eps[1] += 0.02f;
  q_eps[2] -= 0.02f;
  clamp_q(q_eps);

  Eigen::Matrix<float,6,1> q_sol;

  if (solve_one_seed(q_seed0, q_sol, "seed_inout") ||
      solve_one_seed(q_mid,   q_sol, "mid(seed,zero)") ||
      solve_one_seed(q_zero,  q_sol, "q_zero") ||
      solve_one_seed(q_eps,   q_sol, "seed_perturb"))
  {
    q_in_out = q_sol;
    return true;
  }

  if (IK_DEBUG) {
    std::cout << "[IK] ALL SEEDS FAILED. target p=" << p_des.transpose()
              << " quat(xyzw)=" << pose(3) << " " << pose(4) << " " << pose(5) << " " << pose(6)
              << "\n";
  }
  return false;
}

bool ArmKinematics::IK_Numerical(const Eigen::Matrix<float,7,1>& pose_xyzw,
                                 Eigen::Matrix<float,6,1>& q_in_out)
{
  // pose: [x y z qx qy qz qw]
  const Eigen::Vector3f p_des = pose_xyzw.head<3>();

  Eigen::Quaternionf q_des(pose_xyzw(6), pose_xyzw(3), pose_xyzw(4), pose_xyzw(5)); // w,x,y,z
  q_des.normalize();

  const pinocchio::SE3Tpl<float> T_des(q_des.toRotationMatrix(), p_des);

  const Eigen::Matrix<float,6,1> q_seed = q_in_out;
  Eigen::Matrix<float,6,1> q = q_in_out;

  const int   max_iter = 150;

  const float eps_ang = 1e-3f;   // rad
  const float eps_pos = 1e-4f;   // m

  const float w_rot = 1.0f;
  const float w_pos = 5.0f;

  float lambda = 1e-1f;
  const float lambda_min = 1e-6f;
  const float lambda_max = 100.0f;

  const float dq_max = 0.15f;

  const float k_seed = 0.05f;

  auto compute_err = [&](const Eigen::Matrix<float,6,1>& q_in,
                         Eigen::Matrix<float,6,1>& err_w,
                         float& rot_norm,
                         float& pos_norm) -> float
  {
    pinocchio::forwardKinematics(model_, data_, q_in);
    pinocchio::updateFramePlacements(model_, data_);
    const pinocchio::SE3Tpl<float>& T_cur = data_.oMf[tool_id_];

    // body error: T_cur^{-1} * T_des
    const pinocchio::SE3Tpl<float> T_err = T_cur.inverse() * T_des;

    // Pinocchio: err = log6(T_err) => Motion = [omega; v]
    Eigen::Matrix<float,6,1> err = pinocchio::log6(T_err).toVector();

    rot_norm = err.head<3>().norm();
    pos_norm = err.tail<3>().norm();

    err.head<3>() *= w_rot;
    err.tail<3>() *= w_pos;

    err_w = err;

    return err_w.squaredNorm();
  };

  // 初始误差
  Eigen::Matrix<float,6,1> err_w;
  float rot_norm = 0.f, pos_norm = 0.f;
  float cost = compute_err(q, err_w, rot_norm, pos_norm);

  for (int it = 0; it < max_iter; ++it)
  {
    if (rot_norm < eps_ang && pos_norm < eps_pos) {
      q_in_out = q;
      return true;
    }

    Eigen::Matrix<float,6,6> J;
    J.setZero();
    pinocchio::computeFrameJacobian(model_, data_, q, tool_id_, pinocchio::LOCAL, J);
    Eigen::Matrix<float,6,6> Jw = J;
    Jw.topRows<3>() *= w_rot;
    Jw.bottomRows<3>() *= w_pos;
    Eigen::Matrix<float,6,6> H = Jw.transpose() * Jw;
    H.diagonal().array() += (lambda*lambda + k_seed*k_seed);

    Eigen::Matrix<float,6,1> g = Jw.transpose() * err_w - k_seed*k_seed * (q - q_seed);

    Eigen::Matrix<float,6,1> dq = H.ldlt().solve(g);

    const float max_abs = dq.cwiseAbs().maxCoeff();
    if (max_abs > dq_max) dq *= (dq_max / max_abs);

    bool accepted = false;
    float alpha = 1.0f;

    for (int ls = 0; ls < 10; ++ls)
    {
      Eigen::Matrix<float,6,1> q_try = q + alpha * dq;

      Eigen::Matrix<float,6,1> err_try_w;
      float rot_try = 0.f, pos_try = 0.f;
      float cost_try = compute_err(q_try, err_try_w, rot_try, pos_try);

      if (cost_try < cost) {
        q = q_try;
        err_w = err_try_w;
        cost = cost_try;
        rot_norm = rot_try;
        pos_norm = pos_try;

        lambda = std::max(lambda * 0.5f, lambda_min);

        accepted = true;
        break;
      }

      alpha *= 0.5f;
    }

    if (!accepted) {
      lambda = std::min(lambda * 10.0f, lambda_max);

      if (lambda >= lambda_max) break;
    }
  }

  return false;
}

Eigen::MatrixXf ArmKinematics::ComputeJacobian(Eigen::Matrix<float, 6, 1> q) {
  Eigen::MatrixXf J = Eigen::MatrixXf::Zero(6, 6);
  pinocchio::computeFrameJacobian(model_, data_, q, tool_id_, pinocchio::LOCAL_WORLD_ALIGNED, J);
  return J;
}

// arm_kinematics.cpp
void ArmKinematics::DebugPrintEEFwd(int decimate)
{
  if (decimate <= 0) decimate = 1;
  if ((debug_cnt_++ % decimate) != 0) return;

  // 确保 data_ 里已经是最新（Update() 里会做 ComputeKinematics / updateFramePlacements）
  const auto &oMf_tool = data_.oMf[tool_id_]; // tool_id_ 对应 ee 或 tool parent frame

  Eigen::Vector3f p = oMf_tool.translation().cast<float>();
  Eigen::Matrix3f R = oMf_tool.rotation().cast<float>();
  Eigen::Quaternionf q(R);
  q.normalize();

  std::cout << "[FK DBG] tool_frame=" << model_.frames[tool_id_].name
            << "  p=" << p.transpose()
            << "  quat(xyzw)=" << q.x() << " " << q.y() << " " << q.z() << " " << q.w()
            << "  q=" << q_.transpose()
            << std::endl;

  // ------- 可选：顺便打印 tool parent frame 对比（如果存在）-------
  const std::string tool_parent_frame = arm_model_config::ToolParentFrame();
  if (model_.existFrame(tool_parent_frame)) {
    pinocchio::FrameIndex tool_parent_id = model_.getFrameId(tool_parent_frame);
    const auto &oMf_parent = data_.oMf[tool_parent_id];
    Eigen::Vector3f parent_pos = oMf_parent.translation().cast<float>();
    std::cout << "         " << tool_parent_frame << " p=" << parent_pos.transpose() << std::endl;
  }
}

Eigen::Matrix<float, 6, 2> ArmKinematics::DifferentialIK(Eigen::Matrix<float, 6, 1> q, Eigen::Matrix<float, 6, 1> vel,
                                                         Eigen::Matrix<float, 6, 1> acc) {
  Eigen::Matrix<float, 6, 6> J = Eigen::Matrix<float, 6, 6>::Zero();
  Eigen::Matrix<float, 6, 6> dJ = Eigen::Matrix<float, 6, 6>::Zero();
  Eigen::Matrix<float, 6, 6> J_inv = Eigen::Matrix<float, 6, 6>::Zero();
  pinocchio::computeFrameJacobian(model_, data_, q, tool_id_, pinocchio::LOCAL_WORLD_ALIGNED, J);
  Eigen::FullPivLU<Eigen::Matrix<float, 6, 6>> LU(J);
  if (LU.isInvertible()) {
    J_inv = J.inverse();
  } else {
    J_inv = J.transpose() * (J * J.transpose() + Eigen::Matrix<float, 6, 6>::Identity() * rou_).inverse();
  }
  Eigen::Matrix<float, 6, 2> joint_vel_acc = Eigen::Matrix<float, 6, 2>::Zero();
  joint_vel_acc.col(0) = J_inv * vel;
  pinocchio::computeJointJacobiansTimeVariation(model_, data_, q, joint_vel_acc.col(0));
  pinocchio::getFrameJacobianTimeVariation(model_, data_, tool_id_, pinocchio::LOCAL_WORLD_ALIGNED, dJ);
  joint_vel_acc.col(1) = J_inv * (acc - dJ * joint_vel_acc.col(0));
  return joint_vel_acc;
}

float ArmKinematics::CheckJointPos(int index, float value) {
  if (value < model_.lowerPositionLimit(index)) {
    std::cout << arm_name_ << " Joint " << index << " Exceeding the Minimum Position!" << std::endl;
    std::cout << "Curr Pos: " << value << ", Min Pos: " << model_.lowerPositionLimit(index) << std::endl;
    return model_.lowerPositionLimit(index);
  }
  if (value > model_.upperPositionLimit(index)) {
    std::cout << arm_name_ << "Joint " << index << " Exceeding the Maximum Position!" << std::endl;
    std::cout << "Curr Pos: " << value << ", Max Pos: " << model_.upperPositionLimit(index) << std::endl;
    return model_.upperPositionLimit(index);
  }
  return value;
}

float ArmKinematics::CheckJointVel(int index, float value) {
  if (value < -model_.velocityLimit(index)) {
    std::cout << "Joint " << index << " Exceeding! Vel: " << value << " | " << -model_.velocityLimit(index) << std::endl;
    return -model_.velocityLimit(index);
  }
  if (value > model_.velocityLimit(index)) {
    std::cout << "Joint " << index << " Exceeding! Vel: " << value << " | " << model_.velocityLimit(index) << std::endl;
    return model_.velocityLimit(index);
  }
  return value;
}

float ArmKinematics::CheckJointTor(int index, float value) {
  if (value < -model_.effortLimit(index)) {
    std::cout << "Joint " << index << " Exceeding the Minimum Torque!" << std::endl;
    return -model_.effortLimit(index);
  }
  if (value > model_.effortLimit(index)) {
    std::cout << "Joint " << index << " Exceeding the Maximum Torque!" << std::endl;
    return model_.effortLimit(index);
  }
  return value;
}

std::string ArmKinematics::GetArmName() { return arm_name_; }

Eigen::VectorXf ArmKinematics::GetJointsPosMax() { return model_.upperPositionLimit; }

Eigen::VectorXf ArmKinematics::GetJointsPosMin() { return model_.lowerPositionLimit; }

Eigen::VectorXf ArmKinematics::GetJointsVelMax() { return model_.velocityLimit; }

Eigen::VectorXf ArmKinematics::GetJointsTorMax() { return model_.effortLimit; }

Eigen::Matrix4f ArmKinematics::GetT0E() const
{
  return T0E_;
}

Eigen::Matrix<float, 7, 1> ArmKinematics::GetTCPPose() { return tcp_pose_; }

Eigen::Matrix<float, 6, 6> ArmKinematics::GetJacobian() { return J_; }

Eigen::Matrix<float, 6, 6> ArmKinematics::GetJacobianDerivative() { return dJ_; }

Eigen::Matrix<float, 6, 1> ArmKinematics::GetJointPosZero() { return q_zero_; }

Eigen::Matrix<float, 6, 1> ArmKinematics::GetJointsPos() { return q_; }

Eigen::Matrix<float, 6, 1> ArmKinematics::GetJointsVel() { return dq_; }

Eigen::Matrix<float, 6, 1> ArmKinematics::GetJointGravity() { return G_; }

Eigen::Matrix<float, 6, 1> ArmKinematics::GetRandomJointsPos() {
  Eigen::Matrix<float, 6, 1> pos = Eigen::Matrix<float, 6, 1>::Zero();
  std::default_random_engine e(time(NULL));
  for (int i = 0; i < pos.size(); i++) {
    std::uniform_real_distribution<double> pos_i(model_.lowerPositionLimit(i), model_.upperPositionLimit(i));
    pos(i) = pos_i(e);
  }
  return pos;
}

Eigen::Matrix4f ArmKinematics::FK_T0E(const Eigen::Matrix<float,6,1>& q) {
  pinocchio::forwardKinematics(model_, data_, q);
  pinocchio::updateFramePlacements(model_, data_);
  const auto& oMf = data_.oMf[tool_id_];
  return oMf.toHomogeneousMatrix().cast<float>();
}

void ArmKinematics::ComputeKinematics() {
  pinocchio::forwardKinematics(model_, data_, q_);
  pinocchio::updateFramePlacements(model_, data_);
  T0E_.block<3, 3>(0, 0) = data_.oMf[tool_id_].rotation();
  T0E_.block<3, 1>(0, 3) = data_.oMf[tool_id_].translation();
  J_.setZero();
  pinocchio::computeFrameJacobian(model_, data_, q_, tool_id_, pinocchio::LOCAL_WORLD_ALIGNED, J_);
  pinocchio::computeJointJacobiansTimeVariation(model_, data_, q_, dq_);
  
  dJ_.setZero();
  pinocchio::getFrameJacobianTimeVariation(model_, data_, tool_id_, pinocchio::LOCAL_WORLD_ALIGNED, dJ_);
  vel_.segment(0, 3) = pinocchio::getFrameVelocity(model_, data_, tool_id_, pinocchio::LOCAL_WORLD_ALIGNED).linear();
  vel_.segment(3, 3) = pinocchio::getFrameVelocity(model_, data_, tool_id_, pinocchio::LOCAL_WORLD_ALIGNED).angular();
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

void ArmKinematics::ComputeTCP() {
  Eigen::Matrix4f TBE = TB0_ * T0E_;
  Eigen::Quaternionf Q(TBE.block<3, 3>(0, 0));
  Q.normalize();
  tcp_pose_ << TBE(0, 3), TBE(1, 3), TBE(2, 3), Q.x(), Q.y(), Q.z(), Q.w();
}
