#include "arm_simulation.h"
#include <algorithm>
#include <chrono>

namespace interface {
ArmSimulation::ArmSimulation(const std::string& model_path, const std::string& robot_name)
    : RobotInterface(robot_name, 7) {
  robot_name_string_ = robot_name;
  model_path_ = model_path;
  joint_name_ = {"J1", "J2", "J3", "J4", "J5", "J6", "J7"};
  kp_ = Eigen::VectorXf::Zero(dof_num_);
  kd_ = Eigen::VectorXf::Zero(dof_num_);

  joint_pos_ = Eigen::VectorXf::Zero(dof_num_);
  joint_vel_ = Eigen::VectorXf::Zero(dof_num_);
  joint_tor_ = Eigen::VectorXf::Zero(dof_num_);
  joint_cmd_ = Eigen::MatrixXf::Zero(dof_num_, 5);

  joint_tor_ffd_ = Eigen::VectorXf::Zero(dof_num_);
  joint_pos_cmd_ = Eigen::VectorXf::Zero(dof_num_);
  joint_vel_cmd_ = Eigen::VectorXf::Zero(dof_num_);
  joint_tor_cmd_ = Eigen::VectorXf::Zero(dof_num_);

  std::cout << robot_name_string_ << " Using Mujoco Simulation" << std::endl;
}
ArmSimulation::~ArmSimulation() {}

double ArmSimulation::GetInterfaceTimeStamp() { std::lock_guard<std::mutex> lock(data_mutex_); return run_time_.load(); }

Eigen::VectorXf ArmSimulation::GetJointPosition() { std::lock_guard<std::mutex> lock(data_mutex_); return joint_pos_; }

Eigen::VectorXf ArmSimulation::GetJointVelocity() { std::lock_guard<std::mutex> lock(data_mutex_); return joint_vel_; }

Eigen::VectorXf ArmSimulation::GetJointTorque() { std::lock_guard<std::mutex> lock(data_mutex_); return joint_tor_; }

Eigen::Vector3f ArmSimulation::GetImuRpy() { return Eigen::Vector3f::Zero(); }

Eigen::Vector3f ArmSimulation::GetImuAcc() { return Eigen::Vector3f::Zero(); }

Eigen::Vector3f ArmSimulation::GetImuOmega() { return Eigen::Vector3f::Zero(); }

Eigen::VectorXf ArmSimulation::GetContactForce() { return Eigen::VectorXf::Zero(4); }

void ArmSimulation::SetJointCommand(Eigen::Matrix<float, -1, 5> input) {
  std::lock_guard<std::mutex> lock(data_mutex_);
  joint_cmd_ = input;
}

void ArmSimulation::Start() {
  sim_thread_ = std::thread(std::bind(&ArmSimulation::Run, this));
  for (int i = 0; i < 4000 && run_time_.load() <= 0.0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
}

void ArmSimulation::Stop() {
  start_flag_ = false;
  if (sim_thread_.joinable()) sim_thread_.join();
  if (physics_thread_.joinable()) physics_thread_.join();
}

void ArmSimulation::UpdateProprioceptiveData() {
  Eigen::VectorXd model_pos = Eigen::VectorXd::Zero(dof_num_);
  Eigen::VectorXd model_vel = Eigen::VectorXd::Zero(dof_num_);
  Eigen::VectorXd model_force = Eigen::VectorXd::Zero(dof_num_);
  for (int i = 0; i < dof_num_; i++) {
    model_pos(i) = mj_data->qpos[joint_id_qpos[i]];
    model_vel(i) = mj_data->qvel[joint_id_qvel[i]];
  }
  joint_pos_ = model_pos.cast<float>();
  joint_vel_ = model_vel.cast<float>();
  joint_tor_ = model_force.cast<float>();
}

void ArmSimulation::UpdateCommandData() {
  kp_ = joint_cmd_.col(0);
  //   joint_pos_cmd_ = joint_cmd_.col(1);
  //   kd_ = joint_cmd_.col(2);
  //   joint_vel_cmd_ = joint_cmd_.col(3);
  //   joint_tor_ffd_ = joint_cmd_.col(4);
  //   joint_tor_cmd_ = kp_.cwiseProduct(joint_pos_cmd_ - joint_pos_) + kd_.cwiseProduct(joint_vel_cmd_ - joint_vel_) + joint_tor_ffd_;
  //   for (int i = 0; i < dof_num_; i++) {
  //     mj_data->ctrl[i] = joint_pos_cmd_.cast<double>()(i);
  //   }
  // } else {
  //   kp_ = joint_cmd_.col(0);
  //   joint_pos_cmd_ = joint_cmd_.col(1);
  //   kd_ = joint_cmd_.col(2);
  //   joint_vel_cmd_ = joint_cmd_.col(3);
  //   joint_tor_ffd_ = joint_cmd_.col(4);
  //   joint_tor_cmd_ = kp_.cwiseProduct(joint_pos_cmd_ - joint_pos_) + kd_.cwiseProduct(joint_vel_cmd_ - joint_vel_) + joint_tor_ffd_;
  //   for (int i = 0; i < dof_num_; i++) {
  //     mj_data->ctrl[i] = joint_tor_cmd_.cast<double>()(i);
  //   }
  // }
  kp_ = joint_cmd_.col(0);
  joint_pos_cmd_ = joint_cmd_.col(1);
  kd_ = joint_cmd_.col(2);
  joint_vel_cmd_ = joint_cmd_.col(3);
  joint_tor_ffd_ = joint_cmd_.col(4);
  joint_tor_cmd_ = kp_.cwiseProduct(joint_pos_cmd_ - joint_pos_) + kd_.cwiseProduct(joint_vel_cmd_ - joint_vel_) + joint_tor_ffd_;
  for (int i = 0; i < dof_num_; i++) {
    mj_data->ctrl[i] = joint_tor_cmd_.cast<double>()(i);
  }
}

void ArmSimulation::Run() {
  char error[1000] = "Could not load binary model!";
  std::cout << "Mujoco Model Load Path: " << model_path_ << std::endl;
  mj_model = mj_loadXML(model_path_.c_str(), 0, error, 1000);
  if (!mj_model) {
    std::cerr << "Failed to load MuJoCo model: " << error << std::endl;
    std::terminate();
  }
  if (mj_model->nu != dof_num_ || joint_name_.size() != static_cast<size_t>(dof_num_)) {
    std::cerr << "MuJoCo actuator count or configured joint count does not match the robot." << std::endl;
    std::terminate();
  }
  mj_data = mj_makeData(mj_model);
  gui_ptr = std::make_shared<GUIControl>(mj_model, mj_data);
  gui_ptr->data_mutex = &data_mutex_;
  std::cout << "Simulation timestep: " << mj_model->opt.timestep << std::endl;
  joint_id_qpos.assign(dof_num_, 0);
  joint_id_qvel.assign(dof_num_, 0);
  for (int i = 0; i < dof_num_; i++) {
    int temp_id = mj_name2id(mj_model, mjOBJ_JOINT, joint_name_[i].c_str());
    if (temp_id == -1) {
      std::cerr << joint_name_[i] << " not found in the XML file!" << std::endl;
      std::terminate();
    }
    joint_id_qpos[i] = mj_model->jnt_qposadr[temp_id];
    joint_id_qvel[i] = mj_model->jnt_dofadr[temp_id];
  }
  gui_ptr->Initialize(robot_name_string_.c_str(), false);
  std::cout << "********** Simulation start **********" << std::endl;
  int key_id = mj_model->nkey;
  std::cout << "Frame Key ID: " << key_id << std::endl;
  const int zero_key = mj_name2id(mj_model, mjOBJ_KEY, "zero");
  if (zero_key >= 0) mj_resetDataKeyframe(mj_model, mj_data, zero_key);
  else mj_resetData(mj_model, mj_data);
  mj_forward(mj_model, mj_data);
  gui_ptr->Update();
  UpdateProprioceptiveData();
  run_time_.store(mj_data->time);
  physics_thread_ = std::thread(&ArmSimulation::PhysicsLoop, this);
  using Clock = std::chrono::steady_clock;
  const auto render_period = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1. / 60.));
  auto next_render = Clock::now() + render_period;
  while (start_flag_.load() && !glfwWindowShouldClose(gui_ptr->window)) {
    gui_ptr->Update();
    next_render += render_period;
    std::this_thread::sleep_until(next_render);
  }
  start_flag_ = false;
  gui_ptr->Close();  // GUIControl owns and frees both the model and data.
  mj_data = nullptr;
  mj_model = nullptr;
  std::cout << "********** Simulation end **********" << std::endl;
}

void ArmSimulation::PhysicsLoop() {
  using Clock = std::chrono::steady_clock;
  const auto step_period = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(mj_model->opt.timestep));
  auto last_step = Clock::now();
  constexpr int kMaxCatchupSteps = 2000;
  while (start_flag_.load()) {
    const auto current_time = Clock::now();
    int catchup_steps = 0;
    while (current_time - last_step >= step_period && catchup_steps < kMaxCatchupSteps && start_flag_.load()) {
      last_step += step_period;
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        UpdateCommandData();
        mj_step(mj_model, mj_data);
        UpdateProprioceptiveData();
        run_time_.store(mj_data->time);
      }
      ++catchup_steps;
    }
    if (catchup_steps == kMaxCatchupSteps) last_step = Clock::now();
    std::this_thread::sleep_until(last_step + step_period);
  }
}

void ArmSimulation::PrintContactInfo() {
  for (int i = 0; i < mj_data->ncon; i++) {
    mjContact* con = &mj_data->contact[i];
    // 1. Get the names of the geoms
    const char* name1 = mj_id2name(mj_model, mjOBJ_GEOM, con->geom1);
    const char* name2 = mj_id2name(mj_model, mjOBJ_GEOM, con->geom2);
    // 2. Print the results (check for nullptr if geoms are unnamed)
    printf("Contact %d: %s <-> %s\n", i, name1 ? name1 : "unnamed", name2 ? name2 : "unnamed");
  }
  std::cout << std::string(40, '*') << std::endl;
  for (int i = 0; i < mj_data->ncon; i++) {
    mjContact* c = &mj_data->contact[i];
    const char* c1_name = mj_id2name(mj_model, mjOBJ_BODY, c->geom[0]);
    const char* c2_name = mj_id2name(mj_model, mjOBJ_BODY, c->geom[1]);
    printf("Contact %d: %s <-> %s\n", i, c1_name ? c1_name : "unnamed", c2_name ? c2_name : "unnamed");
    // std::cout << "Contact Number: " << i << " Gemotry 1 ID: " << gem0_id << ", Gemotry 2 ID: " << gem1_id << std::endl;
    // std::cout << "Geometry ID: " << gem0_id << ", Geometry Name: " << gem0_name << std::endl;
    // std::string gem0_name = mj_id2name(mj_model, mjOBJ_GEOM, gem0_id);
    // std::string gem1_name = mj_id2name(mj_model, mjOBJ_GEOM, gem0_id);
    // std::cout << "Contact Number: " << i << "Between " << gem0_name << " and " << gem1_name << std::endl;
  }
}
};  // namespace interface
