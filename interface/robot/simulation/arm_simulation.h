#ifndef _ARM_SIMULATION_H_
#define _ARM_SIMULATION_H_

#include <mujoco/mujoco.h>
#include <mutex>
#include "gui_control.h"
#include "robot_interface.h"
#include "basic_function.hpp"

namespace interface {
class ArmSimulation : public RobotInterface {
 private:
  std::string robot_name_string_;
  std::atomic<double> run_time_{0.};
  Eigen::VectorXf joint_pos_, joint_vel_, joint_tor_, kp_, kd_;
  Eigen::VectorXf joint_pos_cmd_, joint_vel_cmd_, joint_tor_cmd_, joint_tor_ffd_;
  std::vector<int> joint_id_qpos, joint_id_qvel;
  std::string model_path_;
  std::vector<std::string> joint_name_;
  std::shared_ptr<GUIControl> gui_ptr;
  std::thread sim_thread_;
  std::thread physics_thread_;
  mutable std::mutex data_mutex_;
  mjModel* mj_model = nullptr;
  mjData* mj_data = nullptr;

 public:
  ArmSimulation(const std::string& model_path, const std::string& robot_name = "CM1");
  ~ArmSimulation();
  double GetInterfaceTimeStamp() override;
  Eigen::VectorXf GetJointPosition() override;
  Eigen::VectorXf GetJointVelocity() override;
  Eigen::VectorXf GetJointTorque() override;
  Eigen::Vector3f GetImuRpy() override;
  Eigen::Vector3f GetImuAcc() override;
  Eigen::Vector3f GetImuOmega() override;
  Eigen::VectorXf GetContactForce() override;
  void SetJointCommand(Eigen::Matrix<float, -1, 5> input) override;
  void ResetJointError() override {}
  void Start() override;
  void Stop() override;
  void UpdateProprioceptiveData();
  void UpdateCommandData();
  void Run();
  void PhysicsLoop();
  void PrintContactInfo();
};
};  // namespace interface

#endif  // _ARM_SIMULATION_H_
