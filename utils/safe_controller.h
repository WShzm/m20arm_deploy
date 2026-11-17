/**
 * @file safe_controller.hpp
 * @brief safe controller to make robot safe
 * @author mazunwang
 * @version 1.0
 * @date 2024-08-15
 *
 * @copyright Copyright (c) 2024  DeepRobotics
 *
 */

/**
 * 一、关节端
 *      1.关节数据异常（nan值）
 *      2.关节数据不更新
 *      3.关节温度过温
 *      4.驱动器报错
 * 二、imu
 *      1.imu数据异常
 *      2.imu数据不更新
 * 三、电池
 *      1.电池电量过低
 *      2.电池数据不上报？
 *      3.电池温度？
 * 四、手柄
 *      1.手柄断连
 *
 */
#ifndef _SAFE_CONTROLLER_H_
#define _SAFE_CONTROLLER_H_

#include "basic_function.hpp"
#include "robot_interface.h"
#include "user_command_interface.h"

union RobotErrorState {
  struct {
    uint32_t imu_num_error : 1;
    uint32_t imu_update_overtime : 1;
    uint32_t heatbeat_overtime : 1;
    uint32_t driver_error : 1;  //???
    uint32_t motor_heat_warn : 1;
    uint32_t joint_num_error : 1;
    uint32_t joint_update_error : 1;
    uint32_t battery_low_warn : 1;
    uint32_t battery_heat_warn : 1;  //???
    uint32_t cpu_heat_warn : 1;      //???
    uint32_t cpu_freq_warn : 1;      //???
    uint32_t driver_heat_warn : 1;   //???
    uint32_t reserved : 20;
  };
  uint32_t error_code;
};

class SafeController {
 private:
  bool imu_check_flag_ = true;
  bool joint_check_flag_ = true;
  bool cmd_check_flag_ = true;
  bool start_thread_flag_ = false;
  RobotType robot_type_;
  std::shared_ptr<interface::RobotInterface> ri_ptr_;
  std::shared_ptr<interface::UserCommandInterface> uc_ptr_;
  std::thread judge_thread_;
  int run_cnt_ = 0;
  int max_temp_idx_, driver_max_temp_idx_;
  float max_temp_, driver_max_temp_;
  double last_imu_ts_, imu_check_time_;
  double ri_check_time_, last_ri_ts_;
  double last_cmd_ts_, cmd_check_time_;
  double driver_error_ts_;
  double joint_data_error_ts_;
  double current_time_;
  types::UserCommand *usr_cmd_;

  RobotErrorState robot_error_state_;
  uint32_t last_error_code_;
  uint32_t joint_update_state_;
  VecXf last_joint_pos_, last_joint_vel_, last_joint_tau_;
  std::vector<int> joint_data_same_cnt_;
  std::map<uint8_t, uint16_t> error_driver_map_;

 public:
  SafeController(RobotType robot_type, const std::string &path);
  ~SafeController();
  void Start();
  void Run();
  void Stop();
  void SetRobotDataSource(std::shared_ptr<interface::RobotInterface> ri);
  void SetUserCommandDataSource(std::shared_ptr<interface::UserCommandInterface> uc);
  inline uint32_t GetErrorCode() { return robot_error_state_.error_code; }

 private:
  bool IsImuDataNormal();
  bool IsJointDataNormal();
  bool IsDriverStatusNormal();
  bool IsMotorTempertureNormal();
  bool IsDriverTempertureNormal();
  bool IsBatteryNormal();
  bool IsUserCommandNormal();
  void PrintRobotErrorState();
};

#endif  // _SAFE_CONTROLLER_H_