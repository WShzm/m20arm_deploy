/**
 * @file state_machine_base.h
 * @brief state machine base class for different robot state machine control
 * @author mazunwang
 * @version 1.0
 * @date 2024-08-07
 *
 * @copyright Copyright (c) 2024  DeepRobotics
 *
 */

#ifndef STATE_MACHINE_BASE_H_
#define STATE_MACHINE_BASE_H_

#include <bitset>
#include "state_base.h"
#include "safe_controller.h"
#include "motion_data_upload.hpp"
#include "motion_data_publish.hpp"
// #include "dr_logger.hpp"
#include "log4cplus_dr/dr_logger.hpp"
#include <filesystem>

class StateMachineBase {
 private:
  DrLogger state_logger, error_logger;

 public:
  const RobotType robot_type_;
  // const RobotName robot_name_;
  // const RemoteCommandType remote_cmd_type_;

  int run_cnt_ = 0;
  double time_record_ = 0;

  std::shared_ptr<UserCommandInterface> uc_ptr_;
  std::shared_ptr<RobotInterface> ri_ptr_;
  std::shared_ptr<ControlParameters> cp_ptr_;
  std::shared_ptr<DataStreaming> ds_ptr_;
  std::shared_ptr<SafeController> sc_ptr_;
  std::shared_ptr<MotionDataUpload> du_ptr_;
  std::shared_ptr<MotionDataPublish> dp_ptr_;
  std::shared_ptr<StateBase> current_controller_;
  StateName current_state_name_, next_state_name_;

 public:
  StateMachineBase(const RobotType& robot_type) : robot_type_(robot_type), state_logger("State"), error_logger("Error") {
    // DrLogger::initialize("CR1", "../log/", "/home/ysc/cm1_deploy/log/conf/log.properties");
    std::filesystem::path current_path = std::filesystem::current_path();
    std::filesystem::path parent_path = current_path.parent_path();
    std::filesystem::path log_path = parent_path / "log";
    std::filesystem::path log_config_path = parent_path / "config" / "log.properties";
    DrLogger::initialize("K7", log_path.string(), log_config_path.string());
  }

  virtual ~StateMachineBase() {}

  virtual void Start() = 0;

  virtual void Run() {
    int cnt = 0;
    while (true) {
      cnt++;
      ri_ptr_->RefreshRobotData();
      // std::cout<<ri_ptr_->GetInterfaceTimeStamp()<<std::endl;
      if (ri_ptr_->GetInterfaceTimeStamp() != time_record_) {
        time_record_ = ri_ptr_->GetInterfaceTimeStamp();
        current_controller_->Run();
        // if(current_controller_->LoseControlJudge()) next_state_name_ = StateName::kJointDamping;
        // else
        next_state_name_ = current_controller_->GetNextStateName();
        // std::cout << current_controller_ -> state_name_ << std::endl;
        // mdr = uint8_t(next_state_name_);
        if (next_state_name_ != current_state_name_) {
          current_controller_->OnExit();
          std::cout << current_controller_->state_name_ << " ------------> ";
          current_controller_ = GetStateControllerPtr(next_state_name_);
          std::cout << current_controller_->state_name_ << std::endl;
          current_controller_->OnEnter();
          current_state_name_ = next_state_name_;
        }
        ++run_cnt_;
        ds_ptr_->InsertScopeData(0, StateBase::msfb_.GetCurrentState());
        ds_ptr_->InsertScopeData(1, StateBase::msfb_.GetCurrentGait());
        ds_ptr_->InsertScopeData(2, sc_ptr_->GetErrorCode());
        ds_ptr_->InsertScopeData(3, uc_ptr_->GetUserCommand()->target_gait);
      }
      std::this_thread::sleep_for(std::chrono::microseconds(500));  // 休眠500us
      if (cnt % 2 == 0) {
        // if (sc_ptr_->GetErrorCode() > 0) {
        LogRecord();  //wdh 原来是2000Hz
      }
    }
  }
  virtual void Stop() = 0;

  virtual std::shared_ptr<StateBase> GetStateControllerPtr(StateName state_name) = 0;

  // 将Eigen::VectorXf转换成字符串
  template <typename T>
  std::string vectorToString(T vec) {
    std::stringstream ss;
    for (int i = 0; i < vec.size(); ++i) {
      ss << vec[i];
      if (i < vec.size() - 1) {
        ss << ", ";  // 在元素之间添加空格
      }
    }
    return ss.str();
  }

  std::string intToBinary(int num) {
    std::bitset<32> bits(num);  // 假设 int 是 32 位
    std::string binary = bits.to_string();
    // 去掉前导零
    size_t first_one = binary.find('1');
    if (first_one != std::string::npos) {
      binary = binary.substr(first_one);
    } else {
      binary = "0";  // 如果全是0
    }
    return binary;
  }

  void LogRecord() {
    state_logger.info(std::to_string(StateBase::msfb_.GetCurrentState()));
    error_logger.info(intToBinary(sc_ptr_->GetErrorCode()));
  }
};

#endif
