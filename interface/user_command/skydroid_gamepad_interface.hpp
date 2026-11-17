#ifndef _SKYDROID_GAMEPAD_INTERFACE_HPP_
#define _SKYDROID_GAMEPAD_INTERFACE_HPP_

#include "user_command_interface.h"
#include "skydroid_gamepad.h"
#include "custom_types.h"

class SkydroidGamepadInterface : public interface::UserCommandInterface {
 private:
  std::shared_ptr<SkydroidGamepad> gamepad_ptr_;
  SkydroidKeys sd_keys_record_, sd_keys_;
  // UserCommand* usr_cmd_;

  bool first_flag_ = true, transform_cmd_flag_ = true;
  std::thread transform_thread_;

 public:
  SkydroidGamepadInterface(int port, types::RobotName robot_name = types::RobotName::Lite3) : UserCommandInterface(robot_name) {
    std::cout << "Using Skydroid Gamepad Command Interface" << std::endl;
    gamepad_ptr_ = std::make_shared<SkydroidGamepad>(port);
  }

  ~SkydroidGamepadInterface() {}

  void Start() {
    std::memset(usr_cmd_, 0, sizeof(types::UserCommand));
    gamepad_ptr_->StartDataThread();
    transform_thread_ = std::thread(std::bind(&SkydroidGamepadInterface::TransformSkydroidToUserCommand, this));
    // usr_cmd_->target_gait = uint8_t(RobotGaitType::ComplexTerrain);
  }

  void Stop() {
    gamepad_ptr_->StopDataThread();
    transform_cmd_flag_ = false;
    transform_thread_.join();
  }

  types::UserCommand* GetUserCommand() { return usr_cmd_; }

  void TransformSkydroidToUserCommand() {
    while (transform_cmd_flag_) {
      sd_keys_ = gamepad_ptr_->GetKeys();
      // PrintGamepadData(&sd_keys_);
      if (first_flag_) {
        sd_keys_record_ = sd_keys_;
        first_flag_ = false;
        continue;
      }
      // std::cout << "axis: " << int(sd_keys_.A) << std::endl;
      usr_cmd_->time_stamp = sd_keys_.time_stamp;
      usr_cmd_->forward_vel_scale = sd_keys_.left_axis_y;
      usr_cmd_->side_vel_scale = -sd_keys_.left_axis_x;

      if (!IsKeysEqual(sd_keys_, sd_keys_record_)) {
        switch (msfb_->GetCurrentState()) {
          case types::RobotMotionState::WaitingForStand:
            if (sd_keys_.A != sd_keys_record_.A) {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::StandingUp);
            }
            break;
          case types::RobotMotionState::StartDamping:
            if (sd_keys_.A != sd_keys_record_.A) {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::StandingUp);
            }
            break;
          case types::RobotMotionState::StandingUp:
            if (sd_keys_.right) {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::RLControlMode);
            }
            if (sd_keys_.C != sd_keys_record_.C) {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::RL2ControlMode);
            }
            if (sd_keys_.D != sd_keys_record_.D) {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::LieDown);
            }
            break;
          case types::RobotMotionState::RLControlMode:
            if (sd_keys_.C != sd_keys_record_.C) {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::RL2ControlMode);
            }
            if (sd_keys_.D != sd_keys_record_.D) {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::LieDown);
            }
            if (sd_keys_.sw2 == 0) {
              usr_cmd_->target_gait = uint8_t(types::RobotGaitType::Platform80);
            } else {
              usr_cmd_->target_gait = uint8_t(types::RobotGaitType::ComplexTerrain);
            }
            usr_cmd_->turnning_vel_scale = -sd_keys_.right_axis_x;
            break;
          case types::RobotMotionState::RL2ControlMode:
            if (sd_keys_.right) {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::RLControlMode);
            }
            if (sd_keys_.D != sd_keys_record_.D) {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::LieDown);
            }
            if (sd_keys_.sw3 == 0) {
              usr_cmd_->turnning_vel_scale = -sd_keys_.right_axis_x;
              usr_cmd_->targetY = sd_keys_.right_axis_y;
            } else if (sd_keys_.sw3 == 2) {
              usr_cmd_->targetX = -sd_keys_.right_axis_x;
              usr_cmd_->targetHeight = sd_keys_.right_axis_y;
            };

            usr_cmd_->bipedal_flag = (sd_keys_.sw1 == 0);
            usr_cmd_->inv_bipedal_flag = ((sd_keys_.sw4) == 0);

            if (usr_cmd_->bipedal_flag | usr_cmd_->inv_bipedal_flag) {
              usr_cmd_->keepYawFlag = false;
            } else {
              usr_cmd_->keepYawFlag = (sd_keys_.sw2 == 0);
            }

            usr_cmd_->flipFlag = bool(sd_keys_.E);
            usr_cmd_->jumpFlag = bool(sd_keys_.F);
            break;
          case types::RobotMotionState::LieDown:
            if (sd_keys_.A != sd_keys_record_.A) {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::StandingUp);
            }
            break;
          default:
            break;
        }
        if (sd_keys_.sw1 == 2 && sd_keys_.sw4 == 2) {
          usr_cmd_->target_mode = uint8_t(types::RobotMotionState::JointDamping);
        }
        sd_keys_record_ = sd_keys_;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  void PrintGamepadData(SkydroidKeys* data) {
    std::cout << "\nAxis value: \t";
    for (auto i : data->axis_values) std::cout << i << ",\t";
    std::cout << "\nSW keys: \t";
    std::cout << bool(data->sw1) << ",\t" << bool(data->sw2) << ",\t" << bool(data->sw3) << ",\t" << bool(data->sw4) << ",\t";
    std::cout << "\nDownside keys: \t";
    std::cout << bool(data->A) << ",\t" << bool(data->B) << ",\t" << bool(data->C) << ",\t" << bool(data->D) << ",\t";
    std::cout << bool(data->E) << ",\t" << bool(data->F) << ",\t" << bool(data->right) << ",\t";
    std::cout << "\n";
  }

 private:
  bool IsKeysEqual(const SkydroidKeys& a, const SkydroidKeys& b) {
    if (a.keys_value != b.keys_value) return false;
    for (int i = 0; i < kAxisChannlSize; ++i) {
      if (a.axis_values[i] != b.axis_values[i]) return false;
    }
    for (int i = 0; i < kSwitchKeysSize; ++i) {
      if (a.switch_keys[i] != b.switch_keys[i]) return false;
    }
    return true;
  }
};

#endif  // _SKYDROID_GAMEPAD_INTERFACE_HPP_
