#ifndef _DDS_INTERFACE_HPP_
#define _DDS_INTERFACE_HPP_

#include "user_command_interface.h"
#include "custom_types.h"
#include "drdds/core/drdds_core.h"

using namespace interface;
using namespace types;

class DdsInterface : public interface::UserCommandInterface {
 protected:
  ChannelMotionState* state_data_sub_;
  ChannelGait* gait_data_sub_;
  ChannelSteer* steer_data_sub_;

 private:
  std::thread monitor_thread_;
  bool monitor_flag_ = true;

 public:
  DdsInterface(types::RobotName robot_name) : UserCommandInterface(robot_name) {
    std::cout << "Using DDS Command Interface" << std::endl;

    state_data_sub_ = new ChannelMotionState(std::bind(&DdsInterface::HandlerState, this, std::placeholders::_1), "/MOTION_STATE", 0);
    gait_data_sub_ = new ChannelGait(std::bind(&DdsInterface::HandlerGait, this, std::placeholders::_1), "/GAIT", 0);
    steer_data_sub_ = new ChannelSteer(std::bind(&DdsInterface::HandlerSteer, this, std::placeholders::_1), "/STEER", 0);
  }

  ~DdsInterface() {}

  void Start() { monitor_thread_ = std::thread(std::bind(&DdsInterface::MonitorSteer, this)); }

  void Stop() {
    monitor_flag_ = false;
    monitor_thread_.join();
  }

  types::UserCommand* GetUserCommand() { return usr_cmd_; }

  void MonitorSteer() {
    while (monitor_flag_) {
      // std::cout << "MonitorSteer working!!!  " << steer_data_sub_->IsUpdate(100) << std::endl;
      // 100ms
      if (!steer_data_sub_->IsUpdate(100)) {
        // std::cout << "steer lost connect!!!" << std::endl;
        usr_cmd_->forward_vel_scale = 0.0;
        usr_cmd_->side_vel_scale = 0.0;
        usr_cmd_->turnning_vel_scale = 0.0;
        usr_cmd_->targetY = 0.0;
        usr_cmd_->targetX = 0.0;
      }
    }
  }

  void HandlerState(const drdds::msg::MotionState* data) {
    usr_cmd_->target_mode = uint8_t(data->data().state());
    std::cout << "target_mode: " << int(usr_cmd_->target_mode) << std::endl;
  }

  void ResetGaitValue() {
    usr_cmd_->bipedal_flag = false;
    usr_cmd_->inv_bipedal_flag = false;
    usr_cmd_->keepYawFlag = false;
    usr_cmd_->flipFlag = false;
    usr_cmd_->jumpFlag = false;
  }

  void HandlerGait(const drdds::msg::Gait* data) {
    usr_cmd_->target_gait = uint8_t(data->data().gait());
    std::cout << "target_gait: " << int(usr_cmd_->target_gait) << std::endl;

    ResetGaitValue();
    switch (usr_cmd_->target_gait) {
      case 4:
        usr_cmd_->bipedal_flag = true;
        usr_cmd_->keepYawFlag = false;
        break;
      case 5:
        usr_cmd_->inv_bipedal_flag = true;
        usr_cmd_->keepYawFlag = false;
        break;
      case 6:
        usr_cmd_->flipFlag = true;
        break;
      case 7:
        usr_cmd_->jumpFlag = true;
        break;
    }
  }

  void HandlerSteer(const drdds::msg::Steer* data) {
    if (data->data().x() != 0 || data->data().y() != 0 || data->data().z() != 0 || data->data().roll() != 0 || data->data().pitch() != 0 ||
        data->data().yaw() != 0) {
      std::cout << "Steer Value: " << data->data().x() << " " << data->data().y() << " " << data->data().z() << " " << data->data().roll() << " "
                << data->data().pitch() << " " << data->data().yaw() << std::endl;
    }

    usr_cmd_->forward_vel_scale = data->data().x();
    usr_cmd_->side_vel_scale = -data->data().y();

    switch (msfb_->GetCurrentGait()) {
      case 1:
      case 2:
      case 4:
      case 5:
      case 9:
        usr_cmd_->turnning_vel_scale = -data->data().yaw();
        break;
      case 3:
      case 8:
        usr_cmd_->turnning_vel_scale = -data->data().yaw();
        usr_cmd_->targetY = data->data().pitch();
        break;
    }
  }
};

#endif  // _DDS_INTERFACE_HPP_
