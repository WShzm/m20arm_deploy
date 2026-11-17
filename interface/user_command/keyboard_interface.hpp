#ifndef _KEYBOARD_INTERFACE_HPP_
#define _KEYBOARD_INTERFACE_HPP_

#include "custom_types.h"
#include "user_command_interface.h"
#include "drdds/core/drdds_core.h"
#include "basic_function.hpp"
#include <cstdio>
#include <functional>
#include <memory>
#include <mutex>
#include <termios.h>

#define AXIS_STEP 0.1

class KeyboardInterface : public interface::UserCommandInterface {
 private:
  bool start_thread_flag_;
  std::thread keyboard_thread_;

  // 用于串行化 DDS 回调与键盘线程对 target_mode 的写入。
  std::mutex cmd_mutex_;
  std::unique_ptr<ChannelInt32> agent_start_sub_;
  std::unique_ptr<ChannelInt32> agent_result_sub_;

 public:
  KeyboardInterface(types::RobotName robot_name) : UserCommandInterface(robot_name) {
    std::cout << "Using Keyboard Command Interface" << std::endl;
  }

  ~KeyboardInterface() {}

  void Start() {
    std::memset(usr_cmd_, 0, sizeof(types::UserCommand));
    agent_start_sub_ = std::make_unique<ChannelInt32>(
        std::bind(&KeyboardInterface::HandlerAgentStart, this, std::placeholders::_1), "/agent_start", 0);
    agent_result_sub_ = std::make_unique<ChannelInt32>(
        std::bind(&KeyboardInterface::HandlerAgentResult, this, std::placeholders::_1), "/agent_result", 0);
    start_thread_flag_ = true;
    keyboard_thread_ = std::thread(std::bind(&KeyboardInterface::Run, this));
  }

  void Stop() { start_thread_flag_ = false; }

  types::UserCommand* GetUserCommand() { return usr_cmd_; }

 private:
  void HandlerAgentStart(const std_msgs::msg::Int32* data) {
    if (!data || data->data() != 1) {
      return;
    }
    // 与键盘 'z' 置为 ChunkControl 的状态一致（同Run()）。
    const uint8_t state = msfb_->GetCurrentState();
    if (state != uint8_t(types::RobotMotionState::WaitingForStand) &&
        state != uint8_t(types::RobotMotionState::StartDamping) &&
        state != uint8_t(types::RobotMotionState::LieDown) &&
        state != uint8_t(types::RobotMotionState::Reset)) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      usr_cmd_->target_mode = uint8_t(types::RobotMotionState::ChunkControl);
    }
    std::cout << "[AgentBridge] 收到/agent_start=1 -> ChunkControl" << std::endl;
  }

  void HandlerAgentResult(const std_msgs::msg::Int32* data) {
    if (!data || data->data() != 1) {
      return;
    }
    // 与键盘 'd' 置为 Reset 的状态一致（同Run()）。
    const uint8_t state = msfb_->GetCurrentState();
    if (state != uint8_t(types::RobotMotionState::WaitingForStand) &&
        state != uint8_t(types::RobotMotionState::ChunkControl)) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      usr_cmd_->target_mode = uint8_t(types::RobotMotionState::Reset);
    }
    std::cout << "[AgentBridge] 收到/agent_result=1 -> Reset" << std::endl;
  }

  void Run() {
    struct termios oldt, newt;
    tcgetattr(STDIN_FILENO, &oldt);
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);

    char input;
    double forward_time_record = GetCurrentTimeStamp();
    double side_time_record = GetCurrentTimeStamp();
    double turnning_time_record = GetCurrentTimeStamp();
    double policy_replay_toggle_time_record = -1e9;
    double policy_capture_time_record = -1e9;
    std::cout << "Start Keyboard Listening" << std::endl;
    while (start_thread_flag_) {
      // std::cout << "time: " << usr_cmd_->time_stamp << std::endl;
      usr_cmd_->time_stamp = GetCurrentTimeStamp();
      if (read(STDIN_FILENO, &input, 1) != -1) {
        // 与 DDS 回调（另一个输入源）串行化命令写入。
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        double current_time = GetCurrentTimeStamp();
        // std::cout << "input: " << input << std::endl;
        if (input == 'r') {
          usr_cmd_->target_mode = uint8_t(types::RobotMotionState::JointDamping);
        }
        // usr_cmd_->down_shift = false;
        // usr_cmd_->up_shift = false;
        switch (msfb_->GetCurrentState()) {
          case types::RobotMotionState::WaitingForStand:
            if (input == 'z') {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::ChunkControl);
            } else if(input == 'd') {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::Reset);
            }
            break;
          case types::RobotMotionState::StartDamping:
            if (input == 'z') {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::ChunkControl);
            }
            break;
          case types::RobotMotionState::ChunkControl:
            if (input == 'x') {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::WaitingForStand);
            }
            if (input == 'c') {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::RLControlMode);
            }
            if (input == 'l') {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::LieDown);
            }
            if (input == 't') {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::RL2ControlMode);
            }
            if (input == 'd') {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::Reset);
            }
            if (input == 'f') {
              usr_cmd_->target_mode = uint8_t(RobotMotionState::Grasp);
            }
            if (input == 'v' && current_time - policy_replay_toggle_time_record > 1500.) {
              policy_replay_toggle_time_record = current_time;
              ++usr_cmd_->policy_replay_toggle_seq;
              std::cout << "[Keyboard] OpenPI replay toggle seq="
                        << usr_cmd_->policy_replay_toggle_seq << std::endl;
            }
            if (input == 'p' && current_time - policy_capture_time_record > 500.) {
              policy_capture_time_record = current_time;
              ++usr_cmd_->policy_capture_seq;
              std::cout << "[Keyboard] TestState camera capture seq="
                        << usr_cmd_->policy_capture_seq << std::endl;
            }
            break;
          case types::RobotMotionState::LieDown:
            if (input == 'z') {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::ChunkControl);
            }
            break;
          case types::RobotMotionState::Reset:
            if (input == 'z') {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::ChunkControl);
            }else  if(input == 'x') {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::WaitingForStand);
            }
            break;
          case types::RobotMotionState::CarMove:
          case types::RobotMotionState::RLControlMode:
            if (input == 't') {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::RL2ControlMode);
            }
            if (input == 'l') {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::LieDown);
            }
            if (input == 'w') {
              usr_cmd_->forward_vel_scale += AXIS_STEP;
              forward_time_record = current_time;
            } else if (input == 's') {
              usr_cmd_->forward_vel_scale -= AXIS_STEP;
              forward_time_record = current_time;
            }

            if (input == 'a') {
              usr_cmd_->side_vel_scale += AXIS_STEP;
              side_time_record = current_time;
            } else if (input == 'd') {
              usr_cmd_->side_vel_scale -= AXIS_STEP;
              side_time_record = current_time;
            }

            if (input == 'q') {
              usr_cmd_->turnning_vel_scale += AXIS_STEP;
              turnning_time_record = current_time;
            } else if (input == 'e') {
              usr_cmd_->turnning_vel_scale -= AXIS_STEP;
              turnning_time_record = current_time;
            }

            if (input == ' ') {
              usr_cmd_->up_shift = true;
            } else if (input == 'b') {
              usr_cmd_->down_shift = true;
            }

            if (current_time - forward_time_record > 300.) usr_cmd_->forward_vel_scale = 0;
            if (current_time - side_time_record > 300.) usr_cmd_->side_vel_scale = 0;
            if (current_time - turnning_time_record > 300.) usr_cmd_->turnning_vel_scale = 0;

            ClipNumber(usr_cmd_->forward_vel_scale, -1., 1.);
            ClipNumber(usr_cmd_->side_vel_scale, -1., 1.);
            ClipNumber(usr_cmd_->turnning_vel_scale, -1., 1.);
            if (input == 'f') {
              usr_cmd_->target_mode = uint8_t(RobotMotionState::Grasp);
            }
            break;
          case types::RobotMotionState::RL2ControlMode:
            if (input == 'c') {
              usr_cmd_->target_mode = uint8_t(types::RobotMotionState::RLControlMode);
            }
            if (input == 'w') {
              usr_cmd_->forward_vel_scale += AXIS_STEP;
              forward_time_record = current_time;
            } else if (input == 's') {
              usr_cmd_->forward_vel_scale -= AXIS_STEP;
              forward_time_record = current_time;
            }

            if (input == 'a') {
              usr_cmd_->side_vel_scale += AXIS_STEP;
              side_time_record = current_time;
            } else if (input == 'd') {
              usr_cmd_->side_vel_scale -= AXIS_STEP;
              side_time_record = current_time;
            }

            if (input == 'q') {
              usr_cmd_->turnning_vel_scale += AXIS_STEP;
              turnning_time_record = current_time;
            } else if (input == 'e') {
              usr_cmd_->turnning_vel_scale -= AXIS_STEP;
              turnning_time_record = current_time;
            }

            if (input == ' ') {
              usr_cmd_->up_shift = true;
            } else if (input == 'b') {
              usr_cmd_->down_shift = true;
            }

            if (input == 'f') {
              usr_cmd_->locomotion_mode = 1;
            } else if (input == 'g') {
              usr_cmd_->locomotion_mode = 0;
            } else if (input == 'y') {
              usr_cmd_->locomotion_mode = 2;
            } else if (input == 'u') {
              usr_cmd_->locomotion_mode = 3;
            } else if (input == 'i') {
              usr_cmd_->locomotion_mode = 4;
            }
            if (input == 'o') {
              usr_cmd_->flip += 1;
              if (usr_cmd_->flip > 1) {
                usr_cmd_->flip = -1;
              }
              std::cout << "flip: " << usr_cmd_->flip << std::endl;
            } else if (input == 'p') {
              usr_cmd_->flip -= 1;
              if (usr_cmd_->flip < -1) {
                usr_cmd_->flip = 1;
              }
              std::cout << "flip: " << usr_cmd_->flip << std::endl;
            }

            if (input == 'h') {
              usr_cmd_->start_flip = true;
            } else if (input == 'j') {
              usr_cmd_->start_flip = false;
            }

            if (current_time - forward_time_record > 300.) usr_cmd_->forward_vel_scale = 0;
            if (current_time - side_time_record > 300.) usr_cmd_->side_vel_scale = 0;
            if (current_time - turnning_time_record > 300.) usr_cmd_->turnning_vel_scale = 0;

            ClipNumber(usr_cmd_->forward_vel_scale, -1., 1.);
            ClipNumber(usr_cmd_->side_vel_scale, -1., 1.);
            ClipNumber(usr_cmd_->turnning_vel_scale, -1., 1.);
            break;
          case RobotMotionState::Grasp:
            if (input == 'w') {
              usr_cmd_->forward_vel_scale += AXIS_STEP;
              forward_time_record = current_time;
            } else if (input == 's') {
              usr_cmd_->forward_vel_scale -= AXIS_STEP;
              forward_time_record = current_time;
            }

            if (input == 'a') {
              usr_cmd_->side_vel_scale += AXIS_STEP;
              side_time_record = current_time;
            } else if (input == 'd') {
              usr_cmd_->side_vel_scale -= AXIS_STEP;
              side_time_record = current_time;
            }

            if (input == 'q') {
              usr_cmd_->turnning_vel_scale += AXIS_STEP;
              turnning_time_record = current_time;
            } else if (input == 'e') {
              usr_cmd_->turnning_vel_scale -= AXIS_STEP;
              turnning_time_record = current_time;
            }

            if (current_time - forward_time_record > 300.) usr_cmd_->forward_vel_scale = 0;
            if (current_time - side_time_record > 300.) usr_cmd_->side_vel_scale = 0;
            if (current_time - turnning_time_record > 300.) usr_cmd_->turnning_vel_scale = 0;

            ClipNumber(usr_cmd_->forward_vel_scale, -1., 1.);
            ClipNumber(usr_cmd_->side_vel_scale, -1., 1.);
            ClipNumber(usr_cmd_->turnning_vel_scale, -1., 1.);
            if (input == 'l') {
              usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
            }
            break;
          default:
            break;
        }
      }
      // std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
  }

  double GetCurrentTimeStamp() {
    static timespec startup_timestamp;
    timespec now_timestamp;
    if (startup_timestamp.tv_sec + startup_timestamp.tv_nsec == 0) {
      clock_gettime(CLOCK_MONOTONIC, &startup_timestamp);
    }
    clock_gettime(CLOCK_MONOTONIC, &now_timestamp);
    return (now_timestamp.tv_sec - startup_timestamp.tv_sec) * 1e3 + (now_timestamp.tv_nsec - startup_timestamp.tv_nsec) / 1e6;
  }
};

#endif  // _KEYBOARD_INTERFACE_HPP_
