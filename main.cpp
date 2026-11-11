#include "manipulator_state_machine.hpp"

#include "log4cplus_dr/dr_logger.hpp"
#include "drdds/core/drdds_core.h"

#include <iostream>
#include <filesystem>

using namespace types;
MotionStateFeedback StateBase::msfb_ = MotionStateFeedback();

int main() {
  // 统一资源基准，避免依赖启动命令的工作目录。
  try {
    std::filesystem::current_path(std::filesystem::canonical("/proc/self/exe").parent_path());
  } catch (const std::filesystem::filesystem_error& error) {
    std::cerr << "设置程序工作目录失败：" << error.what() << std::endl;
    return 1;
  }
  std::cout << "State Machine Start Running" << std::endl;
  DrDDSManager::Init({0}, "eno1");
  const char* interface_env = std::getenv("CM1_COMMAND_INTERFACE");
  const RemoteCommandType command_interface =
      interface_env != nullptr && std::string(interface_env) == "keyboard" ? RemoteCommandType::kKeyBoard
                                                                           : RemoteCommandType::kDDS;
  std::cout << "Command interface: " << (command_interface == RemoteCommandType::kKeyBoard ? "keyboard" : "dds")
            << std::endl;
  std::shared_ptr<StateMachineBase> fsm =
      std::make_shared<manipulator::ManipulatorStateMachine>(RobotName::K7, command_interface);
  // std::shared_ptr<StateMachineBase> fsm = std::make_shared<qw::QWStateMachine>(RobotName::K1W, RemoteCommandType::kSkydroid);
  // std::shared_ptr<StateMachineBase> fsm = std::make_shared<qw::QWStateMachine>(RobotName::K1W, RemoteCommandType::kDDS);
  // std::shared_ptr<StateMachineBase> fsm = std::make_shared<qw_arm::QWArmStateMachine>(RobotName::M20Arm, RemoteCommandType::kKeyBoard);
  // std::shared_ptr<StateMachineBase> fsm = std::make_shared<qw::QWStateMachine>(RobotName::M20, RemoteCommandType::kKeyBoard);
  fsm->Start();
  fsm->Run();
  fsm->Stop();
  return 0;
}
