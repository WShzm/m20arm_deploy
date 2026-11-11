#ifndef _MANIPULATOR_STATE_MACHINE_HPP_
#define _MANIPULATOR_STATE_MACHINE_HPP_

#include "idle_state.hpp"
#include "reset_state.hpp"
#include "joint_damping_state.hpp"
#include "chunk_control_state.hpp"
#include "skill_bridge_state.hpp"
#include "state_base.h"
#include "state_machine_base.h"
#include "arm_control.h"

#include "keyboard_interface.hpp"
#include "retroid_gamepad_interface.hpp"
#include "skydroid_gamepad_interface.hpp"
#include "dds_interface.hpp"
#ifdef USE_SIMULATION
#include "simulation/arm_simulation.h"
#endif
#include "data_streaming.hpp"
#include "hardware/k7_hardware_interface.hpp"
#include "safe_controller.h"

#include <cstdlib>
#include <string>

namespace manipulator {
class ManipulatorStateMachine : public StateMachineBase {
 private:
  std::shared_ptr<StateBase> idle_controller_;
  std::shared_ptr<StateBase> reset_controller_;
  std::shared_ptr<StateBase> chunk_controller_;
  std::shared_ptr<StateBase> skill_bridge_controller_;
  std::shared_ptr<StateBase> recovery_controllers_[4];
  std::shared_ptr<StateBase> joint_damping_controller_;

 public:
  const RobotName robot_name_;
  const RemoteCommandType remote_cmd_type_;

  ManipulatorStateMachine(RobotName robot_name, RemoteCommandType rct)
      : StateMachineBase(RobotType::Manipulator), robot_name_(robot_name), remote_cmd_type_(rct) {
    // robot_name_ = robot_name;
    // remote_cmd_type_ = rct;
  }

  ~ManipulatorStateMachine() {}

  void Start() {
    std::string urdf_path = "";
    if (remote_cmd_type_ == RemoteCommandType::kKeyBoard) {
      uc_ptr_ = std::make_shared<KeyboardInterface>(robot_name_);
    } else if (remote_cmd_type_ == RemoteCommandType::kRetroid) {
      uc_ptr_ = std::make_shared<RetroidGamepadInterface>(12121, robot_name_);
    } else if (remote_cmd_type_ == RemoteCommandType::kSkydroid) {
      uc_ptr_ = std::make_shared<SkydroidGamepadInterface>(12121, robot_name_);
    }else if (remote_cmd_type_ == RemoteCommandType::kDDS) {
      uc_ptr_ = std::make_shared<DdsInterface>(robot_name_);
    } else {
      std::cerr << "error user command interface! " << std::endl;
      exit(0);
    }
    uc_ptr_->SetMotionStateFeedback(&StateBase::msfb_);

    if (robot_name_ == RobotName::K7) {
      // const std::string urdf_path = "/home/ysc/ysc_code/K1C/urdf/K1C.urdf";
#ifdef USE_SIMULATION
      const char* sim_model_env = std::getenv("CM1_SIM_MODEL");
      const std::string sim_model =
          sim_model_env != nullptr && sim_model_env[0] != '\0'
              ? std::string(sim_model_env)
              : std::string("../model/CM1/mjcf/CM1.xml");
      ri_ptr_ = std::make_shared<ArmSimulation>(sim_model, "CM1");
#else
      ri_ptr_ = std::make_shared<K7HardwareInterface>("K7");
#endif
      cp_ptr_ = std::make_shared<ControlParameters>(robot_name_);
    }

    std::shared_ptr<ControllerData> data_ptr = std::make_shared<ControllerData>();
    data_ptr->ri_ptr = ri_ptr_;
    data_ptr->uc_ptr = uc_ptr_;
    data_ptr->cp_ptr = cp_ptr_;
    data_ptr->arm_ptr = std::make_shared<ArmControl>();
    ds_ptr_ = std::make_shared<DataStreaming>(false, false); //CSV 录制的开关,第二个改为true
    ds_ptr_->SetRobotDataSource(ri_ptr_);
    ds_ptr_->SetUserCommandDataSource(uc_ptr_);
    data_ptr->ds_ptr = ds_ptr_;

    sc_ptr_ = std::make_shared<SafeController>(Manipulator, "");
    sc_ptr_->SetRobotDataSource(ri_ptr_);
    sc_ptr_->SetUserCommandDataSource(uc_ptr_);

    du_ptr_ = std::make_shared<MotionDataUpload>();
    du_ptr_->SetMotionStateFeedbackSource(&StateBase::msfb_);
    du_ptr_->SetRobotInterfaceSource(ri_ptr_);
    du_ptr_->SetUserCommandInfaceSource(uc_ptr_);
    idle_controller_ = std::make_shared<IdleState>(robot_name_, "idle_state", data_ptr);
    reset_controller_ = std::make_shared<ResetState>(robot_name_, "reset_state", data_ptr);
    chunk_controller_ = std::make_shared<ChunkControlState>(robot_name_, "chunk_control", data_ptr);
    skill_bridge_controller_ = std::make_shared<SkillBridgeState>(robot_name_, "skill_bridge", data_ptr);
    const auto recovery_runtime = std::static_pointer_cast<SkillBridgeState>(skill_bridge_controller_)->GetRuntime();
    recovery_controllers_[0] = std::make_shared<SkillBridgeState>(robot_name_, "recovery_4678", data_ptr, RobotMotionState::Recovery4678, recovery_runtime);
    recovery_controllers_[1] = std::make_shared<SkillBridgeState>(robot_name_, "recovery_678", data_ptr, RobotMotionState::Recovery678, recovery_runtime);
    recovery_controllers_[2] = std::make_shared<SkillBridgeState>(robot_name_, "recovery_78", data_ptr, RobotMotionState::Recovery78, recovery_runtime);
    recovery_controllers_[3] = std::make_shared<SkillBridgeState>(robot_name_, "recovery_8", data_ptr, RobotMotionState::Recovery8, recovery_runtime);
    joint_damping_controller_ = std::make_shared<JointDampingState>(robot_name_, "joint_damping", data_ptr);

    // current_controller_ = idle_controller_;
    // current_state_name_ = kIdle;
    // next_state_name_ = kIdle;
    // 启动即进入 Reset：上力并保持收起位姿
    current_controller_ = reset_controller_;
    current_state_name_ = kReset;
    next_state_name_ = kReset;

    std::cout << "Controller will be enabled in 3 seconds!!!" << std::endl;
    // std::this_thread::sleep_for(std::chrono::seconds(3)); //for safety

    ri_ptr_->Start();
    uc_ptr_->Start();
    ds_ptr_->Start();
    du_ptr_->Start();
    sc_ptr_->Start();

    current_controller_->OnEnter();
    std::cout << "start finish" << std::endl;
  }

  void Stop() {
    uc_ptr_->Stop();
    ri_ptr_->Stop();
    ds_ptr_->Stop();
  }

  std::shared_ptr<StateBase> GetStateControllerPtr(StateName state_name) {
    switch (state_name) {
      case StateName::kInvalid: {
        return nullptr;
      }
      case StateName::kIdle: {
        return idle_controller_;
      }
      case StateName::kChunkControl: {
        return chunk_controller_;
      }
      case StateName::kJointDamping: {
        return joint_damping_controller_;
      }
      case StateName::kReset: {
        return reset_controller_;
      }
      case StateName::kRecovery4678: return recovery_controllers_[0];
      case StateName::kRecovery678: return recovery_controllers_[1];
      case StateName::kRecovery78: return recovery_controllers_[2];
      case StateName::kRecovery8: return recovery_controllers_[3];
      case StateName::kSkillBridge: {
        return skill_bridge_controller_;
      }
      default: {
        std::cerr << "error state name" << std::endl;
        return joint_damping_controller_;
      }
    }
    return nullptr;
  }
};
};  // namespace manipulator

#endif  // _MANIPULATOR_STATE_MACHINE_HPP_
