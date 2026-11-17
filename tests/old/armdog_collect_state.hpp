#ifndef ARMDOG_COLLECT_STATE_HPP_
#define ARMDOG_COLLECT_STATE_HPP_

#include <atomic>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>
#include <Eigen/Core>

#include "armdog_observation_snapshot.h"

// 重量级依赖全部隔离在这里（DDS + HDF5 + RealSense）
#include "armdog_recorder.h"
#include "vr_data.h"
#include "teleoperation.h"     // 提供 TELEOP_GRIPPER_JOINT_MIN/MAX 常量

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>

using namespace Trajectory;

// 前向声明，避免将 armdog_recorder.h（含 DDS/HDF5/RealSense）拉入所有编译单元
namespace utils { class ArmDogRecorder; }

namespace manipulator {

/**
 * ArmDogCollectState — 臂狗遥操数采辅助类
 *
 * 职责：
 *   - 管理 ArmDogRecorder 的生命周期（Init / Finish）
 *   - 每帧检测 VR 按键（A=录制开关，B=删除）
 *   - 每 kRecordDecimateN 帧向 ArmDogRecorder 喂入一帧臂状态
 *     （dog_pose / 图像由 ArmDogRecorder 自己通过 DDS + RealSense 采集）
 *
 * 注意：
 *   ArmDogRecorder 已在后台订阅 DDS 并拉取 RealSense，
 *   本类只负责注入控制循环侧的关节状态数据，
 *   以及转发遥操 action 用于对齐监督学习标签。
 *
 * DOF 布局（与 ArmDogRecorder 对应）：
 *   joint[0..5] = 6DOF 臂，joint[6] = 夹爪
 */
class ArmDogCollectState {
 public:
  ArmDogCollectState() {}

  ~ArmDogCollectState() = default;

  // 进入状态时调用：创建 ArmDogRecorder（同时启动 DDS 订阅和 RealSense）
  void Init() {
    std::cout << "\n========================================\n"
              << "  [ArmDogCollect] Init: starting collect thread\n"
              << "========================================\n";
    prev_record_btn_ = false;
    prev_delete_btn_ = false;
    collect_running_.store(true);
    collect_thread_ = std::thread(&ArmDogCollectState::CollectLoop, this);
  }

  bool IsRecording() const {
    std::lock_guard<std::mutex> lock(recorder_mutex_);
    return recorder_ptr_ && recorder_ptr_->IsRecording();
  }

  bool GetLatestPolicyObservation(utils::PolicyObservationSnapshot& out,
                                  bool require_front_camera,
                                  bool require_leg_state = false) const {
    std::shared_ptr<utils::ArmDogRecorder> rec;
    {
      std::lock_guard<std::mutex> lock(recorder_mutex_);
      rec = recorder_ptr_;
    }
    if (!rec) {
      out = utils::PolicyObservationSnapshot{};
      out.fallback_reason = "recorder_not_ready";
      return false;
    }
    return rec->GetLatestPolicyObservation(out, require_front_camera,
                                           require_leg_state);
  }

  // 退出状态时调用：通知数采线程退出，等待结束
  // 只发信号，不阻塞控制循环；collect_thread_ 会在后台自行完成录制收尾和 recorder 销毁
  void Finish() {
    collect_running_.store(false);
    if (collect_thread_.joinable()) collect_thread_.detach();
  }

  /**
   * 每个遥操周期调用一次（1000Hz）
   *   arm_q/v/tau        — 6维臂关节实际状态（joint 0~5）
   *   action_q           — 6维目标关节位置（teleop 或 policy action）
   *   gripper_cmd_pos    — 夹爪指令位置（rad）
   *   gripper_tele_target— 遥操夹爪目标（rad，来自 Teleoperation）
   */
  // Update() 由控制循环（主线程）调用，只做数据投递
  void Update(const Eigen::Ref<const Eigen::VectorXf>& arm_q,
              const Eigen::Ref<const Eigen::VectorXf>& arm_v,
              const Eigen::Ref<const Eigen::VectorXf>& arm_tau,
              const Eigen::Ref<const Eigen::VectorXf>& action_q,
              float gripper_cmd_pos,
              float gripper_actual_pos) {
    // qpos: 实际关节位置 [arm(0..5), gripper_actual归一化(0=开,1=合)]
    std::array<float, 7> qpos;
    for (int i = 0; i < 6; ++i) qpos[i] = arm_q(i);
    qpos[6] = NormalizeGripper(gripper_actual_pos);

    // action: 目标位置 [action_q(0..5), gripper_cmd归一化(0=开,1=合)]
    std::array<float, 7> action;
    for (int i = 0; i < 6; ++i) action[i] = action_q(i);
    action[6] = NormalizeGripper(gripper_cmd_pos);

    std::array<float, 6> vel;
    std::array<float, 6> tau;
    for (int i = 0; i < 6; ++i) { vel[i] = arm_v(i); tau[i] = arm_tau(i); }

    // nav_cmd: 底座速度指令，直接从 VrData 读取
    std::array<float, 3> nav_cmd;
    nav_cmd[0] = static_cast<float>( VrData::left_axis_[1]);   // x_vel
    nav_cmd[1] = static_cast<float>(-VrData::left_axis_[0]);   // y_vel
    nav_cmd[2] = static_cast<float>(-VrData::right_axis_[0]);  // yaw_vel

    std::lock_guard<std::mutex> lock(recorder_mutex_);
    if (!recorder_ptr_) return;
    recorder_ptr_->FeedMotorData(qpos.data(), action.data(), vel.data(), tau.data(), nav_cmd.data());
  }

 private:
  // 数采管理线程：创建 recorder（内含 camera/record 子线程）+ 按键轮询
  std::thread collect_thread_;
  std::atomic<bool> collect_running_{false};

  // recorder 由 collect_thread_ 内部创建和销毁，主线程只通过指针投递数据
  std::shared_ptr<utils::ArmDogRecorder> recorder_ptr_;
  mutable std::mutex recorder_mutex_;

  // 按键状态（仅在 collect_thread_ 内访问）
  bool prev_record_btn_{false};
  bool prev_delete_btn_{false};

  // 两台 RealSense 相机序列号。
  // 必须填写 rs-enumerate-devices 输出里的 "Serial Number"，
  // 不能填 "Asic Serial Number" 或 "Firmware Update Id"。
  // 空字符串表示：腕部=自动选第一个，全局=禁用
  static constexpr const char* kSerialWrist  = "239722072098";
  static constexpr const char* kSerialGlobal = "337122072801";
  static constexpr const char* kSerialFront  = "347522071011";

  static std::string GetEnvString(const char* name, const char* fallback) {
    const char* value = std::getenv(name);
    if (value == nullptr || value[0] == '\0') return fallback;
    return value;
  }

  // ── 数采管理线程 ──────────────────────────────────────────────────────────────
  // 职责：创建 recorder（内部启动 camera_thread_ + record_thread_），
  //       按 50Hz 轮询 VR 按键，退出时安全关闭 recorder。
  // 主线程（遥操）只通过 FeedMotorData 投递数据，两者仅共享 motor_buf_ mutex。
  void CollectLoop() {
    // 在数采线程内创建 recorder，camera/record 子线程随之启动
    {
      std::lock_guard<std::mutex> lock(recorder_mutex_);
      const std::string serial_wrist = GetEnvString("ARMDOG_WRIST_SERIAL", kSerialWrist);
      const std::string serial_global = GetEnvString("ARMDOG_GLOBAL_SERIAL", kSerialGlobal);
      std::string camera_mode = GetEnvString("OPENPI_CAMERA_MODE", "triple");
      std::transform(camera_mode.begin(), camera_mode.end(), camera_mode.begin(),
                     [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      const std::string serial_front = camera_mode == "triple"
          ? GetEnvString("ARMDOG_FRONT_SERIAL", kSerialFront)
          : std::string();
      recorder_ptr_ = std::make_shared<utils::ArmDogRecorder>(
          "", serial_wrist, serial_global, serial_front);
    }

    std::cout << "  [ArmDogCollect] recorder ready.\n"
              << "  Press VR Right-A to START/STOP recording\n"
              << "  Press VR Right-B to DELETE last episode\n"
              << "========================================\n\n";

    // 按键轮询 50Hz
    while (collect_running_.load()) {
      ButtonTick();
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    // 退出：先停录，再销毁 recorder（camera/record 子线程随之 join）
    std::lock_guard<std::mutex> lock(recorder_mutex_);
    if (recorder_ptr_) {
      if (recorder_ptr_->IsRecording()) {
        recorder_ptr_->ToggleRecording();
      }
      recorder_ptr_.reset();
    }
  }

  // 单次按键检测，仅在 CollectLoop 内调用
  void ButtonTick() {
    std::shared_ptr<utils::ArmDogRecorder> rec;
    {
      std::lock_guard<std::mutex> lock(recorder_mutex_);
      rec = recorder_ptr_;
    }
    if (!rec) return;

    static int dbg_cnt = 0;
    if (dbg_cnt++ % 100 == 0) {
      std::cout << "[BTN] A=" << VrData::right_primarybtn_.load()
                << " B=" << VrData::right_secondarybtn_.load()
                << " grip=" << VrData::right_grip_.load()
                << " recording=" << rec->IsRecording() << "\n";
    }

    const bool record_btn = VrData::right_primarybtn_.load();
    if (record_btn && !prev_record_btn_) {
      rec->ToggleRecording();
      if (rec->IsRecording()) {
        std::cout << "\033[1;32m\n*** RECORDING STARTED ***\n\033[0m\n";
      } else {
        std::cout << "\033[1;33m\n*** RECORDING STOPPED ***\n\033[0m\n";
      }
    }
    prev_record_btn_ = record_btn;

    const bool delete_btn = VrData::right_secondarybtn_.load();
    if (delete_btn && !prev_delete_btn_) {
      rec->DeleteLastEpisode();
      std::cout << "\033[1;31m\n*** EPISODE DELETED ***\n\033[0m\n";
    }
    prev_delete_btn_ = delete_btn;
  }

  // 夹爪归一化：硬件角度 → [0=闭合, 1=张开]
  static float NormalizeGripper(float q_rad) {
    constexpr float range = TELEOP_GRIPPER_JOINT_MAX - TELEOP_GRIPPER_JOINT_MIN;
    return std::clamp((q_rad - TELEOP_GRIPPER_JOINT_MIN) / range, 0.0f, 1.0f);
  }
};

}  // namespace manipulator

#endif  // ARMDOG_COLLECT_STATE_HPP_
