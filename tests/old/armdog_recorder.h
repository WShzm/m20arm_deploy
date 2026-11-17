#pragma once

#include <atomic>
#include <array>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "armdog_observation_snapshot.h"

// 前向声明，避免将重量级头文件（highfive/RealSense/DDS）暴露给调用方
namespace HighFive { class File; class DataSet; }

namespace utils {

/**
 * ArmDogRecorder — 臂狗一体化数采录制器（三相机）
 *
 * 数据来源：
 *   - 狗位姿 (xyz+rpy)  : DDS /ODOM  ~50Hz
 *   - 臂+夹爪电机        : 控制循环直接喂入 FeedMotorData()
 *   - 腕部 RGB/深度      : RealSense serial_wrist   30Hz  RGB8 / Z16
 *   - 全局 RGB/深度      : RealSense serial_global  30Hz  RGB8 / Z16
   - 前视 RGB/深度      : RealSense serial_front   30Hz  RGB8 / Z16
 *
 * 对齐策略：
 *   以腕部 RGB 帧到达为主时钟（~30Hz），对其他数据做最近邻匹配
 *
 * HDF5 文件结构：
 *   /observations/cam_wrist/rgb        [N]               uint8  (concatenated JPEG bytes)
 *   /observations/cam_wrist/rgb_offset [T]               uint64
 *   /observations/cam_wrist/rgb_len    [T]               uint64
 *   /observations/cam_wrist/depth    [T, H*W]            uint16 (mm, Z16)
 *   /observations/cam_global/rgb       [N]               uint8
 *   /observations/cam_global/rgb_offset[T]               uint64
 *   /observations/cam_global/rgb_len   [T]               uint64
 *   /observations/cam_global/depth   [T, H*W]            uint16
 *   /observations/qpos               [T, 17]             float32
 *   /observations/motor_vel          [T, 6]              float32
 *   /observations/motor_torque       [T, 6]              float32
 *   /action/action                   [T, 32]             float32
 *   /metadata/timestamps             [T]                 float64 (ms, system_clock)
 *   /metadata/fps                    scalar              int32   30
 */
class ArmDogRecorder {
 public:
  // serial_wrist / serial_global / serial_front: RealSense 序列号，空字符串表示自动选第一个 / 禁用对应辅路
  explicit ArmDogRecorder(const std::string& dataset_root  = "",
                           const std::string& serial_wrist  = "",
                           const std::string& serial_global = "",
                           const std::string& serial_front  = "");
  ~ArmDogRecorder();

  // 开始 / 停止录制当前 episode（上升沿切换）
  void ToggleRecording();

  // 删除上一条 episode（未在录制中才生效）
  void DeleteLastEpisode();

  bool IsRecording() const { return is_recording_.load(); }

  bool GetLatestPolicyObservation(PolicyObservationSnapshot& out,
                                  bool require_front_camera,
                                  bool require_leg_state = false) const;

  // 由控制循环直接喂入关节数据（替代 DDS /joint_states_single 订阅）
  void FeedMotorData(const float* qpos7, const float* action7, const float* vel6, const float* tau6, const float* nav_cmd3);

 private:
  // ----------------------------------------------------------------
  // 内部带时间戳的数据快照
  // ----------------------------------------------------------------
  struct DogPoseStamp {
    double ts_ms{0.0};
    std::array<float, 6> pose{};  // x,y,z,roll,pitch,yaw
    std::array<float, 3> base_velocity{};  // vx,vy,yaw_rate
  };

  struct MotorStamp {
    double ts_ms{0.0};
    std::array<float, 7> qpos{};      // [arm(0..5), gripper] 实际位置
    std::array<float, 7> action{};    // [arm(0..5), gripper] 遥操目标
    std::array<float, 3> nav_cmd{};   // [x_vel, y_vel, yaw_vel] 底座速度指令
    std::array<float, 6> vel{};
    std::array<float, 6> tau{};
  };

  struct RgbStamp {
    double ts_ms{0.0};
    std::vector<uint8_t> data;    // 原始 RGB8，H×W×3
  };

  struct DepthStamp {
    double ts_ms{0.0};
    std::vector<uint16_t> data;   // Z16，H×W，单位 mm
  };

  struct LegJointStamp {
    double ts_ms{0.0};
    std::array<float, 16> position{};
  };

  // ----------------------------------------------------------------
  // DDS 回调（在 DDS 工作线程里调用，需加锁写入 buf）
  // ----------------------------------------------------------------
  void OnOdomMsg(const void* msg);
  void OnJointMsg(const void* msg);
  void OnLegJointsMsg(const void* msg);

  // ----------------------------------------------------------------
  // 相机线程：持续拉 RealSense 帧（通用，由序列号和缓冲引用区分两路）
  // ----------------------------------------------------------------
  void CameraLoop(const char* camera_name, size_t camera_idx,
                  const std::string& serial,
                  std::deque<RgbStamp>&   rgb_buf, std::mutex& rgb_mtx,
                  std::deque<DepthStamp>& dep_buf, std::mutex& dep_mtx);
  void SetCameraDiag(size_t camera_idx, const std::string& state,
                     const std::string& detail = "");
  std::string GetCameraDiag(size_t camera_idx) const;

  // ----------------------------------------------------------------
  // 录制主循环：以 RGB 帧为主时钟，对齐后落盘
  // ----------------------------------------------------------------
  void RecordingLoop();

  // ----------------------------------------------------------------
  // HDF5 工具
  // ----------------------------------------------------------------
  void StartRecordingLocked();
  void StopRecordingLocked();
  void CreateDatasetsLocked();
  void AppendFrameLocked(
      const DogPoseStamp& dog,
      const MotorStamp&   motor,
      const RgbStamp&     rgb_wrist,
      const DepthStamp&   depth_wrist,
      const RgbStamp&     rgb_global,
      const DepthStamp&   depth_global,
      const RgbStamp&     rgb_front,
      const DepthStamp&   depth_front);

  // 帧写入辅助（JPEG 连续字节流 / 深度原始拷贝）
  void WriteJpegFrame(HighFive::DataSet& ds_rgb, HighFive::DataSet& ds_rgb_offset,
                      HighFive::DataSet& ds_rgb_len,
                      size_t idx, const RgbStamp& frame);
  void WriteDepthFrame(HighFive::DataSet& ds_depth, size_t idx, const DepthStamp& frame);

  static int DetermineNextEpisodeIndex(const std::string& root);
  static double NowMs();

  // ----------------------------------------------------------------
  // 最近邻查找：在 deque 中找时间戳最近且 |Δt| < thr_ms 的条目
  // ----------------------------------------------------------------
  template <typename T>
  static bool FindNearest(std::deque<T>& buf, double target_ms, double thr_ms, T& out);

  // ----------------------------------------------------------------
  // 成员
  // ----------------------------------------------------------------
  static constexpr int kFps = 30;
  static constexpr int kWidth  = 640;
  static constexpr int kHeight = 480;
  // 同一台相机的 RGB/Depth 应来自同一 frameset，阈值可保持较紧。
  static constexpr double kSyncThreshMs = 15.0;
  // 控制循环有 IK/调度抖动，电机数据单独使用稍宽阈值。
  static constexpr double kMotorSyncThreshMs = 40.0;
  // 两台独立 D435 没有硬同步时，系统到达时间会有相位差与调度抖动。
  static constexpr double kCrossCameraSyncThreshMs = 80.0;
  static constexpr double kLegJointMaxAgeMs = 500.0;
  static constexpr size_t kMaxCameraBuf = 60;       // ~2s @30Hz
  static constexpr size_t kMaxOdomBuf = 300;        // ~6s @50Hz
  static constexpr size_t kMaxMotorBuf = 3000;      // ~3s @1000Hz
  static constexpr int kJpegQuality = 95;

  std::string dataset_root_;
  int episode_index_{0};
  size_t frame_index_{0};

  std::atomic<bool> is_recording_{false};
  std::atomic<bool> thread_running_{false};

  // 各路数据缓冲（每路各一把锁）
  mutable std::mutex odom_mutex_;
  mutable std::mutex leg_joint_mutex_;
  mutable std::mutex motor_mutex_;
  mutable std::mutex rgb_mutex_;
  mutable std::mutex depth_mutex_;

  std::deque<DogPoseStamp> odom_buf_;
  LegJointStamp latest_leg_joints_;
  bool has_leg_joints_{false};
  std::deque<MotorStamp>   motor_buf_;
  std::deque<RgbStamp>     rgb_buf_;
  std::deque<DepthStamp>   depth_buf_;

  // 全局相机缓冲
  mutable std::mutex rgb_global_mutex_;
  mutable std::mutex depth_global_mutex_;
  std::deque<RgbStamp>   rgb_global_buf_;
  std::deque<DepthStamp> depth_global_buf_;

  // 前视相机缓冲
  mutable std::mutex rgb_front_mutex_;
  mutable std::mutex depth_front_mutex_;
  std::deque<RgbStamp>   rgb_front_buf_;
  std::deque<DepthStamp> depth_front_buf_;

  mutable std::mutex camera_diag_mutex_;
  std::array<std::string, 3> camera_state_{{"未启动", "禁用", "禁用"}};
  std::array<std::string, 3> camera_detail_{{"", "", ""}};
  std::array<double, 3> camera_last_rgb_ms_{{0.0, 0.0, 0.0}};
  std::array<double, 3> camera_last_depth_ms_{{0.0, 0.0, 0.0}};

  // HDF5
  mutable std::mutex h5_mutex_;
  std::unique_ptr<HighFive::File> h5_file_;
  // datasets（录制期间有效）
  struct Datasets;
  std::unique_ptr<Datasets> ds_;

  // 线程
  std::thread record_thread_;
  std::thread camera_thread_;         // 腕部相机
  std::thread camera_global_thread_;  // 全局相机（serial_global_ 非空时启动）
  std::thread camera_front_thread_;   // 前视相机（serial_front_ 非空时启动）

  // 序列号（空字符串=自动选第一个 / 禁用）
  std::string serial_wrist_;
  std::string serial_global_;
  std::string serial_front_;
  std::string camera_source_{"ros2"};

  // DDS 订阅者（用 void* 隐藏 DDS 类型，避免头文件依赖）
  void* odom_sub_{nullptr};
  void* joint_sub_{nullptr};
  void* leg_joints_sub_{nullptr};
};

}  // namespace utils
