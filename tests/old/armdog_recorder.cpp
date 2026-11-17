#include "armdog_recorder.h"

// ── 重量级依赖全部隔离在 .cpp ─────────────────────────────────────────────

// HDF5
#include <highfive/H5DataSet.hpp>
#include <highfive/H5DataSpace.hpp>
#include <highfive/H5File.hpp>

// RealSense（可选，由 CMake HAVE_REALSENSE2 控制）
#if defined(HAVE_REALSENSE2)
#include <librealsense2/rs.hpp>
#endif

// DDS（DrDDS）
#include "drdds/core/drdds_core.h"
#include "drdds/core/common_type.h"
#include "dridl/dr_msgs/msg/JointsData.h"
#include "dridl/nav_msgs/msg/Odometry.h"
#include "dridl/nav_msgs/msg/OdometryPubSubTypes.h"
#include "dridl/sensor_msgs/msg/JointState.h"
#include "dridl/sensor_msgs/msg/JointStatePubSubTypes.h"

// 图像压缩（opencv）
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

// 四元数 → rpy（Eigen）
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <numeric>
#include <sstream>
#include <system_error>

namespace utils {

namespace {

std::string GetEnvOrDefault(const char* name, const char* fallback) {
  const char* value = std::getenv(name);
  return value != nullptr && value[0] != '\0' ? value : fallback;
}

void InitM20LegCalibration(std::array<float, 16>& offset_deg,
                           std::array<float, 16>& joint_dir) {
  constexpr float kOffsets[16] = {
      -25, -131, -160, 0, 25, 131, 160, 0,
      25, 131, 160, 0, -25, -131, -160, 0};
  constexpr float kDirections[16] = {
      1, 1, -1, 1, 1, -1, 1, -1,
      -1, 1, -1, 1, -1, -1, 1, -1};
  for (size_t i = 0; i < offset_deg.size(); ++i) {
    offset_deg[i] = kOffsets[i];
    joint_dir[i] = kDirections[i];
  }
}

}  // namespace

template <typename T>
static double BestDiffMs(const std::deque<T>& buf, double target_ms);

template <typename T>
static bool BufferMayReceiveCloserSample(const std::deque<T>& buf,
                                         double target_ms,
                                         double thr_ms);

// ── 内部 Datasets 结构（在 .cpp 内完整定义）────────────────────────────────
struct ArmDogRecorder::Datasets {
  // 腕部相机
  HighFive::DataSet cam_wrist_rgb;
  HighFive::DataSet cam_wrist_rgb_offset;
  HighFive::DataSet cam_wrist_rgb_len;
  HighFive::DataSet cam_wrist_depth;
  // 全局相机
  HighFive::DataSet cam_global_rgb;
  HighFive::DataSet cam_global_rgb_offset;
  HighFive::DataSet cam_global_rgb_len;
  HighFive::DataSet cam_global_depth;
  // 前视相机
  HighFive::DataSet cam_front_rgb;
  HighFive::DataSet cam_front_rgb_offset;
  HighFive::DataSet cam_front_rgb_len;
  HighFive::DataSet cam_front_depth;
  // 电机 / 动作 / 元数据
  HighFive::DataSet qpos;
  HighFive::DataSet action;
  HighFive::DataSet motor_vel;
  HighFive::DataSet motor_torque;
  HighFive::DataSet timestamps;
};

// ── 工具函数 ─────────────────────────────────────────────────────────────────

double ArmDogRecorder::NowMs() {
  using namespace std::chrono;
  return static_cast<double>(
      duration_cast<microseconds>(system_clock::now().time_since_epoch()).count()) /
      1000.0;
}

#if defined(HAVE_REALSENSE2)
static void PrintRealSenseInventory() {
  try {
    rs2::context ctx;
    auto devs = ctx.query_devices();
    if (devs.size() == 0) {
      std::cout << "[ArmDogRecorder] RealSense inventory: no device visible to librealsense\n";
      return;
    }
    std::cout << "[ArmDogRecorder] RealSense inventory: " << devs.size() << " device(s)\n";
    for (size_t i = 0; i < devs.size(); ++i) {
      auto dev = devs[i];
      const char* name = dev.supports(RS2_CAMERA_INFO_NAME)
          ? dev.get_info(RS2_CAMERA_INFO_NAME) : "unknown";
      const char* serial = dev.supports(RS2_CAMERA_INFO_SERIAL_NUMBER)
          ? dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER) : "unknown";
      const char* port = dev.supports(RS2_CAMERA_INFO_PHYSICAL_PORT)
          ? dev.get_info(RS2_CAMERA_INFO_PHYSICAL_PORT) : "unknown";
      std::cout << "  [RS dev " << i << "] name=" << name
                << " serial=" << serial
                << " port=" << port << "\n";
    }
  } catch (const std::exception& e) {
    std::cout << "[ArmDogRecorder] RealSense inventory failed: " << e.what() << "\n";
  }
}

static size_t CountVideoNodesInDev() {
  size_t count = 0;
  const std::filesystem::path dev_root("/dev");
  if (!std::filesystem::exists(dev_root)) return 0;
  for (const auto& e : std::filesystem::directory_iterator(dev_root)) {
    const auto name = e.path().filename().string();
    if (name.rfind("video", 0) == 0) ++count;
  }
  return count;
}

static bool QueryRealSenseSerials(std::vector<std::string>& serials, std::string& err) {
  try {
    rs2::context ctx;
    auto devs = ctx.query_devices();
    serials.clear();
    for (size_t i = 0; i < devs.size(); ++i) {
      auto dev = devs[i];
      if (dev.supports(RS2_CAMERA_INFO_SERIAL_NUMBER)) {
        serials.emplace_back(dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER));
      }
    }
    err.clear();
    return true;
  } catch (const std::exception& e) {
    err = e.what();
    serials.clear();
    return false;
  }
}

static void EnableGlobalTimeIfSupported(const rs2::pipeline_profile& profile,
                                        const char* camera_name) {
  try {
    auto dev = profile.get_device();
    for (auto&& sensor : dev.query_sensors()) {
      if (!sensor.supports(RS2_OPTION_GLOBAL_TIME_ENABLED)) continue;
      sensor.set_option(RS2_OPTION_GLOBAL_TIME_ENABLED, 1.0f);
      std::cout << "[CAM " << camera_name << "] global time enabled\n";
    }
  } catch (const std::exception& e) {
    std::cout << "[CAM " << camera_name
              << "] global time enable skipped: " << e.what() << "\n";
  }
}

static double HostComparableFrameTimeMs(const rs2::frame& frame,
                                        double fallback_ms) {
  const double ts = frame.get_timestamp();
  const auto domain = frame.get_frame_timestamp_domain();
  const bool host_domain =
      domain == RS2_TIMESTAMP_DOMAIN_SYSTEM_TIME ||
      domain == RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME;
  if (host_domain && std::isfinite(ts) &&
      std::abs(ts - fallback_ms) < 60000.0) {
    return ts;
  }
  return fallback_ms;
}

#endif

int ArmDogRecorder::DetermineNextEpisodeIndex(const std::string& root) {
  int max_idx = -1;
  if (!std::filesystem::exists(root)) return 0;
  for (const auto& e : std::filesystem::directory_iterator(root)) {
    if (!e.is_regular_file() || e.path().extension() != ".hdf5") continue;
    const auto stem = e.path().stem().string();
    const std::string prefix = "episode_";
    if (stem.rfind(prefix, 0) != 0) continue;
    const auto idx_str = stem.substr(prefix.size());
    if (std::all_of(idx_str.begin(), idx_str.end(), ::isdigit))
      max_idx = std::max(max_idx, std::stoi(idx_str));
  }
  return max_idx + 1;
}

// ── 构造 / 析构 ───────────────────────────────────────────────────────────────

static constexpr const char* kDefaultRecordDataRoot =
    "/home/user/ssd_data/yc/record_data";
static constexpr const char* kRecordDirPrefix = "record_data_";

static bool IsTimestampedRecordDir(const std::filesystem::path& path) {
  const std::string name = path.filename().string();
  const std::string prefix = kRecordDirPrefix;
  // record_data_YYYYMMDD_HHMMSS
  if (name.size() != prefix.size() + 15 || name.rfind(prefix, 0) != 0) {
    return false;
  }
  for (size_t i = prefix.size(); i < name.size(); ++i) {
    if (i == prefix.size() + 8) {
      if (name[i] != '_') return false;
    } else if (name[i] < '0' || name[i] > '9') {
      return false;
    }
  }
  return true;
}

static void RemoveLastEmptyRecordDir(const std::filesystem::path& parent) {
  std::error_code ec;
  if (!std::filesystem::exists(parent, ec) ||
      !std::filesystem::is_directory(parent, ec)) {
    return;
  }

  std::filesystem::path last_dir;
  for (const auto& e : std::filesystem::directory_iterator(parent, ec)) {
    if (ec) return;
    if (!e.is_directory(ec) || !IsTimestampedRecordDir(e.path())) continue;
    if (last_dir.empty() ||
        e.path().filename().string() > last_dir.filename().string()) {
      last_dir = e.path();
    }
  }

  if (last_dir.empty()) return;
  if (std::filesystem::is_empty(last_dir, ec) && !ec) {
    std::filesystem::remove(last_dir, ec);
    if (!ec) {
      std::cout << "[ArmDogRecorder] removed empty previous record dir: "
                << last_dir << "\n";
    } else {
      std::cerr << "[ArmDogRecorder] remove empty record dir failed: "
                << last_dir << " " << ec.message() << "\n";
    }
  }
}

static std::string MakeTimestampedRoot() {
  RemoveLastEmptyRecordDir(kDefaultRecordDataRoot);

  const auto now = std::chrono::system_clock::now();
  const std::time_t t = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
  localtime_r(&t, &tm);
  char timestamp[32];
  std::strftime(timestamp, sizeof(timestamp),
                "record_data_%Y%m%d_%H%M%S", &tm);
  return (std::filesystem::path(kDefaultRecordDataRoot) / timestamp).string();
}

ArmDogRecorder::ArmDogRecorder(const std::string& dataset_root,
                                const std::string& serial_wrist,
                                const std::string& serial_global,
                                const std::string& serial_front)
    : dataset_root_(dataset_root.empty() ? MakeTimestampedRoot() : dataset_root),
      serial_wrist_(serial_wrist),
      serial_global_(serial_global),
      serial_front_(serial_front) {
  std::filesystem::create_directories(dataset_root_);
  episode_index_ = DetermineNextEpisodeIndex(dataset_root_);
  camera_source_ = GetEnvOrDefault("OPENPI_CAMERA_SOURCE", "ros2");
  std::transform(camera_source_.begin(), camera_source_.end(), camera_source_.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (camera_source_ != "ros2" && camera_source_ != "sdk") camera_source_ = "ros2";
  if (camera_source_ == "sdk") {
    SetCameraDiag(0, "待启动", serial_wrist_.empty() ? "auto" : serial_wrist_);
    SetCameraDiag(1, serial_global_.empty() ? "禁用" : "待启动",
                  serial_global_.empty() ? "" : serial_global_);
    SetCameraDiag(2, serial_front_.empty() ? "禁用" : "待启动",
                  serial_front_.empty() ? "" : serial_front_);
  } else {
    SetCameraDiag(0, "ROS2桥接", "wrist image is consumed by openpi_ws_bridge.py");
    SetCameraDiag(1, "ROS2桥接", "global image is consumed by openpi_ws_bridge.py");
    SetCameraDiag(2, serial_front_.empty() ? "禁用" : "ROS2桥接");
  }
  std::cout << "[ArmDogRecorder] root=" << dataset_root_
            << " next_episode=" << episode_index_
            << " camera_source=" << camera_source_
            << " serial_wrist=" << (serial_wrist_.empty() ? "auto" : serial_wrist_)
            << " serial_global=" << (serial_global_.empty() ? "disabled" : serial_global_)
            << " serial_front=" << (serial_front_.empty() ? "disabled" : serial_front_)
            << "\n";
  if (camera_source_ == "sdk") {
#if defined(HAVE_REALSENSE2)
    PrintRealSenseInventory();
#else
    std::cout << "[ArmDogRecorder] RealSense SDK not compiled in\n";
#endif
  }

  // ── 订阅狗位姿 (/ODOM) ──────────────────────────────────────────────────
  auto* odom_sub = new ChannelOdometry(
      [this](const nav_msgs::msg::Odometry* msg) { OnOdomMsg(msg); },
      "/ODOM", 0);
  odom_sub_ = odom_sub;

  const std::string leg_topic =
      GetEnvOrDefault("OPENPI_LEG_JOINTS_TOPIC", "/JOINTS_DATA");
  auto* leg_sub = new ChannelJointsData(
      [this](const drdds::msg::JointsData* msg) { OnLegJointsMsg(msg); },
      leg_topic, 0);
  leg_joints_sub_ = leg_sub;
  std::cout << "[ArmDogRecorder] OpenPI leg joints topic=" << leg_topic << "\n";

  // 关节数据由控制循环通过 FeedMotorData() 直接喂入，不再订阅 DDS
  joint_sub_ = nullptr;

  // ── 启动工作线程 ────────────────────────────────────────────────────────
  thread_running_.store(true);
  if (camera_source_ == "sdk") {
    // 腕部相机线程
    camera_thread_ = std::thread(&ArmDogRecorder::CameraLoop, this,
        "wrist", 0,
        serial_wrist_,
        std::ref(rgb_buf_), std::ref(rgb_mutex_),
        std::ref(depth_buf_), std::ref(depth_mutex_));
    // 全局相机线程（序列号非空才启动）
    if (!serial_global_.empty()) {
      camera_global_thread_ = std::thread(&ArmDogRecorder::CameraLoop, this,
          "global", 1,
          serial_global_,
          std::ref(rgb_global_buf_), std::ref(rgb_global_mutex_),
          std::ref(depth_global_buf_), std::ref(depth_global_mutex_));
    }
    // 前视相机线程（序列号非空才启动）
    if (!serial_front_.empty()) {
      camera_front_thread_ = std::thread(&ArmDogRecorder::CameraLoop, this,
          "front", 2,
          serial_front_,
          std::ref(rgb_front_buf_), std::ref(rgb_front_mutex_),
          std::ref(depth_front_buf_), std::ref(depth_front_mutex_));
    }
  } else {
    std::cout << "[ArmDogRecorder] RealSense SDK pipelines disabled; ROS2 image topics are used\n";
  }
  record_thread_ = std::thread(&ArmDogRecorder::RecordingLoop, this);
}

ArmDogRecorder::~ArmDogRecorder() {
  // 停录
  {
    std::lock_guard<std::mutex> lock(h5_mutex_);
    if (is_recording_.load()) StopRecordingLocked();
  }
  // 停线程
  thread_running_.store(false);
  if (camera_thread_.joinable())        camera_thread_.join();
  if (camera_global_thread_.joinable()) camera_global_thread_.join();
  if (camera_front_thread_.joinable())  camera_front_thread_.join();
  if (record_thread_.joinable())        record_thread_.join();

  // 释放 DDS 订阅者
  if (leg_joints_sub_) {
    delete static_cast<ChannelJointsData*>(leg_joints_sub_);
    leg_joints_sub_ = nullptr;
  }
  delete static_cast<ChannelOdometry*>(odom_sub_);
  odom_sub_ = nullptr;
}

// ── DDS 回调 ──────────────────────────────────────────────────────────────────

void ArmDogRecorder::OnOdomMsg(const void* raw) {
  static int odom_cnt = 0;
  if (++odom_cnt % 50 == 1)
    std::cout << "[DDS] /ODOM rx=" << odom_cnt << "\n";

  const auto* msg = static_cast<const nav_msgs::msg::Odometry*>(raw);

  // 四元数 → rpy（内旋 ZYX，即 roll/pitch/yaw）
  const auto& q = msg->pose().pose().orientation();
  Eigen::Quaterniond quat(q.w(), q.x(), q.y(), q.z());
  Eigen::Vector3d rpy = quat.toRotationMatrix().eulerAngles(2, 1, 0);  // ZYX

  DogPoseStamp s;
  s.ts_ms = NowMs();
  const auto& p = msg->pose().pose().position();
  const auto& tw = msg->twist().twist();
  s.pose[0] = static_cast<float>(p.x());
  s.pose[1] = static_cast<float>(p.y());
  s.pose[2] = static_cast<float>(p.z());
  s.pose[3] = static_cast<float>(rpy[2]);  // roll
  s.pose[4] = static_cast<float>(rpy[1]);  // pitch
  s.pose[5] = static_cast<float>(rpy[0]);  // yaw

  s.base_velocity[0] = static_cast<float>(tw.linear().x());
  s.base_velocity[1] = static_cast<float>(tw.linear().y());
  s.base_velocity[2] = static_cast<float>(tw.angular().z());

  std::lock_guard<std::mutex> lock(odom_mutex_);
  odom_buf_.push_back(std::move(s));
  if (odom_buf_.size() > kMaxOdomBuf) odom_buf_.pop_front();
}

void ArmDogRecorder::OnJointMsg(const void* /*raw*/) {}  // 不再使用

void ArmDogRecorder::OnLegJointsMsg(const void* raw) {
  const auto* msg = static_cast<const drdds::msg::JointsData*>(raw);
  const auto& joints = msg->data().joints_data();
  if (joints.size() < 16) return;
  constexpr float kDegToRad = 0.01745329251994329577f;

  std::array<float, 16> offset_deg{};
  std::array<float, 16> joint_dir{};
  InitM20LegCalibration(offset_deg, joint_dir);

  LegJointStamp stamp;
  stamp.ts_ms = NowMs();
  for (size_t i = 0; i < stamp.position.size(); ++i) {
    stamp.position[i] =
        (joints[i].position() + offset_deg[i] * kDegToRad) *
        joint_dir[i];
  }
  std::lock_guard<std::mutex> lock(leg_joint_mutex_);
  latest_leg_joints_ = stamp;
  has_leg_joints_ = true;
}

void ArmDogRecorder::FeedMotorData(const float* qpos7, const float* action7,
                                   const float* vel6, const float* tau6,
                                   const float* nav_cmd3) {
  MotorStamp s;
  s.ts_ms = NowMs();
  for (int i = 0; i < 7; ++i) {
    s.qpos[i]   = qpos7[i];
    s.action[i] = action7[i];
  }
  for (int i = 0; i < 6; ++i) {
    s.vel[i] = vel6[i];
    s.tau[i] = tau6[i];
  }
  for (int i = 0; i < 3; ++i) s.nav_cmd[i] = nav_cmd3[i];

  std::lock_guard<std::mutex> lock(motor_mutex_);
  motor_buf_.push_back(std::move(s));
  if (motor_buf_.size() > kMaxMotorBuf) motor_buf_.pop_front();
}

bool ArmDogRecorder::GetLatestPolicyObservation(PolicyObservationSnapshot& out,
                                                bool require_front_camera,
                                                bool require_leg_state) const {
  out = PolicyObservationSnapshot{};
  out.image_width = kWidth;
  out.image_height = kHeight;

  double wrist_ts_ms = NowMs();
  if (camera_source_ == "sdk") {
    {
      std::lock_guard<std::mutex> lock(rgb_mutex_);
      if (rgb_buf_.empty()) {
        out.fallback_reason = "no_wrist_rgb";
        return false;
      }
      const auto& rgb = rgb_buf_.back();
      out.rgb_ts_ms = rgb.ts_ms;
      wrist_ts_ms = rgb.ts_ms;
      out.rgb = rgb.data;
    }

    {
      std::lock_guard<std::mutex> lock(rgb_global_mutex_);
      if (rgb_global_buf_.empty()) {
        out.fallback_reason = serial_global_.empty() ? "global_camera_disabled" : "no_global_rgb";
        return false;
      }
      size_t best = 0;
      double best_diff = std::abs(rgb_global_buf_[0].ts_ms - wrist_ts_ms);
      for (size_t i = 1; i < rgb_global_buf_.size(); ++i) {
        const double diff = std::abs(rgb_global_buf_[i].ts_ms - wrist_ts_ms);
        if (diff < best_diff) {
          best = i;
          best_diff = diff;
        }
      }
      if (best_diff > kCrossCameraSyncThreshMs) {
        out.fallback_reason = "global_rgb_not_synced";
        return false;
      }
      out.global_rgb = rgb_global_buf_[best].data;
    }

    if (require_front_camera) {
      std::lock_guard<std::mutex> lock(rgb_front_mutex_);
      if (rgb_front_buf_.empty()) {
        out.fallback_reason = serial_front_.empty() ? "front_camera_disabled" : "no_front_rgb";
        return false;
      }
      size_t best = 0;
      double best_diff = std::abs(rgb_front_buf_[0].ts_ms - wrist_ts_ms);
      for (size_t i = 1; i < rgb_front_buf_.size(); ++i) {
        const double diff = std::abs(rgb_front_buf_[i].ts_ms - wrist_ts_ms);
        if (diff < best_diff) {
          best = i;
          best_diff = diff;
        }
      }
      if (best_diff > kCrossCameraSyncThreshMs) {
        out.fallback_reason = "front_rgb_not_synced";
        return false;
      }
      out.front_rgb = rgb_front_buf_[best].data;
    }
  } else {
    out.rgb_ts_ms = wrist_ts_ms;
  }

  {
    std::lock_guard<std::mutex> lock(leg_joint_mutex_);
    if (require_leg_state && !has_leg_joints_) {
      out.fallback_reason = "no_leg_joint_state";
      return false;
    }
    if (require_leg_state &&
        NowMs() - latest_leg_joints_.ts_ms > kLegJointMaxAgeMs) {
      out.fallback_reason = "leg_joint_state_stale";
      return false;
    }
    if (has_leg_joints_ &&
        NowMs() - latest_leg_joints_.ts_ms <= kLegJointMaxAgeMs) {
      out.wheel_leg_joints = latest_leg_joints_.position;
    } else {
      out.wheel_leg_joints.fill(0.0f);
    }
  }

  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    if (!odom_buf_.empty()) {
      const auto& odom = odom_buf_.back();
      out.odom_ts_ms = odom.ts_ms;
      out.odom_xyyaw[0] = odom.pose[0];
      out.odom_xyyaw[1] = odom.pose[1];
      out.odom_xyyaw[2] = odom.pose[5];
      out.base_velocity = odom.base_velocity;
    }
  }

  if (camera_source_ == "sdk" && out.rgb.empty()) {
    out.fallback_reason = "empty_wrist_rgb";
    return false;
  }
  if (camera_source_ == "sdk" && out.global_rgb.empty()) {
    out.fallback_reason = "empty_global_rgb";
    return false;
  }
  if (camera_source_ == "sdk" && require_front_camera && out.front_rgb.empty()) {
    out.fallback_reason = "empty_front_rgb";
    return false;
  }
  return true;
}

// ── 相机线程（通用，由序列号和缓冲引用区分腕部/全局两路）─────────────────────

void ArmDogRecorder::SetCameraDiag(size_t camera_idx, const std::string& state,
                                   const std::string& detail) {
  std::lock_guard<std::mutex> lock(camera_diag_mutex_);
  if (camera_idx >= camera_state_.size()) return;
  camera_state_[camera_idx] = state;
  camera_detail_[camera_idx] = detail;
}

std::string ArmDogRecorder::GetCameraDiag(size_t camera_idx) const {
  std::lock_guard<std::mutex> lock(camera_diag_mutex_);
  if (camera_idx >= camera_state_.size()) return "未知";
  if (camera_detail_[camera_idx].empty()) return camera_state_[camera_idx];
  return camera_state_[camera_idx] + ":" + camera_detail_[camera_idx];
}

void ArmDogRecorder::CameraLoop(
    const char* camera_name, size_t camera_idx,
    const std::string& serial,
    std::deque<RgbStamp>&   rgb_buf, std::mutex& rgb_mtx,
    std::deque<DepthStamp>& dep_buf, std::mutex& dep_mtx) {
#if !defined(HAVE_REALSENSE2)
  SetCameraDiag(camera_idx, "SDK缺失", serial.empty() ? "auto" : serial);
  std::cout << "[CAM " << camera_name << "] RealSense disabled (no SDK), thread exiting"
            << " serial=" << (serial.empty() ? "auto" : serial) << "\n";
  return;
#else
  SetCameraDiag(camera_idx, "启动中", serial.empty() ? "auto" : serial);
  std::cout << "[CAM " << camera_name << "] thread start serial="
            << (serial.empty() ? "auto" : serial) << "\n";

  std::vector<std::string> rs_serials;
  std::string rs_err;
  if (!QueryRealSenseSerials(rs_serials, rs_err)) {
    SetCameraDiag(camera_idx, "枚举失败", rs_err);
    std::cout << "[CAM " << camera_name << "] librealsense query failed: "
              << rs_err << "\n";
    return;
  }
  if (rs_serials.empty()) {
    std::ostringstream oss;
    oss << "librealsense未枚举到设备,/dev/video*=" << CountVideoNodesInDev();
    SetCameraDiag(camera_idx, "未发现设备", oss.str());
    std::cout << "[CAM " << camera_name << "] no device visible to librealsense"
              << " serial_req=" << (serial.empty() ? "auto" : serial)
              << " /dev/video*=" << CountVideoNodesInDev() << "\n";
    return;
  }
  if (!serial.empty() &&
      std::find(rs_serials.begin(), rs_serials.end(), serial) == rs_serials.end()) {
    std::ostringstream oss;
    oss << "请求序列号不在枚举结果中:";
    for (size_t i = 0; i < rs_serials.size(); ++i) {
      if (i) oss << ",";
      oss << rs_serials[i];
    }
    SetCameraDiag(camera_idx, "序列号未枚举到", oss.str());
    std::cout << "[CAM " << camera_name << "] requested serial not visible: "
              << serial << " visible=" << oss.str() << "\n";
    return;
  }

  rs2::pipeline pipe;
  rs2::config cfg;
  if (!serial.empty()) cfg.enable_device(serial);  // 指定序列号；空=自动选第一个
  cfg.enable_stream(RS2_STREAM_COLOR, kWidth, kHeight, RS2_FORMAT_RGB8, kFps);
  cfg.enable_stream(RS2_STREAM_DEPTH, kWidth, kHeight, RS2_FORMAT_Z16,  kFps);

  try {
    auto profile = pipe.start(cfg);
    EnableGlobalTimeIfSupported(profile, camera_name);
    SetCameraDiag(camera_idx, "pipeline已启动", serial.empty() ? "auto" : serial);
    std::cout << "[CAM " << camera_name << "] pipeline started serial="
              << (serial.empty() ? "auto" : serial) << "\n";
  } catch (const rs2::error& e) {
    SetCameraDiag(camera_idx, "启动失败", e.what());
    std::cout << "\n*** [REALSENSE INIT FAILED] cam=" << camera_name
              << " serial=" << (serial.empty() ? "auto" : serial)
              << " " << e.what() << " ***\n\n";
    return;
  } catch (const std::exception& e) {
    SetCameraDiag(camera_idx, "启动异常", e.what());
    std::cout << "\n*** [REALSENSE INIT FAILED] cam=" << camera_name
              << " serial=" << (serial.empty() ? "auto" : serial)
              << " " << e.what() << " ***\n\n";
    return;
  }

  try {
    for (int i = 0; i < 30; ++i) pipe.wait_for_frames(2000);
    SetCameraDiag(camera_idx, "在线", "预热完成");
    std::cout << "[CAM " << camera_name << "] ready serial="
              << (serial.empty() ? "auto" : serial) << "\n";
  } catch (const rs2::error& e) {
    SetCameraDiag(camera_idx, "预热失败", e.what());
    std::cout << "\n*** [REALSENSE WARMUP FAILED] cam=" << camera_name
              << " serial=" << (serial.empty() ? "auto" : serial)
              << " " << e.what() << " ***\n\n";
    try { pipe.stop(); } catch (...) {}
    return;
  } catch (const std::exception& e) {
    SetCameraDiag(camera_idx, "预热异常", e.what());
    std::cout << "\n*** [REALSENSE WARMUP FAILED] cam=" << camera_name
              << " serial=" << (serial.empty() ? "auto" : serial)
              << " " << e.what() << " ***\n\n";
    try { pipe.stop(); } catch (...) {}
    return;
  }

  const size_t rgb_bytes   = kWidth * kHeight * 3;
  const size_t depth_bytes = kWidth * kHeight;

  int cam_frame_cnt = 0;
  double last_frame_t = NowMs();
  double last_warn_t = 0.0;
  while (thread_running_.load()) {
    rs2::frameset fs;
    if (!pipe.poll_for_frames(&fs)) {
      const double now = NowMs();
      if (now - last_frame_t > 2000.0 && now - last_warn_t > 2000.0) {
        last_warn_t = now;
        SetCameraDiag(camera_idx, "无帧流入", serial.empty() ? "auto" : serial);
        std::cout << "[CAM " << camera_name << "] no frames for "
                  << (now - last_frame_t) << "ms"
                  << " serial=" << (serial.empty() ? "auto" : serial) << "\n";
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }

    auto color = fs.get_color_frame();
    auto depth = fs.get_depth_frame();
    if (!color || !depth) continue;
    const double now_ms = NowMs();
    last_frame_t = now_ms;
    SetCameraDiag(camera_idx, "在线", serial.empty() ? "auto" : serial);
    const double color_ts = HostComparableFrameTimeMs(color, now_ms);
    const double depth_ts = HostComparableFrameTimeMs(depth, color_ts);

    DepthStamp ds;
    bool has_depth = false;
    if (depth.get_width() == kWidth && depth.get_height() == kHeight) {
      ds.ts_ms = depth_ts;
      ds.data.resize(depth_bytes);
      std::memcpy(ds.data.data(), depth.get_data(), depth_bytes * sizeof(uint16_t));
      has_depth = true;
    }

    RgbStamp rs;
    bool has_rgb = false;
    if (color.get_width() == kWidth && color.get_height() == kHeight) {
      rs.ts_ms = color_ts;
      rs.data.resize(rgb_bytes);
      std::memcpy(rs.data.data(), color.get_data(), rgb_bytes);
      has_rgb = true;
    }

    // 关键顺序：先让 depth 入队，再让 rgb 对录制线程可见。
    // RecordingLoop 以 rgb 为触发源；如果先发布 rgb，就可能在对应 depth
    // 尚未入队时被弹出，从而稳定地产生约 1 帧周期（~33ms）的同步失败。
    if (has_depth) {
      {
        std::lock_guard<std::mutex> diag_lock(camera_diag_mutex_);
        if (camera_idx < camera_last_depth_ms_.size())
          camera_last_depth_ms_[camera_idx] = now_ms;
      }
      std::lock_guard<std::mutex> lock(dep_mtx);
      dep_buf.push_back(std::move(ds));
      if (dep_buf.size() > kMaxCameraBuf) dep_buf.pop_front();
    }

    if (has_rgb) {
      {
        std::lock_guard<std::mutex> diag_lock(camera_diag_mutex_);
        if (camera_idx < camera_last_rgb_ms_.size())
          camera_last_rgb_ms_[camera_idx] = now_ms;
      }
      std::lock_guard<std::mutex> lock(rgb_mtx);
      rgb_buf.push_back(std::move(rs));
      if (rgb_buf.size() > kMaxCameraBuf) rgb_buf.pop_front();
      if (++cam_frame_cnt % 30 == 1)
        std::cout << "[CAM " << camera_name
                  << " serial=" << (serial.empty() ? "auto" : serial)
                  << "] rgb_frame=" << cam_frame_cnt
                  << " buf=" << rgb_buf.size() << "\n";
    }
  }

  pipe.stop();
#endif  // HAVE_REALSENSE2
}

// ── 录制主循环 ────────────────────────────────────────────────────────────────

void ArmDogRecorder::RecordingLoop() {
  while (thread_running_.load()) {
    RgbStamp rgb;
    const bool recording = is_recording_.load();
    if (recording) {
      std::lock_guard<std::mutex> lock(rgb_mutex_);
      if (!rgb_buf_.empty()) {
        rgb = std::move(rgb_buf_.front());
        rgb_buf_.pop_front();
      }
    }

    // ── 周期诊断：每 2 秒打印一次各路数据状态 ─────────────────────────────────
    static double _last_diag_t = 0.0;
    const double _now_t = NowMs();
    if (_now_t - _last_diag_t > 2000.0) {
      _last_diag_t = _now_t;

      size_t n_rgb_w=0, n_dep_w=0, n_motor=0, n_odom=0, n_rgb_g=0, n_dep_g=0, n_rgb_f=0, n_dep_f=0;
      { std::lock_guard<std::mutex> l(rgb_mutex_);          n_rgb_w = rgb_buf_.size() + (rgb.data.empty() ? 0 : 1); }
      { std::lock_guard<std::mutex> l(depth_mutex_);        n_dep_w = depth_buf_.size(); }
      { std::lock_guard<std::mutex> l(motor_mutex_);        n_motor = motor_buf_.size(); }
      { std::lock_guard<std::mutex> l(odom_mutex_);         n_odom  = odom_buf_.size(); }
      { std::lock_guard<std::mutex> l(rgb_global_mutex_);   n_rgb_g = rgb_global_buf_.size(); }
      { std::lock_guard<std::mutex> l(depth_global_mutex_); n_dep_g = depth_global_buf_.size(); }
      { std::lock_guard<std::mutex> l(rgb_front_mutex_);    n_rgb_f = rgb_front_buf_.size(); }
      { std::lock_guard<std::mutex> l(depth_front_mutex_);  n_dep_f = depth_front_buf_.size(); }
      bool wrist_rgb_live=false, wrist_dep_live=false, global_rgb_live=false, global_dep_live=false, front_rgb_live=false, front_dep_live=false;
      {
        std::lock_guard<std::mutex> l(camera_diag_mutex_);
        wrist_rgb_live  = _now_t - camera_last_rgb_ms_[0] < 2000.0;
        wrist_dep_live  = _now_t - camera_last_depth_ms_[0] < 2000.0;
        global_rgb_live = _now_t - camera_last_rgb_ms_[1] < 2000.0;
        global_dep_live = _now_t - camera_last_depth_ms_[1] < 2000.0;
        front_rgb_live  = _now_t - camera_last_rgb_ms_[2] < 2000.0;
        front_dep_live  = _now_t - camera_last_depth_ms_[2] < 2000.0;
      }

      // 有数据绿色紧凑列出，缺失项红色加粗突出
      std::string ok_part, miss_part;
      auto add = [&](const char* name, size_t n, bool live, const std::string& hint) {
        if (live) ok_part  += std::string(" \033[32m") + name + "(" + std::to_string(n) + ")\033[0m";
        else        miss_part += std::string(" \033[1;31m") + name + "[" + hint + "]\033[0m";
      };
      const std::string wrist_diag = GetCameraDiag(0);
      const std::string global_diag = GetCameraDiag(1);
      const std::string front_diag = GetCameraDiag(2);
      if (camera_source_ == "sdk") {
        add("腕部rgb",  n_rgb_w, wrist_rgb_live, wrist_diag);
        add("腕部dep",  n_dep_w, wrist_dep_live, wrist_diag);
        if (!serial_global_.empty()) {
          add("全局rgb", n_rgb_g, global_rgb_live, global_diag);
          add("全局dep", n_dep_g, global_dep_live, global_diag);
        }
        if (!serial_front_.empty()) {
          add("前视rgb", n_rgb_f, front_rgb_live, front_diag);
          add("前视dep", n_dep_f, front_dep_live, front_diag);
        }
      }
      add("电机", n_motor, n_motor > 0, "FeedMotor未调用?");
      const std::string odom_str = n_odom > 0
          ? std::string(" \033[32modom(") + std::to_string(n_odom) + ")\033[0m"
          : " \033[33modom(无,填0)\033[0m";
      const std::string rec_str = recording
          ? "\033[1;32m●录制中\033[0m" : "○待机";

      std::cout << "[DATA]" << ok_part << odom_str
                << (miss_part.empty() ? "" : "  \033[1;31m缺:\033[0m" + miss_part)
                << "  " << rec_str << " " << frame_index_ << "帧\n";
    }

    if (rgb.data.empty() || !recording) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }

    const double t = rgb.ts_ms;

    DepthStamp depth;
    {
      std::lock_guard<std::mutex> lock(depth_mutex_);
      if (!FindNearest(depth_buf_, t, kSyncThreshMs, depth)) {
        static int depth_miss = 0;
        if (++depth_miss % 10 == 1) {
          double best_diff = depth_buf_.empty() ? -1.0
              : std::abs(depth_buf_.front().ts_ms - t);
          for (const auto& d : depth_buf_)
            best_diff = std::min(best_diff, std::abs(d.ts_ms - t));
          std::cout << "\033[1;31m[SYNC MISS] 腕部 Depth"
                    << " buf=" << depth_buf_.size()
                    << " best_diff=" << best_diff << "ms"
                    << " (阈值" << kSyncThreshMs << "ms)"
                    << (depth_buf_.empty() ? " ← 相机未连接?" : "")
                    << "\033[0m\n";
        }
        continue;
      }
    }

    DogPoseStamp dog;
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      if (!FindNearest(odom_buf_, t, kSyncThreshMs, dog)) {
        dog.ts_ms = t;
        dog.pose.fill(0.0f);
      }
    }

    MotorStamp motor;
    {
      std::lock_guard<std::mutex> lock(motor_mutex_);
      if (!FindNearest(motor_buf_, t, kMotorSyncThreshMs, motor)) {
        static int motor_miss = 0;
        if (++motor_miss % 10 == 1) {
          double best_diff = motor_buf_.empty() ? -1.0
              : std::abs(motor_buf_.front().ts_ms - t);
          for (const auto& m : motor_buf_)
            best_diff = std::min(best_diff, std::abs(m.ts_ms - t));
          std::cout << "\033[1;31m[SYNC MISS] 电机数据"
                    << " buf=" << motor_buf_.size()
                    << " best_diff=" << best_diff << "ms"
                    << " (阈值" << kMotorSyncThreshMs << "ms)"
                    << (motor_buf_.empty() ? " ← FeedMotorData 未调用?" : "")
                    << "\033[0m\n";
        }
        continue;
      }
    }

    // 全局相机对齐（序列号非空时必须命中，否则丢弃当前帧）
    RgbStamp   rgb_global;
    DepthStamp depth_global;
    if (!serial_global_.empty()) {
      bool rgb_ok = false, dep_ok = false;
      double rgb_best_diff = -1.0, dep_best_diff = -1.0;
      size_t rgb_global_n = 0, dep_global_n = 0;
      for (int retry = 0; retry < 6; ++retry) {
        bool may_receive_rgb = false, may_receive_dep = false;
        {
          std::lock_guard<std::mutex> lg(rgb_global_mutex_);
          rgb_global_n = rgb_global_buf_.size();
          rgb_best_diff = BestDiffMs(rgb_global_buf_, t);
          may_receive_rgb = BufferMayReceiveCloserSample(
              rgb_global_buf_, t, kCrossCameraSyncThreshMs);
          rgb_ok = FindNearest(
              rgb_global_buf_, t, kCrossCameraSyncThreshMs, rgb_global);
        }
        {
          std::lock_guard<std::mutex> lg(depth_global_mutex_);
          dep_global_n = depth_global_buf_.size();
          dep_best_diff = BestDiffMs(depth_global_buf_, t);
          may_receive_dep = BufferMayReceiveCloserSample(
              depth_global_buf_, t, kCrossCameraSyncThreshMs);
          dep_ok = FindNearest(
              depth_global_buf_, t, kCrossCameraSyncThreshMs, depth_global);
        }
        if (rgb_ok && dep_ok) break;
        if (!may_receive_rgb && !may_receive_dep) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
      }
      if (!rgb_ok || !dep_ok) {
        static int global_miss = 0;
        if (++global_miss % 10 == 1)
          std::cout << "\033[1;31m[SYNC MISS] 全局相机"
                    << " RGB=" << (rgb_ok ? "✓" : "✗")
                    << " Depth=" << (dep_ok ? "✓" : "✗")
                    << " rgb_buf=" << rgb_global_n
                    << " dep_buf=" << dep_global_n
                    << " rgb_best=" << rgb_best_diff << "ms"
                    << " dep_best=" << dep_best_diff << "ms"
                    << " (阈值" << kCrossCameraSyncThreshMs << "ms)"
                    << " ← 检查全局相机序列号(" << serial_global_ << ")或USB连接"
                    << "\033[0m\n";
        continue;
      }
    }

    // 前视相机对齐（序列号非空时必须命中，否则丢弃当前帧）
    RgbStamp   rgb_front;
    DepthStamp depth_front;
    if (!serial_front_.empty()) {
      bool rgb_ok = false, dep_ok = false;
      double rgb_best_diff = -1.0, dep_best_diff = -1.0;
      size_t rgb_front_n = 0, dep_front_n = 0;
      for (int retry = 0; retry < 6; ++retry) {
        bool may_receive_rgb = false, may_receive_dep = false;
        {
          std::lock_guard<std::mutex> lg(rgb_front_mutex_);
          rgb_front_n = rgb_front_buf_.size();
          rgb_best_diff = BestDiffMs(rgb_front_buf_, t);
          may_receive_rgb = BufferMayReceiveCloserSample(
              rgb_front_buf_, t, kCrossCameraSyncThreshMs);
          rgb_ok = FindNearest(
              rgb_front_buf_, t, kCrossCameraSyncThreshMs, rgb_front);
        }
        {
          std::lock_guard<std::mutex> lg(depth_front_mutex_);
          dep_front_n = depth_front_buf_.size();
          dep_best_diff = BestDiffMs(depth_front_buf_, t);
          may_receive_dep = BufferMayReceiveCloserSample(
              depth_front_buf_, t, kCrossCameraSyncThreshMs);
          dep_ok = FindNearest(
              depth_front_buf_, t, kCrossCameraSyncThreshMs, depth_front);
        }
        if (rgb_ok && dep_ok) break;
        if (!may_receive_rgb && !may_receive_dep) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
      }
      if (!rgb_ok || !dep_ok) {
        static int front_miss = 0;
        if (++front_miss % 10 == 1)
          std::cout << "\033[1;31m[SYNC MISS] 前视相机"
                    << " RGB=" << (rgb_ok ? "OK" : "MISS")
                    << " Depth=" << (dep_ok ? "OK" : "MISS")
                    << " rgb_buf=" << rgb_front_n
                    << " dep_buf=" << dep_front_n
                    << " rgb_best=" << rgb_best_diff << "ms"
                    << " dep_best=" << dep_best_diff << "ms"
                    << " (阈值" << kCrossCameraSyncThreshMs << "ms)"
                    << " ← 检查前视相机序列号(" << serial_front_ << ")或USB连接"
                    << "\033[0m\n";
        continue;
      }
    }

    std::lock_guard<std::mutex> lock(h5_mutex_);
    if (is_recording_.load() && h5_file_ && ds_) {
      AppendFrameLocked(dog, motor, rgb, depth,
                        rgb_global, depth_global,
                        rgb_front, depth_front);
      if (frame_index_ % 30 == 1)
        std::cout << "[SAVED] frame=" << frame_index_ << "\n";
    }
  }
}

template <typename T>
bool ArmDogRecorder::FindNearest(std::deque<T>& buf, double target_ms,
                                 double thr_ms, T& out) {
  if (buf.empty()) return false;
  size_t best = 0;
  double best_diff = std::abs(buf[0].ts_ms - target_ms);
  for (size_t i = 1; i < buf.size(); ++i) {
    double d = std::abs(buf[i].ts_ms - target_ms);
    if (d < best_diff) { best_diff = d; best = i; }
    if (buf[i].ts_ms > target_ms) break;  // 已过时间，不必继续
  }
  if (best_diff > thr_ms) return false;
  out = buf[best];
  // 清理已过期的旧数据（保留 best 之后的）
  if (best > 0) buf.erase(buf.begin(), buf.begin() + best);
  return true;
}

template <typename T>
static double BestDiffMs(const std::deque<T>& buf, double target_ms) {
  if (buf.empty()) return -1.0;
  double best_diff = std::abs(buf.front().ts_ms - target_ms);
  for (const auto& sample : buf)
    best_diff = std::min(best_diff, std::abs(sample.ts_ms - target_ms));
  return best_diff;
}

template <typename T>
static bool BufferMayReceiveCloserSample(const std::deque<T>& buf,
                                         double target_ms,
                                         double thr_ms) {
  return buf.empty() || buf.back().ts_ms < target_ms - thr_ms;
}

// ── HDF5 写入 ─────────────────────────────────────────────────────────────────

static HighFive::DataSet CreateFloat32Dataset(HighFive::File& f,
                                               const std::string& path,
                                               size_t dim) {
  HighFive::DataSetCreateProps props;
  props.add(HighFive::Chunking({1, dim}));
  return f.createDataSet<float>(
      path,
      HighFive::DataSpace({0, dim}, {HighFive::DataSpace::UNLIMITED, dim}),
      props);
}

static HighFive::DataSet CreateUint16Dataset(HighFive::File& f,
                                              const std::string& path,
                                              size_t dim) {
  HighFive::DataSetCreateProps props;
  props.add(HighFive::Chunking({1, dim}));
  props.add(HighFive::Deflate(3));  // gzip level-3 适合深度图
  return f.createDataSet<uint16_t>(
      path,
      HighFive::DataSpace({0, dim}, {HighFive::DataSpace::UNLIMITED, dim}),
      props);
}

static HighFive::DataSet CreateJpegByteStreamDataset(HighFive::File& f,
                                                     const std::string& path,
                                                     int height,
                                                     int width,
                                                     int quality) {
  // 连续存储每帧 JPEG 的真实字节，配合同级 rgb_offset/rgb_len 定位帧。
  HighFive::DataSetCreateProps props;
  props.add(HighFive::Chunking({1024 * 1024}));
  props.add(HighFive::Deflate(1));
  auto ds = f.createDataSet<uint8_t>(
      path,
      HighFive::DataSpace({0}, {HighFive::DataSpace::UNLIMITED}),
      props);
  ds.createAttribute("encoding", std::string("jpeg"));
  ds.createAttribute("storage", std::string("byte_stream"));
  ds.createAttribute("jpeg_quality", quality);
  ds.createAttribute("original_height", height);
  ds.createAttribute("original_width", width);
  ds.createAttribute("original_channels", 3);
  ds.createAttribute("color", std::string("RGB"));
  return ds;
}

static HighFive::DataSet CreateFloat64Dataset(HighFive::File& f,
                                               const std::string& path) {
  HighFive::DataSetCreateProps props;
  props.add(HighFive::Chunking({64}));
  return f.createDataSet<double>(
      path,
      HighFive::DataSpace({0}, {HighFive::DataSpace::UNLIMITED}),
      props);
}

static HighFive::DataSet CreateUint64Dataset(HighFive::File& f,
                                             const std::string& path) {
  HighFive::DataSetCreateProps props;
  props.add(HighFive::Chunking({64}));
  return f.createDataSet<uint64_t>(
      path,
      HighFive::DataSpace({0}, {HighFive::DataSpace::UNLIMITED}),
      props);
}

void ArmDogRecorder::StartRecordingLocked() {
  // 清空历史缓冲，避免旧帧（最多 2s 前）与 motor（仅 60ms 历史）时间戳对不上
  {
    std::lock_guard<std::mutex> lg1(rgb_mutex_);
    rgb_buf_.clear();
  }
  {
    std::lock_guard<std::mutex> lg2(depth_mutex_);
    depth_buf_.clear();
  }
  {
    std::lock_guard<std::mutex> lg3(rgb_global_mutex_);
    rgb_global_buf_.clear();
  }
  {
    std::lock_guard<std::mutex> lg4(depth_global_mutex_);
    depth_global_buf_.clear();
  }
  {
    std::lock_guard<std::mutex> lg5(rgb_front_mutex_);
    rgb_front_buf_.clear();
  }
  {
    std::lock_guard<std::mutex> lg6(depth_front_mutex_);
    depth_front_buf_.clear();
  }

  const auto path = dataset_root_ + "/episode_" +
                    std::to_string(episode_index_) + ".hdf5";
  h5_file_ = std::make_unique<HighFive::File>(
      path, HighFive::File::ReadWrite | HighFive::File::Create |
                HighFive::File::Truncate);

  // /metadata
  h5_file_->createGroup("/metadata");
  h5_file_->createGroup("/observations");
  h5_file_->createGroup("/action");

  h5_file_->createAttribute("fps",  kFps);
  h5_file_->createAttribute("sim",  false);

  h5_file_->createGroup("/observations/cam_wrist");
  if (!serial_global_.empty()) h5_file_->createGroup("/observations/cam_global");
  if (!serial_front_.empty()) h5_file_->createGroup("/observations/cam_front");

  ds_ = std::make_unique<Datasets>();

  // 腕部相机
  ds_->cam_wrist_rgb        = CreateJpegByteStreamDataset(
      *h5_file_, "/observations/cam_wrist/rgb", kHeight, kWidth, kJpegQuality);
  ds_->cam_wrist_rgb_offset = CreateUint64Dataset(*h5_file_, "/observations/cam_wrist/rgb_offset");
  ds_->cam_wrist_rgb_len    = CreateUint64Dataset(*h5_file_, "/observations/cam_wrist/rgb_len");
  ds_->cam_wrist_depth   = CreateUint16Dataset (*h5_file_, "/observations/cam_wrist/depth",   kWidth * kHeight);
  // 全局相机（序列号非空才创建 dataset）
  if (!serial_global_.empty()) {
    ds_->cam_global_rgb        = CreateJpegByteStreamDataset(
        *h5_file_, "/observations/cam_global/rgb", kHeight, kWidth, kJpegQuality);
    ds_->cam_global_rgb_offset = CreateUint64Dataset(*h5_file_, "/observations/cam_global/rgb_offset");
    ds_->cam_global_rgb_len    = CreateUint64Dataset(*h5_file_, "/observations/cam_global/rgb_len");
    ds_->cam_global_depth   = CreateUint16Dataset (*h5_file_, "/observations/cam_global/depth",   kWidth * kHeight);
  }
  // 前视相机（序列号非空才创建 dataset）
  if (!serial_front_.empty()) {
    ds_->cam_front_rgb        = CreateJpegByteStreamDataset(
        *h5_file_, "/observations/cam_front/rgb", kHeight, kWidth, kJpegQuality);
    ds_->cam_front_rgb_offset = CreateUint64Dataset(*h5_file_, "/observations/cam_front/rgb_offset");
    ds_->cam_front_rgb_len    = CreateUint64Dataset(*h5_file_, "/observations/cam_front/rgb_len");
    ds_->cam_front_depth   = CreateUint16Dataset (*h5_file_, "/observations/cam_front/depth",   kWidth * kHeight);
  }

  ds_->qpos          = CreateFloat32Dataset(*h5_file_, "/observations/qpos",         17);
  ds_->action        = CreateFloat32Dataset(*h5_file_, "/action/action",             32);
  ds_->motor_vel     = CreateFloat32Dataset(*h5_file_, "/observations/motor_vel",    6);
  ds_->motor_torque  = CreateFloat32Dataset(*h5_file_, "/observations/motor_torque", 6);
  ds_->timestamps    = CreateFloat64Dataset(*h5_file_, "/metadata/timestamps");

  frame_index_ = 0;
  is_recording_.store(true);
  std::cout << "\033[1;32m"
            << "========================================\n"
            << "  [RECORDING STARTED]\n"
            << "  Episode : " << episode_index_ << "\n"
            << "  Save to : " << path << "\n"
            << "========================================\n"
            << "\033[0m";
}

void ArmDogRecorder::StopRecordingLocked() {
  if (!h5_file_) { is_recording_.store(false); return; }
  const auto path = dataset_root_ + "/episode_" +
                    std::to_string(episode_index_) + ".hdf5";
  is_recording_.store(false);

  // 写入 episode 长度
  h5_file_->createAttribute("episode_len", static_cast<int>(frame_index_));
  std::cout << "\033[1;33m"
            << "========================================\n"
            << "  [RECORDING STOPPED]\n"
            << "  Episode : " << episode_index_ << "\n"
            << "  Frames  : " << frame_index_ << "\n"
            << "  Saved to: " << path << "\n"
            << "========================================\n"
            << "\033[0m";
  ++episode_index_;

  ds_.reset();
  h5_file_.reset();
}

// 追加一行到指定 dataset（float32）
template <size_t N>
static void AppendFloat32Row(HighFive::DataSet& ds, size_t idx,
                              const std::array<float, N>& row) {
  ds.resize({idx + 1, N});
  ds.select({idx, 0}, {1, N}).write_raw(row.data());
}

static void AppendFloat32Scalar(HighFive::DataSet& ds, size_t idx, float v) {
  ds.resize({idx + 1, 1});
  ds.select({idx, 0}, {1, 1}).write_raw(&v);
}

static void AppendFloat64Scalar(HighFive::DataSet& ds, size_t idx, double v) {
  ds.resize({idx + 1});
  ds.select({idx}, {1}).write_raw(&v);
}

static void AppendUint64Scalar(HighFive::DataSet& ds, size_t idx, uint64_t v) {
  ds.resize({idx + 1});
  ds.select({idx}, {1}).write_raw(&v);
}

void ArmDogRecorder::WriteJpegFrame(HighFive::DataSet& ds_rgb,
                                     HighFive::DataSet& ds_rgb_offset,
                                     HighFive::DataSet& ds_rgb_len,
                                     size_t idx, const RgbStamp& frame) {
  if (frame.data.empty()) {
    const auto dims = ds_rgb.getDimensions();
    const uint64_t offset = dims.empty() ? 0 : static_cast<uint64_t>(dims[0]);
    AppendUint64Scalar(ds_rgb_offset, idx, offset);
    AppendUint64Scalar(ds_rgb_len, idx, 0);
    return;
  }
  cv::Mat img(kHeight, kWidth, CV_8UC3,
              const_cast<uint8_t*>(frame.data.data()));
  cv::Mat bgr;
  cv::cvtColor(img, bgr, cv::COLOR_RGB2BGR);
  std::vector<uint8_t> jpeg;
  if (!cv::imencode(".jpg", bgr, jpeg,
                    {cv::IMWRITE_JPEG_QUALITY, kJpegQuality})) {
    const auto dims = ds_rgb.getDimensions();
    const uint64_t offset = dims.empty() ? 0 : static_cast<uint64_t>(dims[0]);
    AppendUint64Scalar(ds_rgb_offset, idx, offset);
    AppendUint64Scalar(ds_rgb_len, idx, 0);
    return;
  }

  const auto dims = ds_rgb.getDimensions();
  const size_t offset = dims.empty() ? 0 : dims[0];
  ds_rgb.resize({offset + jpeg.size()});
  ds_rgb.select({offset}, {jpeg.size()}).write_raw(jpeg.data());
  AppendUint64Scalar(ds_rgb_offset, idx, static_cast<uint64_t>(offset));
  AppendUint64Scalar(ds_rgb_len, idx, static_cast<uint64_t>(jpeg.size()));
}

void ArmDogRecorder::WriteDepthFrame(HighFive::DataSet& ds_depth,
                                      size_t idx, const DepthStamp& frame) {
  const size_t npx = kWidth * kHeight;
  ds_depth.resize({idx + 1, npx});
  if (frame.data.empty()) {
    std::vector<uint16_t> zeros(npx, 0);
    ds_depth.select({idx, 0}, {1, npx}).write_raw(zeros.data());
  } else {
    ds_depth.select({idx, 0}, {1, npx}).write_raw(frame.data.data());
  }
}

void ArmDogRecorder::AppendFrameLocked(
    const DogPoseStamp& dog,
    const MotorStamp&   motor,
    const RgbStamp&     rgb_wrist,
    const DepthStamp&   depth_wrist,
    const RgbStamp&     rgb_global,
    const DepthStamp&   depth_global,
    const RgbStamp&     rgb_front,
    const DepthStamp&   depth_front) {
  const size_t idx = frame_index_++;

  // 时间戳（以腕部 RGB 帧为准）
  AppendFloat64Scalar(ds_->timestamps, idx, rgb_wrist.ts_ms);

  // qpos 17维: [0-6]=臂+夹爪, [7-13]=0, [14-16]=x/y/yaw
  std::array<float, 17> qpos17{};
  for (int i = 0; i < 7; ++i) qpos17[i] = motor.qpos[i];
  qpos17[14] = dog.pose[0];  // x
  qpos17[15] = dog.pose[1];  // y
  qpos17[16] = dog.pose[5];  // yaw

  // action 32维: [0-6]=臂+夹爪, [7-13]=0, [14-16]=底座速度, [17-31]=0
  std::array<float, 32> action32{};
  for (int i = 0; i < 7; ++i) action32[i] = motor.action[i];
  action32[14] = motor.nav_cmd[0];  // x_vel
  action32[15] = motor.nav_cmd[1];  // y_vel
  action32[16] = motor.nav_cmd[2];  // yaw_vel

  AppendFloat32Row(ds_->qpos,         idx, qpos17);
  AppendFloat32Row(ds_->action,       idx, action32);
  AppendFloat32Row(ds_->motor_vel,    idx, motor.vel);
  AppendFloat32Row(ds_->motor_torque, idx, motor.tau);

  // 腕部相机
  WriteJpegFrame (ds_->cam_wrist_rgb, ds_->cam_wrist_rgb_offset,
                  ds_->cam_wrist_rgb_len, idx, rgb_wrist);
  WriteDepthFrame(ds_->cam_wrist_depth, idx, depth_wrist);

  // 全局相机（dataset 在 serial_global_ 非空时才存在）
  if (!serial_global_.empty()) {
    WriteJpegFrame (ds_->cam_global_rgb, ds_->cam_global_rgb_offset,
                    ds_->cam_global_rgb_len, idx, rgb_global);
    WriteDepthFrame(ds_->cam_global_depth, idx, depth_global);
  }

  // 前视相机（dataset 在 serial_front_ 非空时才存在）
  if (!serial_front_.empty()) {
    WriteJpegFrame (ds_->cam_front_rgb, ds_->cam_front_rgb_offset,
                    ds_->cam_front_rgb_len, idx, rgb_front);
    WriteDepthFrame(ds_->cam_front_depth, idx, depth_front);
  }
}

// ── 公开接口 ──────────────────────────────────────────────────────────────────

void ArmDogRecorder::ToggleRecording() {
  if (camera_source_ == "ros2") {
    std::cout << "[ArmDogRecorder] HDF5 recording is disabled in ROS2 camera mode; "
                 "OpenPI inference still consumes the ROS2 image topics\n";
    return;
  }
  std::lock_guard<std::mutex> lock(h5_mutex_);
  if (is_recording_.load()) {
    StopRecordingLocked();
  } else {
    StartRecordingLocked();
  }
}

void ArmDogRecorder::DeleteLastEpisode() {
  std::lock_guard<std::mutex> lock(h5_mutex_);
  if (is_recording_.load()) {
    std::cout << "[ArmDogRecorder] can't delete while recording\n";
    return;
  }
  const int target = episode_index_ - 1;
  if (target < 0) return;
  const auto path = dataset_root_ + "/episode_" + std::to_string(target) + ".hdf5";
  std::error_code ec;
  if (std::filesystem::remove(path, ec)) {
    episode_index_ = target;
    std::cout << "[ArmDogRecorder] deleted " << path << "\n";
  } else {
    std::cerr << "[ArmDogRecorder] delete failed: " << ec.message() << "\n";
  }
}

}  // namespace utils
