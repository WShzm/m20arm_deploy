#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cctype>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <deque>
#include <filesystem>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include <highfive/H5DataSet.hpp>
#include <highfive/H5DataSpace.hpp>
#include <highfive/H5File.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#if defined(HAVE_REALSENSE2) && __has_include(<librealsense2/rs.hpp>)
#include <librealsense2/rs.hpp>
#define HDF5_RECORD_HAS_REALSENSE 1
#else
#define HDF5_RECORD_HAS_REALSENSE 0
#endif

namespace humanoid {

class Hdf5Record {
 public:
  static std::string MakeTimestampedRoot() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t t = std::chrono::system_clock::to_time_t(now);
    std::tm tm{};
    localtime_r(&t, &tm);
    char buf[96];
    std::strftime(buf, sizeof(buf),
                  "/home/user/ssd_data/yc/record_data_%Y%m%d_%H%M%S",
                  &tm);
    return std::string(buf);
  }

  explicit Hdf5Record(const std::string& dataset_root = "")
      : dataset_root_(std::filesystem::path(
            dataset_root.empty() ? MakeTimestampedRoot() : dataset_root
        ).lexically_normal())
 {
    try {
      std::filesystem::create_directories(dataset_root_);
      episode_index_ = DetermineNextEpisodeIndex(dataset_root_);
      InitializeCamerasLocked();
      thread_running_.store(true);
      record_thread_ = std::thread(&Hdf5Record::RecordingLoop, this);
      writer_thread_ = std::thread(&Hdf5Record::WriterLoop, this);
      std::cout << "[Hdf5Record] dataset root: " << dataset_root_.string()
                << ", next episode: " << episode_index_ << std::endl;
    } catch (const std::exception& e) {
      std::cerr << "[Hdf5Record] init failed: " << e.what() << std::endl;
    }
  }

  ~Hdf5Record() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      StopRecordingLocked();
      ShutdownCamerasLocked();
    }
    thread_running_.store(false);
    write_cv_.notify_all();
    if (record_thread_.joinable()) {
      record_thread_.join();
    }
    if (writer_thread_.joinable()) {
      writer_thread_.join();
    }
  }

  void ToggleRecording() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_recording_.load()) {
      StopRecordingLocked();
    } else {
      StartRecordingLocked();
    }
  }

  void DeleteLastEpisode() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_recording_.load()) {
      std::cout << "[Hdf5Record] ignore delete while recording" << std::endl;
      return;
    }

    const int target_idx = episode_index_ - 1;
    if (target_idx < 0) {
      std::cout << "[Hdf5Record] no episode to delete" << std::endl;
      return;
    }

    const auto target =
        dataset_root_ / ("episode_" + std::to_string(target_idx) + ".hdf5");
    if (!std::filesystem::exists(target)) {
      std::cout << "[Hdf5Record] episode not exists: " << target.string()
                << std::endl;
      return;
    }

    std::error_code ec;
    const bool ok = std::filesystem::remove(target, ec);
    if (ok) {
      episode_index_ = target_idx;
      std::cout << "[Hdf5Record] deleted: " << target.string() << std::endl;
    } else {
      std::cerr << "[Hdf5Record] delete failed: " << ec.message() << std::endl;
    }
  }

  void AddFrame(const std::vector<double>& qpos,
                const std::vector<double>& action,
                bool is_terminal = false) {
    std::lock_guard<std::mutex> lock(state_buf_mutex_);
    state_buf_.push_back(
        {NowMs(), std::vector<double>(qpos), std::vector<double>(action), is_terminal});
    if (state_buf_.size() > kMaxStateBuf) {
      state_buf_.pop_front();
    }
  }

  bool IsRecording() const { return is_recording_.load(); }

 private:
  struct FrameData {
    std::vector<unsigned char> frame;
    double timestamp_ms{0.0};
  };

  struct RobotStateData {
    double timestamp_ms{0.0};
    std::vector<double> qpos;
    std::vector<double> action;
    bool is_terminal{false};
  };

  struct SyncedSample {
    RobotStateData state;
    std::array<std::vector<unsigned char>, 3> images;
  };

  static constexpr int kWidth = 640;
  static constexpr int kHeight = 480;
  static constexpr int kChannels = 3;
  static constexpr int kFps = 30;
  static constexpr double kSyncMs = 20.0;
  static constexpr size_t kMaxStateBuf = 200;
  static constexpr size_t kMaxFrameBuf = 5;
  static constexpr int kJpegQuality = 95;

  static double NowMs() {
    const auto now = std::chrono::system_clock::now();
    return static_cast<double>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            now.time_since_epoch())
            .count());
  }

  static int DetermineNextEpisodeIndex(const std::filesystem::path& root) {
    int max_idx = -1;
    if (!std::filesystem::exists(root)) {
      return 0;
    }
    const std::string prefix = "episode_";
    for (const auto& entry : std::filesystem::directory_iterator(root)) {
      if (!entry.is_regular_file()) {
        continue;
      }
      const auto p = entry.path();
      if (p.extension() != ".hdf5") {
        continue;
      }
      const auto stem = p.stem().string();
      if (stem.rfind(prefix, 0) != 0) {
        continue;
      }
      const auto idx_str = stem.substr(prefix.size());
      if (idx_str.empty() ||
          !std::all_of(idx_str.begin(), idx_str.end(), [](char c) {
            return std::isdigit(static_cast<unsigned char>(c)) != 0;
          })) {
        continue;
      }
      max_idx = std::max(max_idx, std::stoi(idx_str));
    }
    return max_idx + 1;
  }

  static const char* CameraName(size_t idx) {
    if (idx == 0) {
      return "cam_d405_left";
    }
    if (idx == 1) {
      return "cam_d405_right";
    }
    return "cam_d435";
  }

  void StartRecordingLocked() {
    if (is_recording_.load()) {
      return;
    }

    const auto file_path =
        dataset_root_ / ("episode_" + std::to_string(episode_index_) + ".hdf5");
    h5_file_ = std::make_unique<HighFive::File>(
        file_path.string(), HighFive::File::ReadWrite | HighFive::File::Create |
                                HighFive::File::Truncate);

    h5_file_->createAttribute("fps", kFps);
    h5_file_->createAttribute("sim", false);
    h5_file_->createGroup("/observations/images");
    h5_file_->createGroup("/action");
    h5_file_->createGroup("/mask");
    h5_file_->createGroup("/meta");

    recording_camera_enabled_ = camera_enabled_;
    if (recording_camera_enabled_[0]) {
      ds_img_l_ = CreateImageDatasetLocked(
          "/observations/images/cam_d405_left", ds_img_l_offset_, ds_img_l_len_);
    }
    if (recording_camera_enabled_[1]) {
      ds_img_r_ = CreateImageDatasetLocked(
          "/observations/images/cam_d405_right", ds_img_r_offset_, ds_img_r_len_);
    }
    if (recording_camera_enabled_[2]) {
      ds_img_h_ = CreateImageDatasetLocked(
          "/observations/images/cam_d435", ds_img_h_offset_, ds_img_h_len_);
    }

    frame_index_ = 0;
    // Count only frames that enter camera buffers after recording starts.
    camera_buf_enter_count_.fill(0);
    qpos_dim_ = 0;
    action_dim_ = 0;
    state_datasets_initialized_ = false;
    is_recording_.store(true);

    std::cout << "[Hdf5Record] start recording episode " << episode_index_
              << std::endl;
  }

  void StopRecordingLocked() {
    if (!h5_file_) {
      is_recording_.store(false);
      return;
    }

    if (is_recording_.load()) {
      is_recording_.store(false);
      WaitForPendingWritesLocked();
      h5_file_->createAttribute("episode_len", frame_index_);
      std::cout << "[Hdf5Record] stop recording episode " << episode_index_
                << ", frames: " << frame_index_ << std::endl;
      PrintCameraBufferStatsLocked();
      ++episode_index_;
    }

    h5_file_.reset();
    ds_qpos_ = HighFive::DataSet();
    ds_action_ = HighFive::DataSet();
    ds_action_mask_ = HighFive::DataSet();
    ds_is_terminal_ = HighFive::DataSet();
    ds_img_l_ = HighFive::DataSet();
    ds_img_r_ = HighFive::DataSet();
    ds_img_h_ = HighFive::DataSet();
    ds_img_l_offset_ = HighFive::DataSet();
    ds_img_r_offset_ = HighFive::DataSet();
    ds_img_h_offset_ = HighFive::DataSet();
    ds_img_l_len_ = HighFive::DataSet();
    ds_img_r_len_ = HighFive::DataSet();
    ds_img_h_len_ = HighFive::DataSet();
    qpos_dim_ = 0;
    action_dim_ = 0;
    frame_index_ = 0;
    state_datasets_initialized_ = false;
  }

  HighFive::DataSet CreateImageDatasetLocked(const std::string& path,
                                             HighFive::DataSet& offset_ds,
                                             HighFive::DataSet& len_ds) {
    const std::vector<size_t> dims = {0};
    const std::vector<size_t> max_dims = {HighFive::DataSpace::UNLIMITED};
    HighFive::DataSetCreateProps props;
    props.add(HighFive::Chunking({1024 * 1024}));
    props.add(HighFive::Deflate(1));
    auto ds = h5_file_->createDataSet<unsigned char>(
        path, HighFive::DataSpace(dims, max_dims), props);
    ds.createAttribute("encoding", std::string("jpeg"));
    ds.createAttribute("storage", std::string("byte_stream"));
    ds.createAttribute("jpeg_quality", kJpegQuality);
    ds.createAttribute("original_height", kHeight);
    ds.createAttribute("original_width", kWidth);
    ds.createAttribute("original_channels", kChannels);
    ds.createAttribute("color", std::string("RGB"));
    ds.createAttribute("dtype", std::string("uint8"));

    const std::vector<size_t> len_dims = {0};
    const std::vector<size_t> len_max_dims = {HighFive::DataSpace::UNLIMITED};
    HighFive::DataSetCreateProps offset_props;
    offset_props.add(HighFive::Chunking({64}));
    offset_ds = h5_file_->createDataSet<uint64_t>(
        path + "_offset", HighFive::DataSpace(len_dims, len_max_dims), offset_props);
    HighFive::DataSetCreateProps len_props;
    len_props.add(HighFive::Chunking({64}));
    len_ds = h5_file_->createDataSet<uint64_t>(
        path + "_len", HighFive::DataSpace(len_dims, len_max_dims), len_props);
    return ds;
  }

  HighFive::DataSet CreateStateDatasetLocked(const std::string& path,
                                             size_t dim) {
    const std::vector<size_t> dims = {0, dim};
    const std::vector<size_t> max_dims = {HighFive::DataSpace::UNLIMITED, dim};
    HighFive::DataSetCreateProps props;
    props.add(HighFive::Chunking({1, dim}));
    auto ds =
        h5_file_->createDataSet<double>(path, HighFive::DataSpace(dims, max_dims), props);
    ds.createAttribute("layout", std::string("NF"));
    ds.createAttribute("dtype", std::string("float64"));
    return ds;
  }

  HighFive::DataSet CreateBoolDatasetLocked(const std::string& path) {
    const std::vector<size_t> dims = {0};
    const std::vector<size_t> max_dims = {HighFive::DataSpace::UNLIMITED};
    HighFive::DataSetCreateProps props;
    props.add(HighFive::Chunking({1}));
    auto ds = h5_file_->createDataSet<uint8_t>(
        path, HighFive::DataSpace(dims, max_dims), props);
    ds.createAttribute("dtype", std::string("bool"));
    return ds;
  }

  static std::vector<double> MakeActionMask() {
    std::vector<double> mask(32, 0.0);
    // 1-indexed positions 1-7 → 0-indexed 0-6 (platform joints)
    for (int i = 0; i <= 6; ++i) mask[i] = 1.0;
    // 1-indexed positions 15-17 → 0-indexed 14-16 (base joints)
    for (int i = 14; i <= 16; ++i) mask[i] = 1.0;
    return mask;
  }

  void CreateStateDatasetsLocked(const RobotStateData& state) {
    qpos_dim_ = state.qpos.size();
    action_dim_ = state.action.size();
    ds_qpos_ = CreateStateDatasetLocked("/observations/qpos", qpos_dim_);
    ds_action_ = CreateStateDatasetLocked("/action/action", action_dim_);
    ds_action_mask_ = CreateStateDatasetLocked("/mask/action_mask", 32);
    ds_is_terminal_ = CreateBoolDatasetLocked("/meta/is_terminal");
    state_datasets_initialized_ = true;
  }

  static void AppendStateRowLocked(HighFive::DataSet& ds, size_t idx,
                                   size_t dim,
                                   const std::vector<double>& values) {
    ds.resize({idx + 1, dim});
    ds.select({idx, 0}, {1, dim}).write_raw(values.data());
  }

  static void AppendImageRowLocked(HighFive::DataSet& ds,
                                   HighFive::DataSet& offset_ds,
                                   HighFive::DataSet& len_ds, size_t idx,
                                   const std::vector<unsigned char>& img) {
    const size_t expected = static_cast<size_t>(kWidth * kHeight * kChannels);
    if (img.size() != expected) {
      const auto dims = ds.getDimensions();
      const uint64_t offset = dims.empty() ? 0 : static_cast<uint64_t>(dims[0]);
      offset_ds.resize({idx + 1});
      offset_ds.select({idx}, {1}).write_raw(&offset);
      const uint64_t len = 0;
      len_ds.resize({idx + 1});
      len_ds.select({idx}, {1}).write_raw(&len);
      return;
    }

    cv::Mat rgb(kHeight, kWidth, CV_8UC3, const_cast<unsigned char*>(img.data()));
    cv::Mat bgr;
    cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);

    std::vector<unsigned char> jpeg_buf;
    const std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, kJpegQuality};
    if (!cv::imencode(".jpg", bgr, jpeg_buf, params)) {
      const auto dims = ds.getDimensions();
      const uint64_t offset = dims.empty() ? 0 : static_cast<uint64_t>(dims[0]);
      offset_ds.resize({idx + 1});
      offset_ds.select({idx}, {1}).write_raw(&offset);
      const uint64_t len = 0;
      len_ds.resize({idx + 1});
      len_ds.select({idx}, {1}).write_raw(&len);
      return;
    }

    const auto dims = ds.getDimensions();
    const size_t offset = dims.empty() ? 0 : dims[0];
    ds.resize({offset + jpeg_buf.size()});
    ds.select({offset}, {jpeg_buf.size()}).write_raw(jpeg_buf.data());

    uint64_t offset_value = static_cast<uint64_t>(offset);
    uint64_t len = static_cast<uint64_t>(jpeg_buf.size());
    offset_ds.resize({idx + 1});
    offset_ds.select({idx}, {1}).write_raw(&offset_value);
    len_ds.resize({idx + 1});
    len_ds.select({idx}, {1}).write_raw(&len);
  }

  void WriteOneSyncedFrame(const RobotStateData& state,
                           const std::array<std::vector<unsigned char>, 3>& images) {
    if (!state_datasets_initialized_) {
      CreateStateDatasetsLocked(state);
    }

    if (state.qpos.size() != qpos_dim_ || state.action.size() != action_dim_) {
      std::cerr << "[Hdf5Record] state dim mismatch, drop a synced frame."
                << std::endl;
      return;
    }

    const size_t idx = frame_index_++;
    AppendStateRowLocked(ds_qpos_, idx, qpos_dim_, state.qpos);
    AppendStateRowLocked(ds_action_, idx, action_dim_, state.action);
    AppendStateRowLocked(ds_action_mask_, idx, 32, MakeActionMask());
    const uint8_t terminal = state.is_terminal ? 1 : 0;
    ds_is_terminal_.resize({idx + 1});
    ds_is_terminal_.select({idx}, {1}).write_raw(&terminal);
    if (recording_camera_enabled_[0]) {
      AppendImageRowLocked(ds_img_l_, ds_img_l_offset_, ds_img_l_len_, idx, images[0]);
    }
    if (recording_camera_enabled_[1]) {
      AppendImageRowLocked(ds_img_r_, ds_img_r_offset_, ds_img_r_len_, idx, images[1]);
    }
    if (recording_camera_enabled_[2]) {
      AppendImageRowLocked(ds_img_h_, ds_img_h_offset_, ds_img_h_len_, idx, images[2]);
    }
  }

  void WaitForPendingWritesLocked() {
    std::unique_lock<std::mutex> write_lock(write_mutex_);
    write_cv_.wait(write_lock, [this]() {
      return pending_samples_.empty() && !writer_busy_;
    });
  }

  void EnqueueSyncedSampleLocked(RobotStateData&& state,
                                 std::array<std::vector<unsigned char>, 3>&& images) {
    {
      std::lock_guard<std::mutex> write_lock(write_mutex_);
      pending_samples_.push_back({std::move(state), std::move(images)});
    }
    write_cv_.notify_one();
  }

#if HDF5_RECORD_HAS_REALSENSE
  static void ConfigureSensor(const rs2::pipeline_profile& profile) {
    rs2::device dev = profile.get_device();
    for (auto&& sensor : dev.query_sensors()) {
      if (sensor.supports(RS2_OPTION_GLOBAL_TIME_ENABLED)) {
        sensor.set_option(RS2_OPTION_GLOBAL_TIME_ENABLED, 1);
      }
      if (sensor.supports(RS2_OPTION_ENABLE_AUTO_EXPOSURE)) {
        sensor.set_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE, 1);
      }
    }
  }

  static void StartPipeline(rs2::pipeline& pipe, const std::string& serial) {
    rs2::config cfg;
    cfg.enable_device(serial);
    cfg.enable_stream(RS2_STREAM_COLOR, kWidth, kHeight, RS2_FORMAT_RGB8, kFps);
    auto profile = pipe.start(cfg);
    ConfigureSensor(profile);
  }

  static bool ReadOneFrame(rs2::pipeline& pipe, FrameData& out) {
    static size_t fail_poll = 0, fail_null = 0, fail_size = 0, ok = 0;

    rs2::frameset fs;
    if (!pipe.poll_for_frames(&fs)) {
      ++fail_poll;
      if ((fail_poll % 500) == 0) {
        std::cerr << "[Hdf5Record] ReadOneFrame fail_poll=" << fail_poll
                  << " fail_null=" << fail_null
                  << " fail_size=" << fail_size
                  << " ok=" << ok << std::endl;
      }
      return false;
    }

    auto color = fs.get_color_frame();
    if (!color || !color.get_data()) {
      ++fail_null;
      return false;
    }

    if (color.get_width() != kWidth || color.get_height() != kHeight) {
      ++fail_size;
      std::cerr << "[Hdf5Record] size mismatch: "
                << color.get_width() << "x" << color.get_height()
                << " expect " << kWidth << "x" << kHeight << std::endl;
      return false;
    }

    ++ok;
    const size_t nbytes = static_cast<size_t>(kWidth * kHeight * kChannels);
    out.frame.resize(nbytes);
    std::memcpy(out.frame.data(), color.get_data(), nbytes);
    out.timestamp_ms = NowMs();
    return true;
  }

#endif

  void InitializeCamerasLocked() {
#if HDF5_RECORD_HAS_REALSENSE
    camera_enabled_.fill(false);
    auto try_start = [this](rs2::pipeline& pipe, const std::string& serial,
                            size_t idx, const char* name) {
      try {
        StartPipeline(pipe, serial);
        camera_enabled_[idx] = true;
        std::cout << "[Hdf5Record] camera " << name << " online (" << serial
                  << ")" << std::endl;
      } catch (const std::exception& e) {
        camera_enabled_[idx] = false;
        std::cerr << "[Hdf5Record] camera " << name << " init failed: "
                  << e.what() << ", fallback to black frames" << std::endl;
      }
    };
    try_start(pipe_l_, serial_l_, 0, "d405_left");
    try_start(pipe_r_, serial_r_, 1, "d405_right");
    try_start(pipe_h_, serial_h_, 2, "d435");
    cameras_ready_ =
        std::any_of(camera_enabled_.begin(), camera_enabled_.end(),
                    [](bool v) { return v; });
    if (!cameras_ready_) {
      std::cout << "[Hdf5Record] no camera available, using black frames"
                << std::endl;
    }
#else
    cameras_ready_ = false;
    camera_enabled_.fill(false);
    std::cout << "[Hdf5Record] RealSense disabled, using black frames"
              << std::endl;
#endif
  }

  void ShutdownCamerasLocked() {
#if HDF5_RECORD_HAS_REALSENSE
    if (camera_enabled_[0]) {
      try {
        pipe_l_.stop();
      } catch (...) {
      }
      camera_enabled_[0] = false;
    }
    if (camera_enabled_[1]) {
      try {
        pipe_r_.stop();
      } catch (...) {
      }
      camera_enabled_[1] = false;
    }
    if (camera_enabled_[2]) {
      try {
        pipe_h_.stop();
      } catch (...) {
      }
      camera_enabled_[2] = false;
    }
    cameras_ready_ = false;
#endif
  }

  void PullCameraFramesLocked() {
#if HDF5_RECORD_HAS_REALSENSE
    FrameData frame;
    if (camera_enabled_[0] && ReadOneFrame(pipe_l_, frame)) {
      buf_l_.push_back(frame);
      TrimFrameDeque(buf_l_);
      if (is_recording_.load()) {
        ++camera_buf_enter_count_[0];
      }
    }
    if (camera_enabled_[1] && ReadOneFrame(pipe_r_, frame)) {
      buf_r_.push_back(frame);
      TrimFrameDeque(buf_r_);
      if (is_recording_.load()) {
        ++camera_buf_enter_count_[1];
      }
    }
    if (camera_enabled_[2] && ReadOneFrame(pipe_h_, frame)) {
      buf_h_.push_back(frame);
      TrimFrameDeque(buf_h_);
      if (is_recording_.load()) {
        ++camera_buf_enter_count_[2];
      }
    }
#endif
  }

  void PrintCameraBufferStatsLocked() const {
    std::cout << "[Hdf5Record] camera buffer enter count:";
    for (size_t i = 0; i < camera_buf_enter_count_.size(); ++i) {
      std::cout << " " << CameraName(i) << "=" << camera_buf_enter_count_[i];
    }
    std::cout << std::endl;
  }

  static void TrimFrameDeque(std::deque<FrameData>& q) {
    while (q.size() > kMaxFrameBuf) {
      q.pop_front();
    }
  }

  bool AnyCameraEnabledLocked() const {
    return std::any_of(recording_camera_enabled_.begin(),
                       recording_camera_enabled_.end(),
                       [](bool v) { return v; });
  }

  bool EnabledCameraBufferEmptyLocked(size_t idx) const {
    if (!recording_camera_enabled_[idx]) {
      return false;
    }
    if (idx == 0) {
      return buf_l_.empty();
    }
    if (idx == 1) {
      return buf_r_.empty();
    }
    return buf_h_.empty();
  }

  const FrameData& FrontEnabledCameraFrameLocked(size_t idx) const {
    if (idx == 0) {
      return buf_l_.front();
    }
    if (idx == 1) {
      return buf_r_.front();
    }
    return buf_h_.front();
  }

  void PopEnabledCameraFrameLocked(size_t idx) {
    if (idx == 0) {
      buf_l_.pop_front();
    } else if (idx == 1) {
      buf_r_.pop_front();
    } else {
      buf_h_.pop_front();
    }
  }

  void PopEarliestEnabledCameraFrameLocked() {
    size_t earliest_idx = 3;
    double earliest_t = 0.0;
    for (size_t i = 0; i < 3; ++i) {
      if (EnabledCameraBufferEmptyLocked(i)) {
        return;
      }
      if (!recording_camera_enabled_[i]) {
        continue;
      }
      const double t = FrontEnabledCameraFrameLocked(i).timestamp_ms;
      if (earliest_idx == 3 || t < earliest_t) {
        earliest_idx = i;
        earliest_t = t;
      }
    }
    if (earliest_idx < 3) {
      PopEnabledCameraFrameLocked(earliest_idx);
    }
  }

  bool FindMatchedStateLocked(double image_t, RobotStateData& matched_state) {
    std::lock_guard<std::mutex> lock(state_buf_mutex_);
    if (state_buf_.empty()) {
      return false;
    }
    bool found = false;
    size_t matched_idx = 0;
    double min_diff = 1e9;
    for (size_t i = 0; i < state_buf_.size(); ++i) {
      const auto& s = state_buf_[i];
      if (s.timestamp_ms > image_t) {
        break;
      }
      const double diff = std::abs(image_t - s.timestamp_ms);
      if (diff < min_diff) {
        min_diff = diff;
        matched_state = s;
        matched_idx = i;
        found = true;
      }
    }
    if (!found) {
      return false;
    }
    state_buf_.erase(state_buf_.begin(), state_buf_.begin() + matched_idx + 1);
    return true;
  }

  void SyncAndQueueWithAvailableCamerasLocked() {
    if (!h5_file_ || !is_recording_.load()) {
      return;
    }
    if (!AnyCameraEnabledLocked()) {
      return;
    }

    for (size_t i = 0; i < 3; ++i) {
      if (EnabledCameraBufferEmptyLocked(i)) {
        return;
      }
    }

    double min_t = 0.0;
    double max_t = 0.0;
    bool has_time = false;
    for (size_t i = 0; i < 3; ++i) {
      if (!recording_camera_enabled_[i]) {
        continue;
      }
      const double t = FrontEnabledCameraFrameLocked(i).timestamp_ms;
      if (!has_time) {
        min_t = t;
        max_t = t;
        has_time = true;
      } else {
        min_t = std::min(min_t, t);
        max_t = std::max(max_t, t);
      }
    }

    if (!has_time) {
      return;
    }
    if ((max_t - min_t) > kSyncMs) {
      PopEarliestEnabledCameraFrameLocked();
      return;
    }

    RobotStateData matched_state;
    if (!FindMatchedStateLocked(min_t, matched_state)) {
      PopEarliestEnabledCameraFrameLocked();
      return;
    }

    std::array<std::vector<unsigned char>, 3> images;
    for (size_t i = 0; i < 3; ++i) {
      if (!recording_camera_enabled_[i]) {
        continue;
      }
      images[i] = FrontEnabledCameraFrameLocked(i).frame;
      PopEnabledCameraFrameLocked(i);
    }
    EnqueueSyncedSampleLocked(std::move(matched_state), std::move(images));
  }

  void TrimIdleBuffersLocked() {
    {
      std::lock_guard<std::mutex> lock(state_buf_mutex_);
      while (state_buf_.size() > kMaxStateBuf / 2) {
        state_buf_.pop_front();
      }
    }
    while (buf_l_.size() > 1) {
      buf_l_.pop_front();
    }
    while (buf_r_.size() > 1) {
      buf_r_.pop_front();
    }
    while (buf_h_.size() > 1) {
      buf_h_.pop_front();
    }
  }

  void RecordingLoop() {
    while (thread_running_.load()) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        PullCameraFramesLocked();
        if (is_recording_.load()) {
          SyncAndQueueWithAvailableCamerasLocked();
        } else {
          TrimIdleBuffersLocked();
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  void WriterLoop() {
    while (true) {
      SyncedSample sample;
      {
        std::unique_lock<std::mutex> write_lock(write_mutex_);
        write_cv_.wait(write_lock, [this]() {
          return !pending_samples_.empty() || !thread_running_.load();
        });
        if (pending_samples_.empty()) {
          if (!thread_running_.load()) {
            return;
          }
          continue;
        }
        writer_busy_ = true;
        sample = std::move(pending_samples_.front());
        pending_samples_.pop_front();
      }

      WriteOneSyncedFrame(sample.state, sample.images);

      {
        std::lock_guard<std::mutex> write_lock(write_mutex_);
        writer_busy_ = false;
        if (pending_samples_.empty()) {
          write_cv_.notify_all();
        }
      }
    }
  }

 private:
  std::filesystem::path dataset_root_;
  std::atomic<bool> is_recording_{false};
  std::atomic<bool> thread_running_{false};
  mutable std::mutex mutex_;
  mutable std::mutex state_buf_mutex_;
  mutable std::mutex write_mutex_;
  std::condition_variable write_cv_;

  int episode_index_{0};
  size_t frame_index_{0};

  size_t qpos_dim_{0};
  size_t action_dim_{0};
  bool state_datasets_initialized_{false};

  std::unique_ptr<HighFive::File> h5_file_;
  HighFive::DataSet ds_qpos_;
  HighFive::DataSet ds_action_;
  HighFive::DataSet ds_action_mask_;
  HighFive::DataSet ds_is_terminal_;
  HighFive::DataSet ds_img_l_;
  HighFive::DataSet ds_img_r_;
  HighFive::DataSet ds_img_h_;
  HighFive::DataSet ds_img_l_offset_;
  HighFive::DataSet ds_img_r_offset_;
  HighFive::DataSet ds_img_h_offset_;
  HighFive::DataSet ds_img_l_len_;
  HighFive::DataSet ds_img_r_len_;
  HighFive::DataSet ds_img_h_len_;

  std::deque<RobotStateData> state_buf_;
  std::deque<SyncedSample> pending_samples_;
  std::deque<FrameData> buf_l_;
  std::deque<FrameData> buf_r_;
  std::deque<FrameData> buf_h_;
  bool writer_busy_{false};
  std::thread record_thread_;
  std::thread writer_thread_;

  std::array<bool, 3> camera_enabled_{false, false, false};
  std::array<bool, 3> recording_camera_enabled_{false, false, false};
  std::array<size_t, 3> camera_buf_enter_count_{0, 0, 0};
  bool cameras_ready_{false};

  std::string serial_l_{"409122274895"};
  std::string serial_r_{"409122272613"};
  std::string serial_h_{"243622070662"};

#if HDF5_RECORD_HAS_REALSENSE
  rs2::pipeline pipe_l_;
  rs2::pipeline pipe_r_;
  rs2::pipeline pipe_h_;
#endif
};

}  // namespace humanoid
