#ifndef TEST_STATE_HPP_
#define TEST_STATE_HPP_

#include "state_base.h"
#include "arm_control.h"
#include "scurve_planner.h"
#include "teleoperation.h"
#include "vr_data.h"
#include "armdog_collect_state.hpp"
#include "openpi_policy_bridge.hpp"
#include "long_task_detector_bridge.hpp"
#include "drdds/core/drdds_core.h"

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

using namespace Trajectory;
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <utility>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
static float NormalizePolicyGripper(float q_rad){
    constexpr float range = TELEOP_GRIPPER_JOINT_MAX - TELEOP_GRIPPER_JOINT_MIN;
    // Dataset/model convention: 1=open, 0=closed.
    return std::clamp((TELEOP_GRIPPER_JOINT_MAX - q_rad) / range, 0.0f, 1.0f);
}

static float DenormalizePolicyGripper(float normalized){
    constexpr float range = TELEOP_GRIPPER_JOINT_MAX - TELEOP_GRIPPER_JOINT_MIN;
    return std::clamp(TELEOP_GRIPPER_JOINT_MAX - std::clamp(normalized, 0.0f, 1.0f) * range,
                        TELEOP_GRIPPER_JOINT_MIN, TELEOP_GRIPPER_JOINT_MAX);
}

static bool GetEnvBool(const char* name, bool fallback){
    const char* value = std::getenv(name);
    if (value == nullptr || value[0] == '\0') return fallback;
    std::string s(value);
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return s == "1" || s == "true" || s == "yes" || s == "on";
}

static int GetEnvInt(const char* name, int fallback){
    const char* value = std::getenv(name);
    if (value == nullptr || value[0] == '\0') return fallback;
    try {
        return std::stoi(value);
    } catch (...) {
        return fallback;
    }
}

static double GetEnvDouble(const char* name, double fallback){
    const char* value = std::getenv(name);
    if (value == nullptr || value[0] == '\0') return fallback;
    try {
        return std::stod(value);
    } catch (...) {
        return fallback;
    }
}

static std::string GetEnvString(const char* name, const std::string& fallback){
    const char* value = std::getenv(name);
    if (value == nullptr || value[0] == '\0') return fallback;
    return value;
}

static double OpenPiWallClockMs(){
    using clock = std::chrono::system_clock;
    return std::chrono::duration<double, std::milli>(clock::now().time_since_epoch()).count();
}

static double AtomicMonotonicMs(){
    using clock = std::chrono::steady_clock;
    return std::chrono::duration<double, std::milli>(clock::now().time_since_epoch()).count();
}

static constexpr const char* kOpenPiTag = "\033[1;96m[OpenPI]\033[0m";
static constexpr const char* kOpenPiOk = "\033[1;32m";
static constexpr const char* kOpenPiWarn = "\033[1;33m";
static constexpr const char* kOpenPiErr = "\033[1;31m";
static constexpr const char* kOpenPiReset = "\033[0m";
static constexpr std::array<float, 6> kArmTotalTorqueEnvelope = {126.0f, 126.0f, 126.0f, 50.0f, 50.0f, 50.0f};

static std::string CaptureTimestampForPath(){
    std::time_t now = std::time(nullptr);
    std::tm tm{};
    localtime_r(&now, &tm);
    char buf[64];
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
    return buf;
}

static pinocchio::SE3Tpl<float> SE3FromT(const Eigen::Matrix4f& T){
    return pinocchio::SE3Tpl<float>(T.block<3,3>(0,0), T.block<3,1>(0,3));
}
static void PrintSE3(const char* tag, const pinocchio::SE3Tpl<float>& T){
    Eigen::Quaternionf q(T.rotation());
    q.normalize();
    std::cout << "[" << tag << "] p=" << T.translation().transpose()
                << " quat(xyzw)=" << q.x() << " " << q.y() << " " << q.z() << " " << q.w()
                << "\n";
}
static inline void PrintSE3(const std::string& tag, const pinocchio::SE3Tpl<float>& T){
    Eigen::Vector3f p = T.translation();
    Eigen::Matrix3f R = T.rotation();
    Eigen::Quaternionf q(R);
    q.normalize();

    std::cout << std::fixed << std::setprecision(5);
    std::cout << tag
                << " p=" << p.transpose()
                << " quat(xyzw)=" << q.x() << " " << q.y() << " " << q.z() << " " << q.w()
                << "\n";
}
static inline void PrintPose7(const std::string& tag, const Eigen::Matrix<float,7,1>& pose){
    std::cout << std::fixed << std::setprecision(5);
    std::cout << tag
                << " xyz=" << pose(0) << " " << pose(1) << " " << pose(2)
                << " quat(xyzw)=" << pose(3) << " " << pose(4) << " " << pose(5) << " " << pose(6)
                << "\n";
}
static inline void PrintTwist6(const std::string& tag, const Eigen::Matrix<float,6,1>& tw){
    std::cout << std::fixed << std::setprecision(5);
    std::cout << tag
                << " v=" << tw.head<3>().transpose()
                << " w=" << tw.tail<3>().transpose()
                << "\n";
}

namespace manipulator {
namespace {

float GripperOpenPosition() { return TELEOP_GRIPPER_JOINT_MIN; }
float GripperClosedPosition() { return TELEOP_GRIPPER_JOINT_MAX; }
float GripperLowerLimit() {
    return std::min(GripperOpenPosition(), GripperClosedPosition());
}
float GripperUpperLimit() {
    return std::max(GripperOpenPosition(), GripperClosedPosition());
}
float ClampGripperPos(float value) {
    return std::clamp(value, GripperLowerLimit(), GripperUpperLimit());
}
float GripperCloseDirection() {
    return GripperClosedPosition() >= GripperOpenPosition() ? 1.0f : -1.0f;
}
bool IsGripperClosing(float target, float current) {
  constexpr float kGripperCloseDeadband = 0.005f;
    return GripperCloseDirection() *
                (ClampGripperPos(target) - ClampGripperPos(current)) >
            kGripperCloseDeadband;
}
const char* LongTaskStageName(int stage) {
    switch (stage) {
        case 0: return "OPEN";
        case 1: return "KNOB";
        case 2: return "BUTTON";
        case 3: return "CLOSE";
        default: return "NONE";
    }
}
}  // namespace


class TestState : public StateBase {
private:
    float state_enter_time_, run_time_, init_duration_, total_duration_,task_time_;
    VecXf kp_, kd_, joint_pos_, joint_vel_, joint_tau_, joint_pos_init_, joint_vel_init_, joint_pos_goal_, time_list_;
    MatXf joint_cmd_, plan_traj_;
    int cycle_ = 0;
    enum class OpenPiBurstState { kIdle, kRunning };
    enum class AtomicSkillState {
        kInitializing,
        kWaitingInput,
        kWaitingServiceReady,
        kRunningVla,
        kAwaitingRecovery,
        kFault,
    };
    enum class AtomicExecutorState : int32_t {
        kNotReady = 0,
        kReady = 1,
        kRunning = 2,
        kSuccess = 3,
        kFailed = -1,
        kRejected = -2,
        kAborted = -3,
    };
    enum class AtomicSkillOutcome { kRunning, kSuccess, kFailed, kAborted };
    struct AtomicActionInbox {
        int32_t action_code{0};
        uint64_t action_generation{0};
        uint64_t consumed_action_generation{0};
        bool has_action{false};
    };
    enum class OpenPiArmPhase {
        kFreeSpace,
        kContactCandidate,
        kContactPush,
        kVerify,
        kAbort,
    };
    OpenPiBurstState openpi_burst_state_ = OpenPiBurstState::kIdle;
    AtomicSkillState atomic_skill_state_ = AtomicSkillState::kInitializing;
    AtomicActionInbox atomic_action_inbox_;
    std::mutex atomic_action_mutex_;
    std::unique_ptr<ChannelStdMsgInt32> atomic_action_kind_sub_;
    std::unique_ptr<ChannelStdMsgInt32> atomic_executor_state_pub_;
    std::unique_ptr<ChannelString> atomic_task_result_pub_;
    std::unique_ptr<ChannelStdMsgInt32> atomic_task_result_int_pub_;
    std::atomic<bool> atomic_task_accept_enabled_{false};
    std::atomic<bool> long_task_start_latched_{false};
    int32_t active_atomic_action_code_ = 0;
    bool atomic_task_active_ = false;
    bool atomic_task_manual_triggered_ = false;
    int32_t manual_openpi_action_code_ = 62;
    bool openpi_breaker_contact_enabled_ = true;
    bool openpi_dataset_matched_gripper_ = false;
    bool openpi_temporal_completion_history_ = false;
    bool openpi_task3_history2_state_ = false;
    double atomic_service_request_ms_ = 0.0;
    double atomic_service_ready_timeout_ms_ = 240000.0;
    int32_t atomic_last_executor_state_ = std::numeric_limits<int32_t>::min();
    OpenPiArmPhase openpi_arm_phase_ = OpenPiArmPhase::kFreeSpace;
    std::shared_ptr<OpenPiPolicyBridge> openpi_bridge_;
    std::shared_ptr<LongTaskDetectorBridge> long_task_detector_bridge_;
    bool long_task_loop_enabled_ = false;
    bool long_task_detector_enabled_ = false;
    bool long_task_timed_loop_enabled_ = false;
    double long_task_timeout_s_ = 120.0;
    std::array<double, 4> long_task_stage_timeouts_s_{{35.0, 40.0, 20.0, 35.0}};
    int long_task_active_stage_index_ = 0;
    int long_task_active_stage_generation_ = 0;
    uint64_t long_task_last_detector_request_id_ = 0;
    double long_task_stage_started_ms_ = 0.0;
    std::string long_task_result_bits_ = "0000";
    bool long_task_result_pending_ = false;
    bool long_task_terminal_success_ = false;
    // Human V->D recovery uses the legacy ResetState destination (all joints
    // zero); detector success/timeout keeps the long-task safe-home target.
    bool long_task_manual_recovery_ = false;
    // After an automatic long-task home, consume the next D inside TestState so
    // the move to zero keeps full arm support instead of entering ResetState.
    bool long_task_post_auto_home_reset_available_ = false;
    uint32_t last_policy_replay_toggle_seq_ = 0;
    uint32_t last_policy_capture_seq_ = 0;
    int openpi_obs_decim_counter_ = 0;
    int openpi_burst_steps_target_ = 5;
    int openpi_burst_steps_done_ = 0;
    uint64_t openpi_session_id_ = 0;
    uint64_t openpi_last_consumed_request_id_ = 0;
    uint64_t openpi_active_request_id_ = 0;
    uint64_t openpi_chunk_request_id_ = 0;
    std::vector<std::array<float, 7>> openpi_action_chunk_;
    std::vector<std::array<float, 3>> openpi_base_action_chunk_;
    size_t openpi_action_chunk_index_ = 0;
    size_t openpi_active_start_index_ = 0;
    int openpi_active_steps_executed_ = 0;
    OpenPiBridgeAction openpi_pending_action_;
    bool openpi_pending_action_valid_ = false;
    bool openpi_request_needed_ = false;
    int openpi_exec_min_steps_ = 10;
    int openpi_exec_target_steps_ = 12;
    int openpi_exec_max_steps_ = 15;
    int openpi_switch_blend_steps_ = 6;
    double openpi_latency_guard_ms_ = 150.0;
    int openpi_alignment_search_back_ = 2;
    int openpi_alignment_search_forward_ = 4;
    float openpi_alignment_velocity_weight_ = 0.02f;
    float openpi_alignment_acceleration_weight_ = 0.001f;
    float openpi_max_start_joint_error_rad_ = 0.35f;
    bool openpi_coordinated_arm_motion_ = false;
    float openpi_arm_velocity_limit_rad_s_ = 0.35f;
    float openpi_arm_acceleration_limit_rad_s2_ = 1.5f;
    float openpi_arm_tracking_error_limit_rad_ = 0.03f;
    float openpi_arm_contact_velocity_limit_rad_s_ = 0.20f;
    float openpi_arm_contact_acceleration_limit_rad_s2_ = 1.0f;
    float openpi_arm_contact_tracking_error_limit_rad_ = 0.04f;
    float openpi_arm_contact_torque_budget_ratio_ = 0.50f;
    float openpi_arm_contact_policy_error_rad_ = 0.04f;
    float openpi_arm_contact_command_error_rad_ = 0.036f;
    float openpi_arm_contact_velocity_threshold_rad_s_ = 0.02f;
    float openpi_arm_contact_torque_rise_nm_ = 4.0f;
    float openpi_arm_contact_candidate_s_ = 0.18f;
    float openpi_arm_tracking_fault_s_ = 0.30f;
    float openpi_arm_contact_force_max_n_ = 25.0f;
    float openpi_arm_contact_force_ramp_s_ = 0.50f;
    float openpi_arm_contact_force_ramp_down_s_ = 0.20f;
    float openpi_arm_contact_push_timeout_s_ = 0.75f;
    float openpi_arm_contact_attempt_timeout_s_ = 1.0f;
    float openpi_arm_contact_verify_s_ = 0.20f;
    float openpi_arm_contact_progress_m_ = 0.002f;
    float openpi_arm_contact_progress_velocity_m_s_ = 0.005f;
    float openpi_arm_contact_progress_confirm_s_ = 0.12f;
    float openpi_arm_contact_assist_torque_max_nm_ = 8.0f;
    float openpi_arm_contact_torque_safety_margin_nm_ = 3.0f;
    float openpi_max_start_joint_error_hard_rad_ = 0.60f;
    float openpi_max_action_step_rad_ = 0.35f;
    VecXf openpi_switch_from_q_;
    VecXf openpi_previous_command_q_;
    VecXf openpi_previous_command_v_;
    bool openpi_previous_command_valid_ = false;
    VecXf openpi_q_reference_;
    VecXf openpi_dq_reference_;
    VecXf openpi_contact_goal_q_;
    bool openpi_q_reference_valid_ = false;
    std::array<float, 6> openpi_torque_residual_abs_{};
    std::array<float, 6> openpi_torque_baseline_abs_{};
    bool openpi_torque_baseline_valid_ = false;
    std::array<bool, 6> openpi_contact_candidate_joints_{};
    float openpi_contact_candidate_elapsed_s_ = 0.0f;
    float openpi_tracking_fault_elapsed_s_ = 0.0f;
    float openpi_arm_phase_elapsed_s_ = 0.0f;
    float openpi_contact_attempt_elapsed_s_ = 0.0f;
    float openpi_contact_progress_confirm_elapsed_s_ = 0.0f;
    float openpi_contact_force_magnitude_n_ = 0.0f;
    float openpi_contact_progress_m_value_ = 0.0f;
    float openpi_contact_progress_velocity_m_s_value_ = 0.0f;
    Eigen::Vector3f openpi_contact_entry_tcp_ = Eigen::Vector3f::Zero();
    Eigen::Vector3f openpi_contact_force_direction_ = Eigen::Vector3f::Zero();
    Eigen::Matrix<float, 6, 1> openpi_contact_assist_torque_ = Eigen::Matrix<float, 6, 1>::Zero();
    std::array<float, 6> openpi_arm_gain_scale_{{1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f}};
    bool openpi_arm_gain_scale_active_ = false;
    bool openpi_arm_abort_requested_ = false;
    std::string openpi_arm_abort_reason_;
    float openpi_switch_from_gripper_ = 0.0f;
    float openpi_last_policy_gripper_ = 0.0f;
    std::array<float, 3> openpi_switch_from_nav_{{0.0f, 0.0f, 0.0f}};
    std::vector<double> openpi_roundtrip_history_ms_;
    double openpi_chunk_step_interval_ms_ = 66.667;
    std::chrono::steady_clock::time_point openpi_last_chunk_step_time_;
    bool openpi_chunk_align_to_current_ = true;
    bool openpi_smoothed_policy_q_valid_ = false;
    VecXf openpi_smoothed_policy_q_;
    double openpi_action_max_age_ms_ = 500.0;
    double openpi_burst_step_timeout_ms_ = 3000.0;
    bool openpi_p2b_operator_confirmed_ = false;
    bool openpi_continuous_mode_ = false;
    std::string openpi_camera_mode_ = "dual";
    std::string openpi_camera_source_ = "ros2";
    bool openpi_base_execute_enabled_ = false;
    bool openpi_base_command_active_ = false;
    float openpi_base_vx_limit_ = 1.0f;
    float openpi_base_vy_limit_ = 1.0f;
    float openpi_base_yaw_rate_limit_ = 1.0f;
    std::array<float, 3> openpi_base_acceleration_limits_{{1.0f, 1.0f, 2.0f}};
    std::array<float, 3> openpi_last_nav_action_{{0.0f, 0.0f, 0.0f}};
    std::chrono::steady_clock::time_point openpi_burst_last_progress_time_;
    struct TimedOpenPiAction {
        uint64_t request_id{0};
        int64_t obs_control_tick{0};
        int action_index{-1};
        std::array<float, 7> arm_gripper{};
        std::array<float, 3> base{};
        std::array<float, 32> model{};
    };
    std::map<int64_t, TimedOpenPiAction> openpi_timed_actions_;
    std::map<int64_t, OpenPiTemporalHistorySample> openpi_temporal_state_history_;
    struct Task3History2StateSample {
        double monotonic_ms{0.0};
        std::array<float, 7> arm_gripper{};
    };
    std::deque<Task3History2StateSample> openpi_task3_history2_state_history_;
    std::chrono::steady_clock::time_point openpi_task3_history2_next_sample_time_{};
    int64_t openpi_policy_tick_ = 0;
    bool openpi_request_inflight_ = false;
    std::chrono::steady_clock::time_point openpi_request_start_time_;
    double openpi_inflight_timeout_ms_ = 1000.0;
    bool openpi_startup_blend_active_ = false;
    int64_t openpi_startup_blend_tick_ = 0;
    int openpi_request_lead_steps_ = 8;
    int openpi_commit_steps_ = 3;
    int openpi_handoff_blend_steps_ = 2;
    int openpi_startup_blend_steps_ = 4;
    int openpi_fallback_tail_steps_ = 16;
    // Zero preserves the legacy behavior.  A positive value restricts timed
    // merging to the model rows actually optimized for execution.
    int openpi_max_source_action_rows_ = 0;
    int openpi_rtc_prefix_steps_ = 5;
    int openpi_max_session_chunks_ = 30;
    double openpi_max_session_seconds_ = 30.0;
    std::chrono::steady_clock::time_point openpi_session_start_time_;
    std::shared_ptr<ArmControl> arm_ptr_;
    bool is_task_started = false;           // 任务启动标志位
    // dual_arm_pose task_start_pose_;      // 固定的任务起点位姿
    VecXf task_start_joint_;                // 固定的任务起点关节角  
    SCurvePlanner planner;
    pinocchio::SE3Tpl<float> task_start_T_;

    std::shared_ptr<Teleoperation> teleop_ptr_;
    std::shared_ptr<ArmDogCollectState> collector_ptr_;
    bool is_initialized_;
    float last_run_time_;
    float gripper_cmd_pos_;
    float gripper_cmd_vel_;
    float gripper_cmd_tff_;
    float gripper_hold_tff_;
    bool gripper_open_request_active_;
    bool gripper_contact_hold_;
    float gripper_hold_pos_;
    float gripper_hold_contact_pos_;
    float gripper_hold_effort_target_;
    float gripper_contact_candidate_time_;
    float gripper_close_progress_pos_;
    float gripper_open_stall_candidate_time_;
    float gripper_open_progress_pos_;
    float gripper_tau_filtered_;
    float gripper_cmd_kp_;
    float gripper_cmd_kd_;
    bool gripper_open_stall_;
    float gripper_open_stall_pos_;
    bool feedback_inside_limits_;
    bool gripper_feedback_valid_;
    bool init_motion_blocked_ = false;

    bool openpi_require_leg_state_ = false;
    bool openpi_contact_phase_ = false;
    std::array<bool, 6> openpi_velocity_limited_{};
    std::array<bool, 6> openpi_acceleration_limited_{};
    std::array<bool, 6> openpi_tracking_limited_{};
    std::array<bool, 6> openpi_torque_budget_limited_{};
    std::array<float, 6> openpi_effective_tracking_limits_{};
    std::array<float, 6> openpi_predicted_torque_{};
    std::ofstream openpi_control_trace_;
    int64_t openpi_last_trace_tick_ = -1;
    // Lightweight scheduler/status diagnostics.  This deliberately contains
    // scalar state only: no camera buffers and no action-chunk arrays.
    std::ofstream openpi_status_trace_;
    int openpi_status_rows_since_flush_ = 0;
    double long_task_last_detector_probability_ = std::numeric_limits<double>::quiet_NaN();
    double long_task_last_detector_threshold_ = std::numeric_limits<double>::quiet_NaN();

    bool homing_;                    // 左手 X 键触发归原位
    bool prev_axis_click_;           // 用于边沿检测（left_primarybtn_）
    std::chrono::steady_clock::time_point homing_enter_time_;
    VecXf homing_start_pos_;        // 触发归位时记录的关节起点

public:
    TestState(const RobotName& robot_name, const std::string& state_name, std::shared_ptr<ControllerData> data_ptr)
    : StateBase(robot_name, state_name, data_ptr) {
        plan_traj_ = MatXf::Zero(7, 3);
        joint_pos_goal_ = VecXf::Zero(7);
        arm_ptr_ = std::make_shared<ArmControl>();
        teleop_ptr_ = std::make_shared<Teleoperation>();
        collector_ptr_ = std::make_shared<ArmDogCollectState>();
        total_duration_ = 0.;
        task_time_ = 0.;

        init_duration_ = 4.0;
        time_list_ = VecXf::Zero(1);
        time_list_(0) = 18.;
        // time_list_(1) = 18.;

        for(int i=0;i<time_list_.size();++i){
        total_duration_ += time_list_(i); 
        }
  
        kp_ = VecXf::Zero(7);
        kd_ = VecXf::Zero(7);
        kp_ = cp_ptr_->arm_kp;
        kd_ = cp_ptr_->arm_kd;
    
        joint_cmd_ = MatXf::Zero(7, 5);
        joint_cmd_.col(0) = kp_;
        joint_cmd_.col(2) = kd_;

        is_initialized_ = false;
        last_run_time_ = 0.f;
        gripper_cmd_pos_ = 0.f;
        gripper_cmd_vel_ = 0.f;
        gripper_cmd_tff_ = 0.f;
        gripper_hold_tff_ = 0.f;
        gripper_open_request_active_ = false;
        gripper_contact_hold_ = false;
        gripper_hold_pos_ = 0.f;
        gripper_hold_contact_pos_ = 0.f;
        gripper_hold_effort_target_ = 0.f;
        gripper_contact_candidate_time_ = 0.f;
        gripper_close_progress_pos_ = 0.f;
        gripper_open_stall_candidate_time_ = 0.f;
        gripper_open_progress_pos_ = 0.f;
        gripper_tau_filtered_ = 0.f;
        gripper_cmd_kp_ = 0.f;
        gripper_cmd_kd_ = 0.f;
        gripper_open_stall_ = false;
        gripper_open_stall_pos_ = 0.f;
        feedback_inside_limits_ = true;
        gripper_feedback_valid_ = true;
        init_motion_blocked_ = false;
        homing_ = false;
        prev_axis_click_ = false;
        homing_start_pos_ = VecXf::Zero(7);
        long_task_detector_enabled_ = GetEnvBool("OPENPI_LONG_TASK_LOOP_ENABLED", false);
        long_task_timed_loop_enabled_ = GetEnvBool("OPENPI_LONG_TASK_TIMED_LOOP_ENABLED", false);
        long_task_loop_enabled_ = long_task_detector_enabled_ || long_task_timed_loop_enabled_;
        long_task_timeout_s_ = std::max(0.1, GetEnvDouble("OPENPI_LONG_TASK_TIMEOUT_SECONDS", 120.0));

        atomic_action_kind_sub_ = std::make_unique<ChannelStdMsgInt32>(
            std::bind(&TestState::HandleAtomicActionKind, this, std::placeholders::_1),
            "/atomic_action_kind", 0);
        atomic_executor_state_pub_ = std::make_unique<ChannelStdMsgInt32>(
            "/atomic_action_executor_state", 0);

        std::cout << "[ATOMIC] subscribed action=/atomic_action_kind\n";
  }
    ~TestState() {
        if (long_task_detector_bridge_) long_task_detector_bridge_->Stop();
        if (openpi_status_trace_) {
        openpi_status_trace_.flush();
        openpi_status_trace_.close();
        }
    }
    void OnEnter() {
        static std::atomic<bool> pxrea_initialized{false};
        GetProprioceptiveData();
        RecordProprioceptiveData();
        if (!pxrea_initialized.exchange(true)) {
            const int pxrea_ret = PXREAInit(NULL, &OnPXREAClientCallback, PXREAFullMask);
            std::cout << "PXREAInit returned: " << pxrea_ret << std::endl;
        }
        is_task_started = false;
        is_initialized_ = false;
        atomic_task_accept_enabled_.store(false);
        atomic_skill_state_ = AtomicSkillState::kInitializing;
        atomic_task_active_ = false;
        active_atomic_action_code_ = 0;
        long_task_detector_enabled_ = GetEnvBool("OPENPI_LONG_TASK_LOOP_ENABLED", false);
        long_task_timed_loop_enabled_ = GetEnvBool("OPENPI_LONG_TASK_TIMED_LOOP_ENABLED", false);
        long_task_loop_enabled_ = long_task_detector_enabled_ || long_task_timed_loop_enabled_;
        long_task_timeout_s_ = std::max(0.1, GetEnvDouble("OPENPI_LONG_TASK_TIMEOUT_SECONDS", 120.0));
        long_task_active_stage_index_ = 0;
        long_task_active_stage_generation_ = 0;
        long_task_last_detector_request_id_ = 0;
        long_task_last_detector_probability_ = std::numeric_limits<double>::quiet_NaN();
        long_task_last_detector_threshold_ = std::numeric_limits<double>::quiet_NaN();
        long_task_stage_started_ms_ = 0.0;
        long_task_result_bits_ = "0000";
        long_task_result_pending_ = false;
        long_task_terminal_success_ = false;
        long_task_manual_recovery_ = false;
        long_task_post_auto_home_reset_available_ = false;
        if (long_task_detector_enabled_) {
            atomic_task_result_pub_ = std::make_unique<ChannelString>("/atomic_task_result", 0);
            atomic_task_result_int_pub_.reset();
        } else if (long_task_timed_loop_enabled_) {
            atomic_task_result_pub_.reset();
            atomic_task_result_int_pub_ = std::make_unique<ChannelStdMsgInt32>("/atomic_task_result", 0);
        } else {
            atomic_task_result_pub_.reset();
            atomic_task_result_int_pub_.reset();
        }
        atomic_service_request_ms_ = 0.0;
        atomic_last_executor_state_ = std::numeric_limits<int32_t>::min();
        atomic_service_ready_timeout_ms_ = std::max(1000.0, GetEnvDouble("ATOMIC_SERVICE_READY_TIMEOUT_MS", 240000.0));
        {
            std::lock_guard<std::mutex> lock(atomic_action_mutex_);
            atomic_action_inbox_ = AtomicActionInbox{};
        }
        PublishAtomicExecutorState(AtomicExecutorState::kNotReady);
        last_run_time_ = run_time_;
        homing_ = false;
        prev_axis_click_ = false;
        init_motion_blocked_ = false;
        collector_ptr_->Init();
        feedback_inside_limits_ = joint_pos_.size() >= 7 && joint_vel_.size() >= 7 &&
                                joint_tau_.size() >= 7 && std::isfinite(run_time_) &&
                                joint_pos_.head(7).allFinite() &&
                                joint_vel_.head(7).allFinite() &&
                                joint_tau_.head(7).allFinite();
        constexpr float kLimitMargin = 0.20f;
        for (int i = 0; feedback_inside_limits_ && i < std::min<int>(6, cp_ptr_->arm_joint_lower_.size()); ++i) {
            if (joint_pos_(i) < cp_ptr_->arm_joint_lower_(i) - kLimitMargin ||
                joint_pos_(i) > cp_ptr_->arm_joint_upper_(i) + kLimitMargin) {
                feedback_inside_limits_ = false;
            }
        }

        gripper_feedback_valid_ = joint_pos_.size() > 6 && std::isfinite(joint_pos_(6)) &&
                                joint_pos_(6) >= GripperLowerLimit() - kLimitMargin &&
                                joint_pos_(6) <= GripperUpperLimit() + kLimitMargin;
        ResetGripperStateFromFeedback();
        const bool gripper_mapping_valid = std::fabs(NormalizePolicyGripper(GripperOpenPosition()) - 1.0f) < 1.0e-5f &&
                                        std::fabs(NormalizePolicyGripper(GripperClosedPosition())) < 1.0e-5f &&
                                        std::fabs(DenormalizePolicyGripper(1.0f) - GripperOpenPosition()) < 1.0e-5f &&
                                        std::fabs(DenormalizePolicyGripper(0.0f) - GripperClosedPosition()) < 1.0e-5f;
        if (!gripper_mapping_valid) {
            init_motion_blocked_ = true;
            std::cout << "[K7 SAFETY] gripper protocol self-check failed; expected "
                        "model 1=open and 0=closed.\n";
        }
        if (!feedback_inside_limits_) {
            init_motion_blocked_ = true;
            if (uc_ptr_ && uc_ptr_->GetUserCommand()) {
                uc_ptr_->GetUserCommand()->safe_control_mode = 3;
            }
            std::cout << "[K7 SAFETY] invalid or out-of-limit feedback before init motion.\n"
                        << "  q=" << joint_pos_.transpose() << "\n"
                        << "  lower=" << cp_ptr_->arm_joint_lower_.transpose() << "\n"
                        << "  upper=" << cp_ptr_->arm_joint_upper_.transpose() << "\n"
                        << "  Init motion is BLOCKED; switching to joint damping.\n";
        }
        if (!gripper_feedback_valid_) {
            const float q7_for_log = joint_pos_.size() > 6
                                        ? joint_pos_(6)
                                        : std::numeric_limits<float>::quiet_NaN();
            std::cout << "[K7 SAFETY] gripper feedback q7=" << q7_for_log
                        << " is outside teleop range [" << GripperLowerLimit() << ", "
                        << GripperUpperLimit()
                        << "], holding q7 instead of commanding a clamp target.\n";
        }
        openpi_burst_state_ = OpenPiBurstState::kIdle;
        last_policy_replay_toggle_seq_ = uc_ptr_->GetUserCommand()->policy_replay_toggle_seq;
        last_policy_capture_seq_ = uc_ptr_->GetUserCommand()->policy_capture_seq;
        openpi_obs_decim_counter_ = 0;
        openpi_burst_steps_target_ = GetEnvInt("OPENPI_P2B_BURST_STEPS", 5);
        openpi_continuous_mode_ = GetEnvBool("OPENPI_P2B_CONTINUOUS", false) || openpi_burst_steps_target_ <= 0;
        manual_openpi_action_code_ = GetEnvInt("OPENPI_MANUAL_ACTION_CODE", 62);
        if (!IsSupportedAtomicActionCode(manual_openpi_action_code_) || manual_openpi_action_code_ == 100) {
            std::cout << "[ATOMIC] invalid OPENPI_MANUAL_ACTION_CODE=" << manual_openpi_action_code_ << ", fallback=62\n";
            manual_openpi_action_code_ = 62;
        }
        openpi_dataset_matched_gripper_ = GetEnvBool("OPENPI_DATASET_MATCHED_GRIPPER", false);
        openpi_temporal_completion_history_ = GetEnvBool("OPENPI_TEMPORAL_COMPLETION_HISTORY", false);
        openpi_task3_history2_state_ = GetEnvBool("OPENPI_TASK3_HISTORY2_STATE", false);
        openpi_camera_mode_ = GetEnvString("OPENPI_CAMERA_MODE", "triple");
        std::transform(openpi_camera_mode_.begin(), openpi_camera_mode_.end(), openpi_camera_mode_.begin(),
                    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (openpi_camera_mode_ != "dual" && openpi_camera_mode_ != "triple") {
            openpi_camera_mode_ = "dual";
        }
        openpi_camera_source_ = GetEnvString("OPENPI_CAMERA_SOURCE", "ros2");
        std::transform(openpi_camera_source_.begin(), openpi_camera_source_.end(),
                    openpi_camera_source_.begin(),
                    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (openpi_camera_source_ != "ros2" && openpi_camera_source_ != "sdk") {
            openpi_camera_source_ = "ros2";
        }
        openpi_base_execute_enabled_ = GetEnvBool("OPENPI_BASE_EXECUTE", false);
        openpi_base_command_active_ = false;
        openpi_base_vx_limit_ = static_cast<float>(std::max(0.0, GetEnvDouble("OPENPI_BASE_VX_LIMIT", 1.0)));
        openpi_base_vy_limit_ = static_cast<float>(std::max(0.0, GetEnvDouble("OPENPI_BASE_VY_LIMIT", 1.0)));
        openpi_base_yaw_rate_limit_ = static_cast<float>(std::max(0.0, GetEnvDouble("OPENPI_BASE_YAW_RATE_LIMIT", 1.0)));
        openpi_base_acceleration_limits_[0] = static_cast<float>(std::max(0.01, GetEnvDouble("OPENPI_BASE_VX_ACCEL_LIMIT", 1.0)));
        openpi_base_acceleration_limits_[1] = static_cast<float>(std::max(0.01, GetEnvDouble("OPENPI_BASE_VY_ACCEL_LIMIT", 1.0)));
        openpi_base_acceleration_limits_[2] = static_cast<float>(std::max(0.01, GetEnvDouble("OPENPI_BASE_YAW_ACCEL_LIMIT", 2.0)));
        openpi_last_nav_action_.fill(0.0f);
        if (!openpi_continuous_mode_) {
            openpi_burst_steps_target_ = std::max(1, openpi_burst_steps_target_);
        }
        openpi_burst_steps_done_ = 0;
        openpi_session_id_ = 0;
        openpi_last_consumed_request_id_ = 0;
        openpi_active_request_id_ = 0;
        openpi_chunk_request_id_ = 0;
        openpi_action_chunk_.clear();
        openpi_base_action_chunk_.clear();
        openpi_action_chunk_index_ = 0;
        openpi_active_start_index_ = 0;
        openpi_active_steps_executed_ = 0;
        openpi_pending_action_ = OpenPiBridgeAction{};
        openpi_pending_action_valid_ = false;
        openpi_request_needed_ = false;
        openpi_exec_min_steps_ = std::max(1, GetEnvInt("OPENPI_EXEC_MIN_STEPS", 10));
        openpi_exec_target_steps_ = std::max(openpi_exec_min_steps_, GetEnvInt("OPENPI_EXEC_TARGET_STEPS", 12));
        openpi_exec_max_steps_ = std::max(openpi_exec_target_steps_, GetEnvInt("OPENPI_EXEC_MAX_STEPS", 15));
        openpi_switch_blend_steps_ = std::max(1, GetEnvInt("OPENPI_SWITCH_BLEND_STEPS", 6));
        openpi_latency_guard_ms_ = std::max(0.0, GetEnvDouble("OPENPI_LATENCY_GUARD_MS", 150.0));
        openpi_alignment_search_back_ = std::max(0, GetEnvInt("OPENPI_ALIGNMENT_SEARCH_BACK", 2));
        openpi_alignment_search_forward_ = std::max(0, GetEnvInt("OPENPI_ALIGNMENT_SEARCH_FORWARD", 4));
        openpi_alignment_velocity_weight_ = static_cast<float>(std::max(0.0, GetEnvDouble("OPENPI_ALIGNMENT_VELOCITY_WEIGHT", 0.02)));
        openpi_alignment_acceleration_weight_ = static_cast<float>(std::max(0.0, GetEnvDouble("OPENPI_ALIGNMENT_ACCELERATION_WEIGHT", 0.001)));
        openpi_max_start_joint_error_rad_ = static_cast<float>(std::max(0.01, GetEnvDouble("OPENPI_MAX_START_JOINT_ERROR_RAD", 0.35)));
        openpi_coordinated_arm_motion_ = GetEnvBool("OPENPI_COORDINATED_ARM_MOTION", false);
        openpi_arm_velocity_limit_rad_s_ = static_cast<float>(std::max(0.01, GetEnvDouble("OPENPI_ARM_VELOCITY_LIMIT_RAD_S", 0.35)));
        openpi_arm_acceleration_limit_rad_s2_ = static_cast<float>(std::max(0.01, GetEnvDouble("OPENPI_ARM_ACCELERATION_LIMIT_RAD_S2", 1.5)));
        openpi_arm_tracking_error_limit_rad_ = static_cast<float>(std::max(0.005, GetEnvDouble("OPENPI_ARM_TRACKING_ERROR_LIMIT_RAD", 0.03)));
        openpi_arm_contact_velocity_limit_rad_s_ = static_cast<float>(std::max(0.01, GetEnvDouble("OPENPI_ARM_CONTACT_VELOCITY_LIMIT_RAD_S", 0.20)));
        openpi_arm_contact_acceleration_limit_rad_s2_ = static_cast<float>(std::max(0.01, GetEnvDouble("OPENPI_ARM_CONTACT_ACCELERATION_LIMIT_RAD_S2", 1.0)));
        openpi_arm_contact_tracking_error_limit_rad_ = static_cast<float>(std::clamp(GetEnvDouble("OPENPI_ARM_CONTACT_TRACKING_ERROR_LIMIT_RAD", 0.04),
                                                     static_cast<double>(openpi_arm_tracking_error_limit_rad_), 0.05));
        openpi_arm_contact_torque_budget_ratio_ = static_cast<float>(std::clamp(GetEnvDouble("OPENPI_ARM_CONTACT_TORQUE_BUDGET_RATIO", 0.50), 0.10, 0.90));
        openpi_arm_contact_policy_error_rad_ = static_cast<float>(std::max(0.005, GetEnvDouble("OPENPI_ARM_CONTACT_POLICY_ERROR_RAD", 0.04)));
        openpi_arm_contact_command_error_rad_ = static_cast<float>(std::max(0.005, GetEnvDouble("OPENPI_ARM_CONTACT_COMMAND_ERROR_RAD", 0.036)));
        openpi_arm_contact_velocity_threshold_rad_s_ = static_cast<float>(std::max(0.001, GetEnvDouble("OPENPI_ARM_CONTACT_VELOCITY_THRESHOLD_RAD_S", 0.02)));
        openpi_arm_contact_torque_rise_nm_ = static_cast<float>(std::max(0.1, GetEnvDouble("OPENPI_ARM_CONTACT_TORQUE_RISE_NM", 4.0)));
        openpi_arm_contact_candidate_s_ = static_cast<float>(std::clamp(GetEnvDouble("OPENPI_ARM_CONTACT_CANDIDATE_MS", 180.0) / 1000.0, 0.15, 0.20));
        openpi_arm_tracking_fault_s_ = static_cast<float>(std::max(0.10, GetEnvDouble("OPENPI_ARM_TRACKING_FAULT_MS", 300.0) / 1000.0));
        openpi_arm_contact_force_max_n_ = static_cast<float>(std::max(0.0, GetEnvDouble("OPENPI_ARM_CONTACT_FORCE_MAX_N", 25.0)));
        openpi_arm_contact_force_ramp_s_ = static_cast<float>(std::max(0.10, GetEnvDouble("OPENPI_ARM_CONTACT_FORCE_RAMP_MS", 500.0) / 1000.0));
        openpi_arm_contact_force_ramp_down_s_ = static_cast<float>(std::max(0.05, GetEnvDouble("OPENPI_ARM_CONTACT_FORCE_RAMP_DOWN_MS", 200.0) / 1000.0));
        openpi_arm_contact_push_timeout_s_ = static_cast<float>(std::clamp(GetEnvDouble("OPENPI_ARM_CONTACT_PUSH_TIMEOUT_MS", 750.0) / 1000.0, 0.50, 1.0));
        openpi_arm_contact_attempt_timeout_s_ = static_cast<float>(std::clamp(GetEnvDouble("OPENPI_ARM_CONTACT_ATTEMPT_TIMEOUT_MS", 1000.0) / 1000.0,
                                             static_cast<double>(openpi_arm_contact_push_timeout_s_), 1.0));
        openpi_arm_contact_verify_s_ = static_cast<float>(std::max(0.05, GetEnvDouble("OPENPI_ARM_CONTACT_VERIFY_MS", 200.0) / 1000.0));
        openpi_arm_contact_progress_m_ = static_cast<float>(std::max(0.0005, GetEnvDouble("OPENPI_ARM_CONTACT_PROGRESS_M", 0.002)));
        openpi_arm_contact_progress_velocity_m_s_ = static_cast<float>(std::max(0.001, GetEnvDouble("OPENPI_ARM_CONTACT_PROGRESS_VELOCITY_M_S", 0.005)));
        openpi_arm_contact_progress_confirm_s_ = static_cast<float>(std::max(0.05, GetEnvDouble("OPENPI_ARM_CONTACT_PROGRESS_CONFIRM_MS", 120.0) / 1000.0));
        openpi_arm_contact_assist_torque_max_nm_ = static_cast<float>(std::clamp(GetEnvDouble("OPENPI_ARM_CONTACT_ASSIST_TORQUE_MAX_NM", 8.0), 0.0, 8.0));
        openpi_arm_contact_torque_safety_margin_nm_ = static_cast<float>(std::max(0.0, GetEnvDouble("OPENPI_ARM_CONTACT_TORQUE_SAFETY_MARGIN_NM", 3.0)));
        openpi_max_start_joint_error_hard_rad_ = static_cast<float>(std::max(static_cast<double>(openpi_max_start_joint_error_rad_),
                                             GetEnvDouble("OPENPI_MAX_START_JOINT_ERROR_HARD_RAD", 0.60)));
        openpi_max_action_step_rad_ = static_cast<float>(std::max(0.05, GetEnvDouble("OPENPI_MAX_ACTION_STEP_RAD", 0.35)));
        openpi_require_leg_state_ = GetEnvBool("OPENPI_REQUIRE_LEG_STATE", false);
        openpi_switch_from_q_ = VecXf::Zero(6);
        openpi_previous_command_q_ = VecXf::Zero(6);
        openpi_previous_command_v_ = VecXf::Zero(6);
        openpi_previous_command_valid_ = false;
        openpi_q_reference_ = VecXf::Zero(6);
        openpi_dq_reference_ = VecXf::Zero(6);
        openpi_contact_goal_q_ = VecXf::Zero(6);
        openpi_q_reference_valid_ = false;
        openpi_arm_phase_ = OpenPiArmPhase::kFreeSpace;
        openpi_contact_phase_ = false;
        openpi_torque_baseline_valid_ = false;
        openpi_torque_residual_abs_.fill(0.0f);
        openpi_torque_baseline_abs_.fill(0.0f);
        openpi_contact_candidate_joints_.fill(false);
        openpi_contact_assist_torque_.setZero();
        openpi_arm_gain_scale_.fill(1.0f);
        openpi_arm_gain_scale_active_ = false;
        openpi_arm_abort_requested_ = false;
        openpi_arm_abort_reason_.clear();
        openpi_roundtrip_history_ms_.clear();
        const double chunk_step_hz = std::max(1.0, GetEnvDouble("OPENPI_CHUNK_STEP_HZ", 30.0));
        openpi_chunk_step_interval_ms_ = 1000.0 / chunk_step_hz;
        openpi_last_chunk_step_time_ = std::chrono::steady_clock::now();
        openpi_chunk_align_to_current_ = GetEnvBool("OPENPI_CHUNK_ALIGN_TO_CURRENT", true);
        openpi_smoothed_policy_q_valid_ = false;
        openpi_smoothed_policy_q_ = VecXf::Zero(6);
        openpi_action_max_age_ms_ = std::max(50.0, GetEnvDouble("OPENPI_ACTION_MAX_AGE_MS", 500.0));
        openpi_burst_step_timeout_ms_ = std::max(500.0, GetEnvDouble("OPENPI_P2B_STEP_TIMEOUT_MS", 3000.0));
        openpi_inflight_timeout_ms_ = std::max(200.0, GetEnvDouble("OPENPI_REQUEST_TIMEOUT_MS", 1000.0));
        openpi_p2b_operator_confirmed_ = GetEnvBool("OPENPI_P2B_OPERATOR_CONFIRMED", false);
        openpi_request_lead_steps_ = std::max(1, GetEnvInt("OPENPI_REQUEST_LEAD_STEPS", 8));
        openpi_commit_steps_ = std::max(0, GetEnvInt("OPENPI_COMMIT_STEPS", 3));
        openpi_handoff_blend_steps_ = std::max(0, GetEnvInt("OPENPI_HANDOFF_BLEND_STEPS", 2));
        openpi_startup_blend_steps_ = std::max(1, GetEnvInt("OPENPI_STARTUP_BLEND_STEPS", 4));
        openpi_fallback_tail_steps_ = std::max(openpi_request_lead_steps_, GetEnvInt("OPENPI_FALLBACK_TAIL_STEPS", 16));
        openpi_max_source_action_rows_ = std::max(0, GetEnvInt("OPENPI_MAX_SOURCE_ACTION_ROWS", 0));
        openpi_rtc_prefix_steps_ = std::max(0, GetEnvInt("OPENPI_RTC_PREFIX_STEPS", 5));
        openpi_max_session_chunks_ = std::max(1, GetEnvInt("OPENPI_MAX_SESSION_CHUNKS", 30));
        openpi_max_session_seconds_ = std::max(1.0, GetEnvDouble("OPENPI_MAX_SESSION_SECONDS", 30.0));
        ResetOpenPiTimedPlan();
        OpenOpenPiControlTrace();
        OpenOpenPiStatusTrace();
        openpi_bridge_ = std::make_shared<OpenPiPolicyBridge>();
        openpi_bridge_->Start();
        if (long_task_detector_enabled_) {
            long_task_detector_bridge_ = std::make_shared<LongTaskDetectorBridge>();
            long_task_detector_bridge_->Start();
            std::cout << "[LONG TASK] enabled: topic code=100, detector=8010, "
                        "result=/atomic_task_result(std_msgs/msg/String)\n";
        } else {
            long_task_detector_bridge_.reset();
            if (long_task_timed_loop_enabled_) {
                std::cout << "[LONG TASK] timed mode enabled: topic code=100, detector=OFF, "
                            "timeout="
                        << long_task_timeout_s_
                        << "s, result=1 (StdMsgInt32) after automatic J2J recovery\n";
            }
        }
        std::cout << kOpenPiTag << " P2-B burst config steps="
                << (openpi_continuous_mode_ ? "continuous" : std::to_string(openpi_burst_steps_target_))
                << " manual_action_code=" << manual_openpi_action_code_
                << " action_max_age_ms=" << openpi_action_max_age_ms_
                << " step_timeout_ms=" << openpi_burst_step_timeout_ms_
                << " chunk_step_hz=" << chunk_step_hz
                << " exec_window=" << openpi_exec_min_steps_ << "-"
                << openpi_exec_target_steps_ << "-" << openpi_exec_max_steps_
                << " switch_blend_steps=" << openpi_switch_blend_steps_
                << " timed_queue(lead,commit,handoff,startup,tail,rtc)="
                << openpi_request_lead_steps_ << "," << openpi_commit_steps_ << ","
                << openpi_handoff_blend_steps_ << "," << openpi_startup_blend_steps_ << ","
                << openpi_fallback_tail_steps_ << "," << openpi_rtc_prefix_steps_
                << " source_rows="
                << (openpi_max_source_action_rows_ > 0
                        ? std::to_string(openpi_max_source_action_rows_)
                        : std::string("all"))
                << " session_limit=" << openpi_max_session_chunks_ << "chunks/"
                << openpi_max_session_seconds_ << "s"
                << " latency_guard_ms=" << openpi_latency_guard_ms_
                << " align_window=-" << openpi_alignment_search_back_
                << "/+" << openpi_alignment_search_forward_
                << " align_weights(v,a)=" << openpi_alignment_velocity_weight_
                << "," << openpi_alignment_acceleration_weight_
                << " max_start_error=" << openpi_max_start_joint_error_rad_
                << " arm_motion_limiter="
                << (openpi_coordinated_arm_motion_ ? "coordinated" : "independent")
                << " arm_limits(v,a,track)=" << openpi_arm_velocity_limit_rad_s_
                << "," << openpi_arm_acceleration_limit_rad_s2_
                << "," << openpi_arm_tracking_error_limit_rad_
                << " contact_limits(v,a,track,budget_ratio)="
                << openpi_arm_contact_velocity_limit_rad_s_ << ","
                << openpi_arm_contact_acceleration_limit_rad_s2_ << ","
                << openpi_arm_contact_tracking_error_limit_rad_ << ","
                << openpi_arm_contact_torque_budget_ratio_
                << " arm_contact_detect(policy,reference,dq,tau,hold_ms)="
                << openpi_arm_contact_policy_error_rad_ << ","
                << openpi_arm_contact_command_error_rad_ << ","
                << openpi_arm_contact_velocity_threshold_rad_s_ << ","
                << openpi_arm_contact_torque_rise_nm_ << ","
                << openpi_arm_contact_candidate_s_ * 1000.0f
                << " arm_contact_push(force_n,ramp_ms,timeout_ms,attempt_ms,tau_nm)="
                << openpi_arm_contact_force_max_n_ << ","
                << openpi_arm_contact_force_ramp_s_ * 1000.0f << ","
                << openpi_arm_contact_push_timeout_s_ * 1000.0f << ","
                << openpi_arm_contact_attempt_timeout_s_ * 1000.0f << ","
                << openpi_arm_contact_assist_torque_max_nm_
                << " gripper_control="
                << (openpi_dataset_matched_gripper_ ? "dataset_matched"
                                                    : "direct_model_target")
                << " require_leg_state=" << (openpi_require_leg_state_ ? "YES" : "NO")
                << " chunk_align=" << (openpi_chunk_align_to_current_ ? "YES" : "NO")
                << " operator_confirmed=" << (openpi_p2b_operator_confirmed_ ? "YES" : "NO")
                << " base_execute=" << (openpi_base_execute_enabled_ ? "YES" : "NO")
                << " base_limits=" << openpi_base_vx_limit_ << ","
                << openpi_base_vy_limit_ << "," << openpi_base_yaw_rate_limit_
                << " continuous=" << (openpi_continuous_mode_ ? "YES" : "NO")
                << " camera_mode=" << openpi_camera_mode_
                << " camera_source=" << openpi_camera_source_
                << " gripper_policy=1_open_0_closed"
                << " gripper_bridge_adapter=invert_1_minus_x"
                << std::endl;
        StateBase::msfb_.UpdateCurrentState(RobotMotionState::StandingUp);
    }
    void Run() {
        GetProprioceptiveData();
        const float raw_dt = run_time_ - last_run_time_;
        const float dt = std::clamp(raw_dt, 1.0e-3f, 0.02f);
        last_run_time_ = run_time_;

        const bool feedback_valid = joint_pos_.size() >= 7 && joint_vel_.size() >= 7 &&
                                    joint_tau_.size() >= 7 && std::isfinite(run_time_) &&
                                    joint_pos_.head(7).allFinite() &&
                                    joint_vel_.head(7).allFinite() &&
                                    joint_tau_.head(7).allFinite();
        if (!feedback_valid || init_motion_blocked_) {
            if (uc_ptr_ && uc_ptr_->GetUserCommand()) {
                uc_ptr_->GetUserCommand()->safe_control_mode = 3;
            }
            if (feedback_valid) {
                joint_cmd_.setZero();
                joint_cmd_.col(1) = joint_pos_;
                joint_cmd_.col(2) = cp_ptr_->arm_kd;
                ri_ptr_->SetJointCommand(joint_cmd_);
            }
            return;
        }

        if (is_initialized_ && raw_dt > 0.05f) {
            if (openpi_burst_state_ == OpenPiBurstState::kRunning) {
                FinishOpenPiBurst("control_cycle_stall");
            }
            std::cout << "[K7 SAFETY] control cycle stalled for " << raw_dt * 1000.0f
                        << " ms; holding current position.\n";
            joint_cmd_.setZero();
            joint_cmd_.col(0) = cp_ptr_->arm_kp;
            joint_cmd_.col(1) = joint_pos_;
            joint_cmd_.col(2) = cp_ptr_->arm_kd;
            ri_ptr_->SetJointCommand(joint_cmd_);
            return;
        }

        // Start the Home trajectory from the first valid control cycle.  OnEnter()
        // initializes PXREA/OpenPI and may take longer than init_duration_, so its
        // timestamp must not consume or skip the J2J Home motion.
        if (!is_task_started) {
            RecordProprioceptiveData();
            last_run_time_ = run_time_;
        }

        VecXf q_start = joint_pos_init_;
        VecXf q_goal  = Task_info_pick().col(0);
        if (!gripper_feedback_valid_) {
            q_goal(6) = joint_pos_init_(6);
        }
        VecXf current_arm_q = joint_pos_.segment(0, 6);
        VecXf current_arm_v = joint_vel_.segment(0, 6);

        arm_ptr_->Update(joint_pos_.segment(0,6), joint_vel_.segment(0,6));
        Eigen::Matrix<float,6,1> six_dof_tor = arm_ptr_->GetTorPlan();
        openpi_arm_gain_scale_.fill(1.0f);
        openpi_arm_gain_scale_active_ = false;
        auto FeedCollector = [&](const VecXf& action_q) {
            if (!collector_ptr_) return;
            collector_ptr_->Update(current_arm_q, current_arm_v, joint_tau_.segment(0, 6), action_q, gripper_cmd_pos_, joint_pos_(6));
        };

        if (!is_task_started) {
            std::cout << "==================== [DIRECT J2J INIT] ====================\n";
            std::cout << "[q_start] " << q_start.transpose() << "\n";
            std::cout << "[q_goal ] " << q_goal.transpose() << "\n";
            std::cout << "move_duration = " << init_duration_ << " s\n";
            std::cout << "=========================================================\n";
            is_task_started = true;
        }

        float t = run_time_ - state_enter_time_;
        if (t < init_duration_) {
            float t_in_task = std::clamp(t, 0.f, init_duration_);
            bool ok = Command_J2J(init_duration_, t_in_task, q_start, q_goal);
            if (!ok) {
                plan_traj_.setZero();
                plan_traj_.col(0) = joint_pos_;
                plan_traj_.col(1).setZero();
                plan_traj_.col(2).setZero();
            }
            joint_cmd_.col(0) = cp_ptr_->arm_kp;
            joint_cmd_.col(1) = plan_traj_.col(0);
            joint_cmd_.col(2) = cp_ptr_->arm_kd;
            joint_cmd_.col(3) = plan_traj_.col(1);

            joint_cmd_.col(4).setZero();
            // homing 期间限幅重力补偿，防止奇异位形导致硬件过流
            constexpr float kHomingTffMax = 30.0f;
            joint_cmd_.col(4).segment(0,6) = six_dof_tor.cwiseMax(-kHomingTffMax).cwiseMin(kHomingTffMax);
            joint_cmd_.col(4)(6) = gripper_cmd_tff_;
            joint_cmd_.col(1)(6) = gripper_cmd_pos_;
            joint_cmd_.col(3)(6) = gripper_cmd_vel_;
            joint_cmd_.col(0)(6) = 1.5f;
            joint_cmd_.col(2)(6) = 0.08f;

            ri_ptr_->SetJointCommand(joint_cmd_);
        } else {
            plan_traj_.col(0) = joint_pos_;
            plan_traj_.col(1).setZero();
            plan_traj_.col(2).setZero();

            if(!is_initialized_){
                is_initialized_ = true;
                teleop_ptr_->UpdateCurrent(current_arm_q);
                ResetGripperStateFromFeedback();
                ResetAtomicSkillScheduler(true);
                std::cout << "test state initialized. " << std::endl;
                return;
            }

            // A topic-triggered long task owns the policy, so its recovery must stay
            // inside TestState.  Letting keyboard D switch the global state machine to
            // ResetState bypasses the long-task J2J path and changes the arm gains in
            // the same cycle, which can produce a visible drop at an OOD pose.
            const bool long_task_recovery_context = long_task_loop_enabled_ && atomic_task_active_ && active_atomic_action_code_ == 100;
            const bool post_auto_home_reset_requested = long_task_loop_enabled_ && long_task_post_auto_home_reset_available_  && 
                                                    !homing_ && uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::Reset);
            // if (post_auto_home_reset_requested) {
            //   // Automatic success/timeout has already returned to Task_info_pick().
            //   // Consume D here and keep full arm support while moving to zero.
            //   uc_ptr_->GetUserCommand()->target_mode =
            //       uint8_t(RobotMotionState::StandingUp);
            //   long_task_post_auto_home_reset_available_ = false;
            //   long_task_manual_recovery_ = true;
            //   homing_ = true;
            //   homing_enter_time_ = std::chrono::steady_clock::now();
            //   homing_start_pos_ = joint_pos_;
            //   SendArmCommand(current_arm_q, VecXf::Zero(6), six_dof_tor);
            //   std::cout << "[LONG TASK] post-auto-home D accepted; holding before "
            //                "smooth zero-pose recovery\n";
            //   return;
            // }
            if (long_task_recovery_context && uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::Reset)) {
                // Consume D so GetNextStateName() keeps this controller active.
                // uc_ptr_->GetUserCommand()->target_mode =
                //     uint8_t(RobotMotionState::StandingUp);
                std::cout << "[LONG TASK] D recovery accepted; holding before legacy "
                            "zero-pose recovery, bits="
                        << long_task_result_bits_ << "\n aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaakengsiwole" << std::endl;

                // Match the legacy no-loop V->D destination. Keep recovery inside
                // TestState so the partial result is published only after motion ends.
                long_task_manual_recovery_ = true;

                if (openpi_burst_state_ == OpenPiBurstState::kRunning) {
                    FinishOpenPiBurst("manual_recovery_requested");
                } else {
                    // V may already have stopped the action and left the arm holding.
                    // Also cover D while the service is still being prepared.
                    if (openpi_bridge_) {
                        openpi_bridge_->PauseRequests("manual_recovery_requested");
                    }
                    if (long_task_detector_bridge_) {
                        long_task_detector_bridge_->EndSession(
                            "manual_recovery_requested");
                    }
                    atomic_task_accept_enabled_.store(false);
                    atomic_skill_state_ = AtomicSkillState::kAwaitingRecovery;
                    long_task_terminal_success_ = false;
                    long_task_result_pending_ = true;
                    if (!homing_) {
                        homing_ = true;
                        homing_enter_time_ = std::chrono::steady_clock::now();
                        homing_start_pos_ = joint_pos_;
                    }
                }

                // The first recovery cycle is an explicit full-gain position hold.
                // Homing starts on following cycles after its settling interval.
                SendArmCommand(current_arm_q, VecXf::Zero(6), six_dof_tor);
                std::cout << "[LONG TASK] D recovery accepted; holding before legacy "
                            "zero-pose recovery, bits="
                        << long_task_result_bits_ << "\n";
                return;
            }

        // ── 左手 X 键归原位（rising edge 检测）───────────────────────────────
        const bool axis_click = VrData::left_primarybtn_.load();
        if (axis_click && !prev_axis_click_ && !homing_) {
            if (openpi_burst_state_ == OpenPiBurstState::kRunning) {
                FinishOpenPiBurst("homing_requested");
            }
            homing_ = true;
            homing_enter_time_ = std::chrono::steady_clock::now();
            homing_start_pos_ = joint_pos_;
            std::cout << "[HOMING] started, q=" << joint_pos_.transpose() << "\n";
        }
        prev_axis_click_ = axis_click;

        if (homing_) {
            constexpr float kAutomaticHomeDuration = 3.0f;
            constexpr float kManualResetDuration = 2.5f;
            constexpr float kLongTaskHomeHoldDuration = 0.25f;
            const float ht = float(std::chrono::duration<double>(std::chrono::steady_clock::now() - homing_enter_time_).count());
            const float home_duration = long_task_manual_recovery_
                                            ? kManualResetDuration
                                            : kAutomaticHomeDuration;
            VecXf home_pos = Task_info_pick().col(0);
            if (long_task_manual_recovery_) home_pos.setZero();

            const float hold_duration =(long_task_result_pending_ || long_task_manual_recovery_)
                                        ? kLongTaskHomeHoldDuration
                                        : 0.0f;
            const float home_t = std::clamp(ht - hold_duration, 0.0f, home_duration);
            if (ht < hold_duration) {
                plan_traj_.setZero();
                plan_traj_.col(0) = homing_start_pos_;
            } else {
                Command_J2J(home_duration, home_t, homing_start_pos_, home_pos);
            }
            if (long_task_result_pending_ || long_task_manual_recovery_) {
                // Automatic code-100 termination returns to Task_info_pick().col(0).
                // Human V->D instead matches the legacy ResetState zero destination.
                if (openpi_dataset_matched_gripper_) {
                    UpdateDatasetMatchedGripperTarget(home_pos(6), dt);
                } else {
                    UpdateSafeGripperTarget(home_pos(6), dt);
                }
            }

            joint_cmd_.col(0) = cp_ptr_->arm_kp;
            joint_cmd_.col(1) = plan_traj_.col(0);
            joint_cmd_.col(2) = cp_ptr_->arm_kd;
            joint_cmd_.col(3) = plan_traj_.col(1);
            joint_cmd_.col(4).setZero();
            joint_cmd_.col(4).segment(0, 6) = six_dof_tor;
            joint_cmd_.col(1)(6) = gripper_cmd_pos_;
            joint_cmd_.col(3)(6) = 0.f;
            joint_cmd_.col(4)(6) = 0.f;
            joint_cmd_.col(0)(6) = 1.5f;
            joint_cmd_.col(2)(6) = 0.08f;
            ri_ptr_->SetJointCommand(joint_cmd_);
            VecXf homing_action_q = plan_traj_.col(0).segment(0, 6);
            FeedCollector(homing_action_q);

            if (ht >= hold_duration + home_duration + 1.0f) {
            homing_ = false;
            const bool completed_manual_recovery = long_task_manual_recovery_;
            long_task_manual_recovery_ = false;
            teleop_ptr_->UpdateCurrent(joint_pos_.segment(0, 6));
            ResetGripperStateFromFeedback();
            if (long_task_result_pending_) {
                const std::string final_bits = long_task_result_bits_;
                const bool final_success = long_task_terminal_success_ && ((long_task_timed_loop_enabled_ && final_bits == "1") ||
                                            (long_task_detector_enabled_ && final_bits == "1111"));
                long_task_result_pending_ = false;
                long_task_terminal_success_ = false;
                long_task_post_auto_home_reset_available_ = !completed_manual_recovery;
                PublishAtomicTaskResult(final_bits);
                PublishAtomicExecutorState(final_success ? AtomicExecutorState::kSuccess : AtomicExecutorState::kFailed);
                ResetAtomicSkillScheduler(false);
                std::cout << "[HOMING] long task recovery complete\n";
                return;
            }
            long_task_post_auto_home_reset_available_ = false;
            if (atomic_task_active_ || atomic_skill_state_ == AtomicSkillState::kAwaitingRecovery ||
                atomic_skill_state_ == AtomicSkillState::kFault) {
                ResetAtomicSkillScheduler(true);
            }
            std::cout << "[HOMING] done, resuming teleop\n";
            }
            return;
        }
        // ────────────────────────────────────────────────────────────────────

        if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::Reset)) {
            if (openpi_burst_state_ == OpenPiBurstState::kRunning) {
                FinishOpenPiBurst("robot_reset");
            }
            SendArmCommand(current_arm_q, VecXf::Zero(6), six_dof_tor);
            return;
        }

        ProcessAtomicSkillScheduler();
        MaybeStartOpenPiBurst();
        bool openpi_burst_running = openpi_burst_state_ == OpenPiBurstState::kRunning;
        MaybeCapturePolicyImages();
        if (openpi_burst_running && (openpi_continuous_mode_ || openpi_burst_steps_done_ < openpi_burst_steps_target_)) {
            UpdateTask3History2State();
            UpdateOpenPiObservation();
        }

        // ── 延迟诊断：异常触发 ─────────────────────────────────────────────
        // cycle_dt：控制周期实际间隔，正常~1ms，超过阈值说明主循环卡顿
        // vr_age：VR数据距上次更新的时间，超阈值说明WiFi/PXREA延迟
        static double _t_last_cycle = 0.0;
        const double _t_now = ri_ptr_->GetInterfaceTimeStamp();  // 秒
        const double _cycle_dt_ms = _t_last_cycle > 0.0 ? (_t_now - _t_last_cycle) * 1000.0 : 0.0;
        _t_last_cycle = _t_now;

        // 检测 VR 数据是否刷新（用 SetRightData 调用计数器，不依赖值变化）
        static uint64_t _last_vr_cnt = 0;
        static double _vr_last_update_t = 0.0;
        const uint64_t _cur_vr_cnt = VrData::right_update_cnt_.load(std::memory_order_relaxed);
        if (_cur_vr_cnt != _last_vr_cnt) { _vr_last_update_t = _t_now; _last_vr_cnt = _cur_vr_cnt; }
        const double _vr_age_ms = (_t_now - _vr_last_update_t) * 1000.0;

        VecXf command_q = current_arm_q;
        VecXf command_v = VecXf::Zero(6);
        VecXf record_action_q = current_arm_q;
        OpenPiBridgeAction policy_action;
        const bool has_policy_action = openpi_bridge_ && openpi_bridge_->GetFreshAction(openpi_action_max_age_ms_, policy_action);
        auto openpi_now = std::chrono::steady_clock::now();

        const bool p2b_execute_gate = openpi_bridge_ && openpi_bridge_->execute_enabled() && openpi_p2b_operator_confirmed_;
        const bool current_timed_action_available = openpi_timed_actions_.find(openpi_policy_tick_) != openpi_timed_actions_.end();

        // Advance the policy timeline only while an action can actually be executed.
        // If the queue is empty (for example while a slow inference request is in
        // flight), the robot holds position, so advancing by wall-clock time would
        // incorrectly skip unexecuted rows in the returning chunk. Freeze both the
        // tick and its time origin while starved; this keeps obs_control_tick aligned
        // with real policy progress and prevents a late response from starting at a
        // distant row.
        if (openpi_burst_running && p2b_execute_gate &&
            current_timed_action_available) {
            const double elapsed_ms = std::chrono::duration<double, std::milli>(
                openpi_now - openpi_last_chunk_step_time_).count();
            if (elapsed_ms >= openpi_chunk_step_interval_ms_) {
                const int64_t steps = static_cast<int64_t>(elapsed_ms / openpi_chunk_step_interval_ms_);
                openpi_policy_tick_ += steps;
                openpi_last_chunk_step_time_ += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                            std::chrono::duration<double, std::milli>(static_cast<double>(steps) * openpi_chunk_step_interval_ms_));
                RetireOpenPiTimedActions();
            }
        } else if (openpi_burst_running) {
            openpi_last_chunk_step_time_ = openpi_now;
        }

        if (openpi_burst_running && has_policy_action && policy_action.session_id == openpi_session_id_ &&
            policy_action.request_id != 0 && policy_action.request_id != openpi_last_consumed_request_id_) {
            openpi_last_consumed_request_id_ = policy_action.request_id;
            openpi_request_inflight_ = false;
            if (policy_action.valid) {
                openpi_roundtrip_history_ms_.push_back(policy_action.roundtrip_ms);
                if (openpi_roundtrip_history_ms_.size() > 50) {
                    openpi_roundtrip_history_ms_.erase(openpi_roundtrip_history_ms_.begin());
                }
                if (MergeOpenPiTimedChunk(policy_action, current_arm_q)) {
                    openpi_burst_last_progress_time_ = openpi_now;
                }
            } else if (policy_action.error_class == "fatal") {
                FinishOpenPiBurst("fatal_bridge_error:" + policy_action.fallback_reason);
                openpi_burst_running = false;
            } else {
                openpi_request_needed_ = true;
            }
        }

        const double policy_phase_ms = std::chrono::duration<double, std::milli>(openpi_now - openpi_last_chunk_step_time_).count();
        const float policy_phase = static_cast<float>(std::clamp(policy_phase_ms / openpi_chunk_step_interval_ms_, 0.0, 1.0));
        std::array<float, 7> sampled_arm_gripper{};
        std::array<float, 3> sampled_base{};
        bool chunk_active = openpi_burst_running && SampleOpenPiTimedAction(policy_phase, sampled_arm_gripper, sampled_base);

        const double session_seconds = openpi_burst_running ? std::chrono::duration<double>(openpi_now - openpi_session_start_time_).count() : 0.0;
        const bool finite_done_requesting = !openpi_continuous_mode_ && openpi_burst_steps_done_ >= openpi_burst_steps_target_;
        const bool timed_long_task_owns_deadline = long_task_timed_loop_enabled_ && atomic_task_active_ && active_atomic_action_code_ == 100;
        const bool continuous_limit_reached = openpi_continuous_mode_ && !timed_long_task_owns_deadline &&
                                             (openpi_burst_steps_done_ >= openpi_max_session_chunks_ || session_seconds >= openpi_max_session_seconds_);
        const bool may_request = openpi_burst_running && !finite_done_requesting && !continuous_limit_reached;
        if (may_request && openpi_request_inflight_) {
            const double inflight_ms = std::chrono::duration<double, std::milli>(openpi_now - openpi_request_start_time_).count();
            if (inflight_ms > openpi_inflight_timeout_ms_) {
                std::cout << kOpenPiTag << " " << kOpenPiWarn
                            << "request completion timeout" << kOpenPiReset
                            << " session=" << openpi_session_id_
                            << " elapsed=" << inflight_ms << "ms; requesting latest observation\n";
                openpi_request_inflight_ = false;
                openpi_request_needed_ = true;
            }
        }
        if (may_request && !openpi_request_inflight_ && OpenPiFutureActionCount() <= static_cast<size_t>(openpi_request_lead_steps_)) {
            openpi_request_needed_ = true;
        }

        bool policy_execute = openpi_burst_running && chunk_active && p2b_execute_gate;

        if (openpi_burst_running) {
            const double no_progress_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - openpi_burst_last_progress_time_).count();
            const std::string fallback_reason = openpi_bridge_ ? openpi_bridge_->LastFallbackReason() : "bridge_not_ready";
            if ((finite_done_requesting || continuous_limit_reached) && OpenPiFutureActionCount() == 0) {
                FinishOpenPiBurst(continuous_limit_reached ? "session_limit" : "complete");
                openpi_burst_running = false;
                policy_execute = false;
            } else if (may_request && !chunk_active && no_progress_ms > openpi_burst_step_timeout_ms_) {
                FinishOpenPiBurst(fallback_reason.empty() ? "step_timeout" : fallback_reason);
                openpi_burst_running = false;
                policy_execute = false;
            }
        }

        auto _t0 = std::chrono::steady_clock::now();
        auto _t1 = _t0;
        VecXf raw_policy_q = VecXf::Zero(6);
        bool raw_policy_q_valid = false;
        float raw_policy_gripper = std::numeric_limits<float>::quiet_NaN();

        if (!openpi_burst_running) {
            openpi_previous_command_valid_ = false;
            if (openpi_q_reference_valid_ || openpi_arm_phase_ != OpenPiArmPhase::kFreeSpace) {
                ResetOpenPiArmExecutionState(current_arm_q, current_arm_v, six_dof_tor);
            }
            const bool waiting_for_openpi = atomic_skill_state_ == AtomicSkillState::kWaitingInput ||
                                            atomic_skill_state_ == AtomicSkillState::kWaitingServiceReady;
            if (waiting_for_openpi) {
                // Deployment idle state: keep the exact Home joint configuration until
                // OpenPI has actually started.  Running teleoperation IK here can change
                // the joint configuration even when the end-effector target is unchanged.
                command_q = q_goal.head(6);
                command_v.setZero();
                record_action_q = command_q;
                UpdateSafeGripperTarget(q_goal(6), dt);
            } else {
                teleop_ptr_->Run(current_arm_q, current_arm_v);
                _t1 = std::chrono::steady_clock::now();
                VecXf teleop_q = teleop_ptr_->GetTeleJointPositions().cast<float>();
                VecXf teleop_v = teleop_ptr_->GetTeleJointVelocities().cast<float>();
                command_q = teleop_q;
                command_v = teleop_v;
                record_action_q = teleop_q;
                UpdateSafeGripperTarget(teleop_ptr_->GetTeleGripperTarget(), dt);
            }
        } else if (policy_execute) {
            VecXf policy_q = VecXf::Zero(6);
            for (int i = 0; i < 6; ++i) {
                policy_q(i) = sampled_arm_gripper[i];
            }
            raw_policy_q = policy_q;
            raw_policy_q_valid = true;
            const auto gripper_row = openpi_timed_actions_.find(openpi_policy_tick_);
            raw_policy_gripper = gripper_row != openpi_timed_actions_.end()
                                            ? gripper_row->second.arm_gripper[6]
                                            : sampled_arm_gripper[6];
            float switch_alpha = 1.0f;
            if (openpi_startup_blend_active_) {
                switch_alpha = std::clamp(
                                (static_cast<float>(openpi_policy_tick_ - openpi_startup_blend_tick_) +
                                policy_phase) / static_cast<float>(openpi_startup_blend_steps_),
                                0.0f, 1.0f);
                switch_alpha = switch_alpha * switch_alpha * (3.0f - 2.0f * switch_alpha);
                if (switch_alpha >= 1.0f) openpi_startup_blend_active_ = false;
            }
            VecXf desired_command_q = (1.0f - switch_alpha) * openpi_switch_from_q_ + switch_alpha * policy_q;
            FilterOpenPiArmCommand(desired_command_q, current_arm_q, current_arm_v, six_dof_tor, true, dt, command_q, command_v);
            openpi_smoothed_policy_q_ = command_q;
            openpi_smoothed_policy_q_valid_ = true;
            record_action_q = command_q;
            // Diagnostic adapter: invert only the server action value. Observation
            // state keeps its original convention; raw=0 commands open, raw=1 closes.
            const float inverted_policy_gripper = 1.0f - std::clamp(raw_policy_gripper, 0.0f, 1.0f);
            const float blended_policy_gripper = std::clamp((1.0f - switch_alpha) * openpi_switch_from_gripper_ + switch_alpha * inverted_policy_gripper, 0.0f, 1.0f);
            openpi_last_policy_gripper_ = blended_policy_gripper;
            UpdateSafeGripperTarget( DenormalizePolicyGripper(blended_policy_gripper), dt);
        } else {
            FilterOpenPiArmCommand(current_arm_q, current_arm_q, current_arm_v, six_dof_tor, false, dt, command_q, command_v);
            record_action_q = command_q;
            const bool keep_previous_gripper_mode = p2b_execute_gate && openpi_burst_running;
            if (keep_previous_gripper_mode) {
                UpdateSafeGripperTarget(DenormalizePolicyGripper(openpi_last_policy_gripper_), dt);
            } else {
                UpdateSafeGripperTarget(joint_pos_(6), dt);
            }
        }

        if (openpi_arm_abort_requested_) {
            const std::string arm_abort_reason = openpi_arm_abort_reason_.empty()
                                                    ? "arm_contact_abort"
                                                    : openpi_arm_abort_reason_;
            command_q = current_arm_q;
            command_v.setZero();
            openpi_contact_assist_torque_.setZero();
            if (openpi_burst_state_ == OpenPiBurstState::kRunning) {
                FinishOpenPiBurst(arm_abort_reason);
            }
            openpi_burst_running = false;
            policy_execute = false;
        }

        std::array<float, 3> nav_step{{0.0f, 0.0f, 0.0f}};
        if (chunk_active) {
            float base_alpha = 1.0f;
            if (openpi_startup_blend_active_) {
                base_alpha = std::clamp(
                            (static_cast<float>(openpi_policy_tick_ - openpi_startup_blend_tick_) +
                            policy_phase) / static_cast<float>(openpi_startup_blend_steps_),
                            0.0f, 1.0f);
                base_alpha = base_alpha * base_alpha * (3.0f - 2.0f * base_alpha);
            }
            for (int i = 0; i < 3; ++i) {
                nav_step[i] = (1.0f - base_alpha) * openpi_switch_from_nav_[i] + base_alpha * sampled_base[i];
            }
        }
        const float nav_dt = std::clamp(dt, 5e-4f, 2e-2f);
        for (int i = 0; i < 3; ++i) {
            const float max_delta = openpi_base_acceleration_limits_[i] * nav_dt;
            nav_step[i] = openpi_last_nav_action_[i] + std::clamp(
                nav_step[i] - openpi_last_nav_action_[i], -max_delta, max_delta);
        }
        openpi_last_nav_action_ = nav_step;
        const bool base_session_execute = openpi_burst_running && p2b_execute_gate && openpi_base_execute_enabled_;
        ApplyOpenPiBaseCommand(nav_step, base_session_execute);

        const auto _t2 = std::chrono::steady_clock::now();
        const double _ik_us   = std::chrono::duration<double,std::micro>(_t1-_t0).count();
        const double _rest_us = std::chrono::duration<double,std::micro>(_t2-_t1).count();

        // 每次进入异常只打印前5条，恢复正常后重置计数
        static int _stutter_cnt = 0;
        const bool _stutter = (_cycle_dt_ms > 15.0 || _ik_us > 6000.0 || _vr_age_ms > 100.0);
        if (_stutter) {
            if (_stutter_cnt < 5) {
                std::cout << "[STUTTER]"
                            << " cycle=" << _cycle_dt_ms << "ms"
                            << " ik=" << _ik_us << "us"
                            << " vr_age=" << _vr_age_ms << "ms\n";
            }
            ++_stutter_cnt;
        } else {
            _stutter_cnt = 0;
        }

        Eigen::Matrix<float, 6, 1> arm_feedforward_torque = six_dof_tor;
        if (policy_execute) {
            arm_feedforward_torque += openpi_contact_assist_torque_;
        }
        SendArmCommand(command_q, command_v, arm_feedforward_torque);
        if (raw_policy_q_valid) {
            WriteOpenPiControlTrace(policy_action, has_policy_action, policy_execute,
                                    raw_policy_q, command_q, command_v,
                                    current_arm_q, current_arm_v,
                                    raw_policy_gripper);
        }

        // Preserve detailed scalar diagnostics at ~5 Hz, but keep the operator
        // console readable by printing one compact line at ~1 Hz.  The 1 kHz
        // control path never writes camera buffers or action-chunk arrays here.
        const int status_cycle = cycle_++;
        if (cycle_ >= 1000) cycle_ = 0;
        const bool detail_status_due = (status_cycle % 200) == 0;
        const bool console_status_due = status_cycle == 0;
        if (detail_status_due || console_status_due) {
            const bool rec = collector_ptr_ && collector_ptr_->IsRecording();
            const char* mode = openpi_burst_running ? "openpi_burst" : "teleop_collect";
            const char* scheduler = chunk_active ? "ACTIVE" :
                                    (openpi_request_inflight_ ? "INFLIGHT" : "WAIT");
            const char* gripper_mode = gripper_contact_hold_ ? "DIRECT_CONTACT_HOLD" :
                                    (IsGripperClosing(gripper_cmd_pos_, joint_pos_(6)) ?
                                        "DIRECT_CLOSE" : "DIRECT_OPEN");
            const size_t queue_size = OpenPiFutureActionCount();
            const float arm_error = (command_q - current_arm_q).cwiseAbs().maxCoeff();
            const float raw_error = raw_policy_q_valid
                                    ? (raw_policy_q - current_arm_q).cwiseAbs().maxCoeff() : 0.0f;
            const float qref_error = openpi_q_reference_valid_
                                    ? (openpi_q_reference_ - current_arm_q).cwiseAbs().maxCoeff() : 0.0f;
            const float grip_policy_cmd = std::isfinite(raw_policy_gripper)
                                    ? 1.0f - std::clamp(raw_policy_gripper, 0.0f, 1.0f)
                                    : std::numeric_limits<float>::quiet_NaN();
            const uint64_t request_id = has_policy_action ? policy_action.request_id : openpi_active_request_id_;
            const double request_rt_ms = has_policy_action ? policy_action.roundtrip_ms : 0.0;
            const double request_infer_ms = has_policy_action ? policy_action.server_infer_ms : 0.0;
            std::string fallback_reason;
            if (openpi_burst_running && openpi_bridge_) {
                fallback_reason = openpi_bridge_->LastFallbackReason();
                std::replace(fallback_reason.begin(), fallback_reason.end(), ',', ';');
            }
            double detector_elapsed_s = 0.0;
            if (long_task_stage_started_ms_ > 0.0) {
                detector_elapsed_s = std::max(0.0, (AtomicMonotonicMs() - long_task_stage_started_ms_) / 1000.0);
            }

            uint64_t chunk_request_id = 0;
            int action_row = -1;
            float model_grip = std::numeric_limits<float>::quiet_NaN();
            float scheduled_grip = std::numeric_limits<float>::quiet_NaN();
            const auto timed = openpi_timed_actions_.find(openpi_policy_tick_);
            if (timed != openpi_timed_actions_.end()) {
                chunk_request_id = timed->second.request_id;
                action_row = timed->second.action_index;
                model_grip = timed->second.model[6];
                scheduled_grip = timed->second.arm_gripper[6];
            }

            if (detail_status_due && openpi_status_trace_) {
                openpi_status_trace_ << std::fixed << std::setprecision(6)
                    << OpenPiWallClockMs() << ',' << mode << ','
                    << (policy_execute ? 1 : 0) << ',' << (rec ? 1 : 0) << ','
                    << openpi_burst_steps_done_ << ',' << openpi_session_id_ << ','
                    << scheduler << ',' << openpi_policy_tick_ << ',' << queue_size << ','
                    << (openpi_request_inflight_ ? 1 : 0) << ',' << request_id << ','
                    << OpenPiRoundtripP50Ms() << ',' << OpenPiRoundtripP95Ms() << ','
                    << request_rt_ms << ',' << request_infer_ms << ','
                    << command_v.cwiseAbs().maxCoeff() << ',' << arm_error << ','
                    << raw_error << ',' << OpenPiArmPhaseName() << ',' << qref_error << ','
                    << openpi_contact_force_magnitude_n_ << ','
                    << openpi_contact_progress_m_value_ << ','
                    << openpi_contact_assist_torque_.cwiseAbs().maxCoeff() << ','
                    << gripper_mode << ',' << raw_policy_gripper << ','
                    << grip_policy_cmd << ',' << gripper_cmd_pos_ << ',' << joint_pos_(6) << ','
                    << gripper_cmd_tff_ << ','
                    << (openpi_p2b_operator_confirmed_ ? 1 : 0) << ','
                    << VrData::right_grip_.load() << ','
                    << joint_tau_.segment(0,6).cwiseAbs().maxCoeff() << ','
                    << openpi_last_nav_action_[0] << ',' << openpi_last_nav_action_[1] << ','
                    << openpi_last_nav_action_[2] << ',' << (base_session_execute ? 1 : 0) << ','
                    << fallback_reason << ',' << chunk_request_id << ',' << action_row << ','
                    << model_grip << ',' << scheduled_grip << ','
                    << (long_task_detector_enabled_
                            ? LongTaskStageName(long_task_active_stage_index_)
                            : (long_task_timed_loop_enabled_ ? "TIMED" : "OFF")) << ','
                    << long_task_active_stage_generation_ << ',' << detector_elapsed_s << ','
                    << long_task_last_detector_probability_ << ','
                    << long_task_last_detector_threshold_ << ',' << long_task_result_bits_ << '\n';
                if (++openpi_status_rows_since_flush_ >= 5) {
                    openpi_status_trace_.flush();
                    openpi_status_rows_since_flush_ = 0;
                }
            }

            if (console_status_due) {
                std::cout << "[STATUS] mode=" << mode
                            << " exec=" << (policy_execute ? "YES" : "NO")
                            << " session=" << openpi_session_id_
                            << " scheduler=" << scheduler
                            << " tick=" << openpi_policy_tick_
                            << " queue=" << queue_size
                            << " inflight=" << (openpi_request_inflight_ ? "YES" : "NO")
                            << " req=" << request_id
                            << " rt=" << request_rt_ms << "ms"
                            << " infer=" << request_infer_ms << "ms"
                            << " arm_err=" << arm_error
                            << " raw_err=" << raw_error
                            << " grip=" << gripper_mode
                            << " raw=" << raw_policy_gripper
                            << " q=" << joint_pos_(6) << "/" << gripper_cmd_pos_
                            << " tff=" << gripper_cmd_tff_;
                if (long_task_detector_enabled_) {
                    std::cout << " detector=" << LongTaskStageName(long_task_active_stage_index_)
                            << " elapsed=" << detector_elapsed_s << "s"
                            << " p=" << long_task_last_detector_probability_
                            << "/" << long_task_last_detector_threshold_
                            << " bits=" << long_task_result_bits_;
                } else if (long_task_timed_loop_enabled_) {
                    std::cout << " timed_loop=" << detector_elapsed_s << "/" << long_task_timeout_s_ << "s" << " detector=OFF";
                }
                if (!fallback_reason.empty()) {
                    std::cout << " " << kOpenPiWarn << "fallback=" << fallback_reason << kOpenPiReset;
                }
                std::cout << '\n';
            }
        }

        FeedCollector(record_action_q);
        }
    }
    void OnExit() {
        atomic_task_accept_enabled_.store(false);
        long_task_start_latched_.store(false);
        PublishAtomicExecutorState(AtomicExecutorState::kNotReady);
        ApplyOpenPiBaseCommand({{0.0f, 0.0f, 0.0f}}, false);
        if (long_task_detector_bridge_) {
            long_task_detector_bridge_->EndSession("state_exit");
            long_task_detector_bridge_->Stop();
            long_task_detector_bridge_.reset();
        }
        if (openpi_bridge_) {
            openpi_bridge_->EndSession("state_exit");
            openpi_bridge_->Stop();
            openpi_bridge_.reset();
        }
        if (collector_ptr_) collector_ptr_->Finish();
        if (openpi_control_trace_) {
            openpi_control_trace_.flush();
            openpi_control_trace_.close();
        }
        if (openpi_status_trace_) {
            openpi_status_trace_.flush();
            openpi_status_trace_.close();
        }
    }
    bool LoseControlJudge() {
        if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::JointDamping)) {
            return true;
        }
        return false;
    }
    bool Command_P2P_6dof( float total_time, float time_in_task, const pinocchio::SE3Tpl<float>& start_T, 
        const pinocchio::SE3Tpl<float>& tar_T, const Eigen::Matrix<float,6,1>& q_ref, float * out_pos_err_m, float * out_ang_err_rad){
        constexpr int DBG_P2P = 1;

        if (out_pos_err_m)   *out_pos_err_m = -1.f;
        if (out_ang_err_rad) *out_ang_err_rad = -1.f;

        if (total_time <= 1e-6f) {
            if (DBG_P2P) std::cout << "[P2P FAIL] total_time too small: " << total_time << "\n";
            return false;
        }

        time_in_task = std::clamp(time_in_task, 0.f, total_time);

        const Eigen::Matrix4f T0 = start_T.toHomogeneousMatrix().cast<float>();
        const Eigen::Matrix4f T1 = tar_T.toHomogeneousMatrix().cast<float>();

        const Eigen::Matrix<float,7,1> start_pose = TF2Pose(T0); // x y z qx qy qz qw
        const Eigen::Matrix<float,7,1> tar_pose   = TF2Pose(T1);

        Eigen::Matrix<float,7,1> plan_pose;  plan_pose.setZero();
        Eigen::Matrix<float,6,1> plan_twist; plan_twist.setZero(); // planner: [v(3), w(3)]

        if (!Planner_Scurve_Cartesian(time_in_task, total_time, start_pose, tar_pose, plan_pose, plan_twist)){
            if (DBG_P2P) {
                std::cout << "[P2P FAIL] Planner_Scurve_Cartesian failed. t=" << time_in_task << "/" << total_time << "\n";
            }
            return false;
        }

        {
            // plan_pose: [x y z qx qy qz qw]
            Eigen::Quaternionf q_plan(plan_pose(6), plan_pose(3), plan_pose(4), plan_pose(5)); // (w,x,y,z)

            // 以 seed 姿态做 sign 连续性参考（防止翻转）
            const Eigen::Matrix4f T_seed = arm_ptr_->FK_T0E(q_ref);
            Eigen::Quaternionf q_seed(T_seed.block<3,3>(0,0));
            q_seed.normalize();

            if (q_seed.dot(q_plan) < 0.f) {
                q_plan.coeffs() *= -1.f; // (x,y,z,w) 同时取反
            }
            q_plan.normalize();

            plan_pose(3) = q_plan.x();
            plan_pose(4) = q_plan.y();
            plan_pose(5) = q_plan.z();
            plan_pose(6) = q_plan.w();
        }

        static Eigen::Matrix<float,6,1> last_q_sol = Eigen::Matrix<float,6,1>::Zero();
        static bool last_q_sol_valid = false;

        Eigen::Matrix<float,6,1> seed = q_ref;
        if (last_q_sol_valid) seed = last_q_sol;

        Eigen::Matrix<float,6,1> q_sol = seed;
        bool used_relax_rot = false;
        Eigen::Matrix<float,7,1> pose_relax = plan_pose; // 先占位，后面可能改

        bool ik_ok = arm_ptr_->IK(plan_pose, q_sol);

        if (!ik_ok) {
            // relax：保持位置跟踪，姿态用 seed 的 FK 姿态
            const Eigen::Matrix4f T_seed = arm_ptr_->FK_T0E(seed);
            Eigen::Quaternionf q_seed(T_seed.block<3,3>(0,0));
            q_seed.normalize();

            pose_relax = plan_pose;
            pose_relax(3) = q_seed.x();
            pose_relax(4) = q_seed.y();
            pose_relax(5) = q_seed.z();
            pose_relax(6) = q_seed.w();

            Eigen::Matrix<float,6,1> q_try = seed;
            bool ok_relax = arm_ptr_->IK(pose_relax, q_try);

            if (ok_relax) {
                q_sol = q_try;
                ik_ok = true;
                used_relax_rot = true;
            } else {
                if (DBG_P2P) {
                    static int print_cnt = 0;
                    if ((print_cnt++ % 200) == 0){
                        std::cout << "[P2P FAIL] IK failed (including relax)\n";
                        std::cout << "  plan xyz: " << plan_pose.head<3>().transpose() << "\n";
                        std::cout << "  plan quat(xyzw): " << plan_pose(3) << " " << plan_pose(4) << " "  << plan_pose(5) << " " << plan_pose(6) << "\n";
                        std::cout << "  seed q: " << seed.transpose() << "\n";
                    }
                    
                }
                return false;
            }
        }

        last_q_sol = q_sol;
        last_q_sol_valid = true;

        const Eigen::Matrix<float,7,1>& pose_for_check = used_relax_rot ? pose_relax : plan_pose;

        const Eigen::Matrix4f T_check  = arm_ptr_->FK_T0E(q_sol);
        const Eigen::Matrix4f T_target = Pose2TF(pose_for_check);

        const float pos_err = (T_check.block<3,1>(0,3) - T_target.block<3,1>(0,3)).norm();

        float ang_err = 0.f;
        if (!used_relax_rot) {
            const Eigen::Matrix3f Rerr = T_check.block<3,3>(0,0).transpose() * T_target.block<3,3>(0,0);
            ang_err = Eigen::AngleAxisf(Rerr).angle();
        }

        if (out_pos_err_m)   *out_pos_err_m = pos_err;
        if (out_ang_err_rad) *out_ang_err_rad = ang_err;

        Eigen::Matrix<float,6,1> twist_pin;
        twist_pin.head<3>() = plan_twist.tail<3>(); // angular w
        twist_pin.tail<3>() = plan_twist.head<3>(); // linear  v

        Eigen::Matrix<float,6,6> J = arm_ptr_->GetJacobian(q_sol); // 一定要用 q_sol
        Eigen::Matrix<float,6,6> JJt = J * J.transpose();

        const float damping = 1e-4f; // 可调
        JJt += damping * Eigen::Matrix<float,6,6>::Identity();

        Eigen::Matrix<float,6,1> y = JJt.ldlt().solve(twist_pin);
        Eigen::Matrix<float,6,1> qdot = J.transpose() * y;

        plan_traj_.setZero();
        plan_traj_.col(0).segment<6>(0) = q_sol;  // pos
        plan_traj_.col(1).segment<6>(0) = qdot;   // vel

        plan_traj_(6,0) = joint_pos_(6);
        plan_traj_(6,1) = 0.f;
        plan_traj_(6,2) = 0.f;

        return true;
    }
    StateName GetNextStateName() {
        if (uc_ptr_->GetUserCommand()->safe_control_mode != 0) {
            return StateName::kJointDamping;
        }
        if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::WaitingForStand)) {
            return StateName::kIdle;
        }
        if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::Reset)) {
            return StateName::kReset;
        }
        return StateName::kStandUp;
    }
    bool Planner_Scurve_Cartesian(float task_time, float total_time, VecXf start_pos, VecXf tar_pos, Eigen::Ref<VecXf> plan_pose, Eigen::Ref<VecXf> plan_twist){
        // calc trans distance     
        double trans_dis = (tar_pos.head<3>() - start_pos.head<3>()).norm();

        // calc rot distance
        Eigen::Quaternionf q_start(start_pos[6], start_pos[3], start_pos[4], start_pos[5]);
        Eigen::Quaternionf q_tar(tar_pos[6], tar_pos[3], tar_pos[4], tar_pos[5]);
        if (q_start.dot(q_tar) < 0.0) {
            // 点积为负，取劣弧
            q_tar.coeffs() = -q_tar.coeffs();
        } 
        Eigen::Quaternionf q_diff = (q_start.inverse() * q_tar).normalized();
        Eigen::AngleAxisf angle_axis(q_diff);
        double rot_dis = angle_axis.angle();

        bool has_trans = trans_dis > 1e-5;
        bool has_rot = rot_dis > 1e-5;

        // cornercase
        if (!has_trans && !has_rot) {
            plan_pose = start_pos;
            plan_twist.setZero();
            return true; 
        }

        // scale V_max, A_max, J_max by trans_dis & rot_dis, choose the minimal
        double V_max_trans = has_trans ? (VMAX_TRANSLATION / trans_dis) : 1e10;
        double A_max_trans = has_trans ? (AMAX_TRANSLATION / trans_dis) : 1e10;
        double J_max_trans = has_trans ? (JMAX_TRANSLATION / trans_dis) : 1e10;

        double V_max_rot = has_rot ? (VMAX_ROTATION / rot_dis) : 1e10;
        double A_max_rot = has_rot ? (AMAX_ROTATION / rot_dis) : 1e10;
        double J_max_rot = has_rot ? (JMAX_ROTATION / rot_dis) : 1e10; 

        double V_limit = std::min(V_max_trans, V_max_rot);
        double A_limit = std::min(A_max_trans, A_max_rot);
        double J_limit = std::min(J_max_trans, J_max_rot);
        
        // std::cout << "V_limit: " << V_max_trans << " " << V_max_rot << std::endl;
        // std::cout << "A_limit: " << A_max_trans << " " << A_max_rot << std::endl;
        // std::cout << "J_limit: " << J_max_trans << " " << J_max_rot << std::endl;

        // calc pos and vel at task_time
        
        if (planner.setup_with_time(1.0, V_limit, A_limit, J_limit, total_time)) {

            double s = planner.get_position(task_time);
            double s_dot = planner.get_velocity(task_time);

            // std::cout << "start: " << start_pos.transpose() << std::endl;
            // std::cout << "tar: " << tar_pos.transpose() << std::endl;
            // std::cout << "sdot: " << s_dot << std::endl;

            // 位置与线速度向量插值
            plan_pose.head<3>() = start_pos.head<3>() + s * (tar_pos.head<3>() - start_pos.head<3>());
            plan_twist.head<3>() = s_dot * (tar_pos.head<3>() - start_pos.head<3>());

            // 姿态插值：slerp，连续性由scurve保证
            Eigen::Quaternionf q_plan = q_start.slerp(s, q_tar);
            plan_pose[3] = q_plan.x();
            plan_pose[4] = q_plan.y();
            plan_pose[5] = q_plan.z();
            plan_pose[6] = q_plan.w();

            if(rot_dis < 1e-6){
                plan_twist.tail<3>().setZero();
            }
            else{
                // 角速度向量： omega = s_dot * theta * 旋转轴
                Vec3f rot_axis_world = q_start * angle_axis.axis(); // 转换到世界坐标系的旋转轴
                plan_twist.tail<3>() = (s_dot * rot_dis) * rot_axis_world;
            }
        
        } else {
            return false;
        }

        return true;
    }

private:
    void ResetGripperStateFromFeedback() {
        const float q7 = joint_pos_.size() > 6 && std::isfinite(joint_pos_(6))
                            ? joint_pos_(6)
                            : 0.0f;
        gripper_cmd_pos_ = gripper_feedback_valid_ ? ClampGripperPos(q7) : q7;
        gripper_cmd_vel_ = 0.f;
        gripper_cmd_tff_ = 0.f;
        gripper_hold_tff_ = 0.f;
        gripper_open_request_active_ = NormalizePolicyGripper(gripper_cmd_pos_) >= 0.5f;
        gripper_contact_hold_ = false;
        gripper_hold_pos_ = gripper_cmd_pos_;
        gripper_hold_contact_pos_ = gripper_cmd_pos_;
        gripper_hold_effort_target_ = 0.f;
        gripper_contact_candidate_time_ = 0.f;
        gripper_close_progress_pos_ = gripper_cmd_pos_;
        gripper_open_stall_candidate_time_ = 0.f;
        gripper_open_progress_pos_ = gripper_cmd_pos_;
        gripper_tau_filtered_ = joint_tau_.size() > 6 && std::isfinite(joint_tau_(6)) ? joint_tau_(6) : 0.f;
        gripper_cmd_kp_ = gripper_feedback_valid_ && cp_ptr_->arm_kp.size() > 6 ? cp_ptr_->arm_kp(6) : 0.f;
        gripper_cmd_kd_ = gripper_feedback_valid_ && cp_ptr_->arm_kd.size() > 6 ? cp_ptr_->arm_kd(6) : 0.f;
        gripper_open_stall_ = false;
        gripper_open_stall_pos_ = gripper_cmd_pos_;
        openpi_last_policy_gripper_ = NormalizePolicyGripper(gripper_cmd_pos_);
    }
    void UpdateSafeGripperTarget(float target_pos, float dt) {
        if (openpi_dataset_matched_gripper_) {
            UpdateDatasetMatchedGripperTarget(target_pos, dt);
            return;
        }

        if (!gripper_feedback_valid_ || joint_pos_.size() <= 6 || joint_tau_.size() <= 6 || !std::isfinite(joint_pos_(6)) ||
             !std::isfinite(joint_tau_(6)) || !std::isfinite(target_pos)) {
            if (joint_pos_.size() > 6 && std::isfinite(joint_pos_(6))) {
                gripper_cmd_pos_ = joint_pos_(6);
            }
            gripper_cmd_vel_ = 0.f;
            gripper_cmd_tff_ = 0.f;
            gripper_cmd_kp_ = 0.f;
            gripper_cmd_kd_ = 0.f;
            gripper_contact_hold_ = false;
            return;
        }

        constexpr float kGripVelMax = 1.8f;
        constexpr float kGripTffClose = 0.6f;
        constexpr float kGripTffHold = 0.24f;
        constexpr float kGripTffMax = 0.8f;
        constexpr float kContactTauThr = 3.8f;
        constexpr float kHoldReleaseMargin = 0.01f;
        constexpr float kHoldCloseBias = 0.005f;

        auto Clampf = [](float value, float lower, float upper) {
            return std::max(lower, std::min(value, upper));
        };

        dt = std::max(1.0e-3f, dt);
        const float q7 = joint_pos_(6);
        const float tau7 = std::fabs(joint_tau_(6));
        const float raw_target = Clampf(target_pos, TELEOP_GRIPPER_JOINT_MIN, TELEOP_GRIPPER_JOINT_MAX);
        float target = raw_target;

        if (gripper_contact_hold_) {
            const bool release_requested = raw_target < gripper_hold_pos_ - kHoldReleaseMargin;
            if (release_requested) {
                gripper_contact_hold_ = false;
                target = raw_target;
            } else {
                target = Clampf(gripper_hold_pos_ + kHoldCloseBias, TELEOP_GRIPPER_JOINT_MIN, TELEOP_GRIPPER_JOINT_MAX);
            }
        }

        const bool closing = target > q7 + 1.0e-5f;
        const bool contact_detected = closing && tau7 > kContactTauThr;
        if (!gripper_contact_hold_ && contact_detected) {
            gripper_contact_hold_ = true;
            gripper_hold_pos_ = Clampf(q7, TELEOP_GRIPPER_JOINT_MIN, TELEOP_GRIPPER_JOINT_MAX);
            target = Clampf(gripper_hold_pos_ + kHoldCloseBias, TELEOP_GRIPPER_JOINT_MIN, TELEOP_GRIPPER_JOINT_MAX);
            std::cout << "[GRIP SAFETY] contact detected, tau7=" << tau7 << ", freeze at q7=" << gripper_hold_pos_ << ".\n";
        } else if (gripper_contact_hold_) {
            target = Clampf(gripper_hold_pos_ + kHoldCloseBias, TELEOP_GRIPPER_JOINT_MIN, TELEOP_GRIPPER_JOINT_MAX);
        }

        const float max_step = std::max(1.0e-6f, kGripVelMax * dt);
        const float delta = Clampf(target - gripper_cmd_pos_, -max_step, max_step);
        gripper_cmd_pos_ = Clampf(gripper_cmd_pos_ + delta, TELEOP_GRIPPER_JOINT_MIN, TELEOP_GRIPPER_JOINT_MAX);
        gripper_cmd_vel_ = Clampf((gripper_cmd_pos_ - q7) / std::max(dt, 1.0e-3f), -kGripVelMax, kGripVelMax);

        const bool command_closing = gripper_cmd_pos_ > q7 + 1.0e-5f;
        float tff = 0.f;
        if (gripper_contact_hold_) {
            tff = kGripTffHold;
        } else if (command_closing) {
            tff = kGripTffClose;
        }
        gripper_cmd_tff_ = Clampf(tff, -kGripTffMax, kGripTffMax);
        if (gripper_contact_hold_) {
            gripper_cmd_kp_ = 3.0f;
            gripper_cmd_kd_ = 0.12f;
        } else if (command_closing) {
            gripper_cmd_kp_ = 5.0f;
            gripper_cmd_kd_ = 0.30f;
        } else {
            gripper_cmd_kp_ = 1.5f;
            gripper_cmd_kd_ = 0.08f;
        }
    }
    void UpdateDatasetMatchedGripperTarget(float target_pos, float dt) {
        // Keep this branch aligned with the gripper controller used while collecting
        // the training demonstrations. Unlike teleoperation, the requested target is
        // continuous, so contact/release decisions are derived from its direction.
        constexpr float kGripCloseVelMax = 3.0f;
        constexpr float kGripOpenVelMax = 5.0f;
        constexpr float kGripTffClose = 0.6f;
        constexpr float kGripTffMax = 0.8f;
        constexpr float kGripCloseTorqueLimit = 8.0f;
        constexpr float kGripOpenTorqueLimit = 6.0f;
        constexpr float kMotionDeadband = 0.005f;
        constexpr float kContactMaxVelocity = 0.30f;
        constexpr float kContactConfirmTime = 0.08f;
        constexpr float kContactFilterTime = 0.03f;
        constexpr float kContactMinCloseTravel = 0.08f;
        constexpr float kContactMinTrackingError = 0.03f;
        constexpr float kContactProgressEpsilon = 0.01f;
        constexpr float kContactMinFilteredTorque = 1.5f;
        constexpr float kHoldReleaseMargin = 0.03f;
        constexpr float kHoldEffort = 8.0f;
        constexpr float kHoldInitialPreload = 0.06f;
        constexpr float kHoldCloseReferenceRate = 0.30f;
        constexpr float kHoldMaxExtraCloseTravel = 0.15f;
        constexpr float kHoldRegraspOpenTravel = 0.03f;
        constexpr float kHoldForceRampRate = 30.0f;
        constexpr float kHoldKd = 1.0f;
        constexpr float kOpenStallTauThreshold = 5.0f;
        constexpr float kOpenProgressEpsilon = 0.01f;
        constexpr float kOpenStallConfirmTime = 0.25f;
        constexpr float kOpenStallKd = 1.5f;

        if (!gripper_feedback_valid_ || joint_pos_.size() <= 6 || joint_vel_.size() <= 6 || joint_tau_.size() <= 6 ||
         !std::isfinite(joint_pos_(6)) || !std::isfinite(joint_vel_(6)) || !std::isfinite(joint_tau_(6)) || !std::isfinite(target_pos)) {
            if (joint_pos_.size() > 6 && std::isfinite(joint_pos_(6))) {
                gripper_cmd_pos_ = joint_pos_(6);
            }
            gripper_cmd_vel_ = 0.0f;
            gripper_cmd_tff_ = 0.0f;
            gripper_hold_tff_ = 0.0f;
            gripper_cmd_kp_ = 0.0f;
            gripper_cmd_kd_ = 0.0f;
            gripper_contact_hold_ = false;
            return;
        }

        auto Clampf = [](float value, float lower, float upper) {
                        return std::clamp(value, lower, upper);
                    };

        dt = std::clamp(dt, 1.0e-3f, 0.02f);
        const float q7 = joint_pos_(6);
        const float dq7 = joint_vel_(6);
        const float tau7 = joint_tau_(6);
        const float close_dir = GripperCloseDirection();
        const float open_pos = GripperOpenPosition();
        const float q7_clamped = ClampGripperPos(q7);
        const float raw_target = ClampGripperPos(target_pos);
        const float directional_error = close_dir * (raw_target - q7_clamped);
        const bool closing_requested = directional_error > kMotionDeadband;
        const bool opening_requested = directional_error < -kMotionDeadband;
        const bool opening_started = opening_requested && !gripper_open_request_active_;
        const bool closing_started = closing_requested && gripper_open_request_active_;
        if (opening_requested) {
            gripper_open_request_active_ = true;
        } else if (closing_requested) {
            gripper_open_request_active_ = false;
        }

        const float filter_alpha = dt / (kContactFilterTime + dt);
        gripper_tau_filtered_ += filter_alpha * (tau7 - gripper_tau_filtered_);
        const float filtered_tau_magnitude = std::fabs(gripper_tau_filtered_);

        auto LimitCommandEffort = [&](float command_pos, float command_vel, float& kp, float& kd, float tff) {
                                    const float pd_effort = kp * (command_pos - q7_clamped) + kd * (command_vel - dq7);
                                    const float predicted_effort = pd_effort + tff;
                                    const float limited_directional_effort = Clampf(close_dir * predicted_effort, -kGripOpenTorqueLimit, kGripCloseTorqueLimit);
                                    const float limited_effort = close_dir * limited_directional_effort;
                                    if (std::fabs(limited_effort - predicted_effort) > 1.0e-4f && std::fabs(pd_effort) > 1.0e-4f) {
                                        const float gain_scale = Clampf((limited_effort - tff) / pd_effort, 0.0f, 1.0f);
                                        kp *= gain_scale;
                                        kd *= gain_scale;
                                    }
                                };

        if (gripper_contact_hold_) {
        const bool release_requested = close_dir * (raw_target - gripper_hold_contact_pos_) < -kHoldReleaseMargin;
            if (release_requested) {
                gripper_contact_hold_ = false;
                gripper_hold_effort_target_ = 0.0f;
                gripper_hold_tff_ = 0.0f;
                gripper_contact_candidate_time_ = 0.0f;
                gripper_close_progress_pos_ = q7_clamped;
                std::cout << "[GRIP DATASET] release requested, leave contact hold.\n";
            }
        }

        if (!gripper_contact_hold_ && opening_requested) {
            gripper_hold_effort_target_ = 0.0f;
            gripper_hold_tff_ = 0.0f;
            gripper_contact_candidate_time_ = 0.0f;
            gripper_close_progress_pos_ = q7_clamped;
            if (opening_started) {
                gripper_open_stall_ = false;
                gripper_open_stall_candidate_time_ = 0.0f;
                gripper_open_progress_pos_ = q7_clamped;
            }
        } else if (!gripper_contact_hold_ && closing_started) {
            gripper_hold_effort_target_ = 0.0f;
            gripper_hold_tff_ = 0.0f;
            gripper_contact_candidate_time_ = 0.0f;
            gripper_close_progress_pos_ = q7_clamped;
            gripper_open_stall_ = false;
            gripper_open_stall_candidate_time_ = 0.0f;
            gripper_open_progress_pos_ = q7_clamped;
        }

        const float close_travel_from_open = close_dir * (q7_clamped - open_pos);
        const float close_tracking_error = close_dir * (raw_target - q7_clamped);
        if (!gripper_contact_hold_ && closing_requested) {
            const float close_progress = close_dir * (q7_clamped - gripper_close_progress_pos_);
            if (close_progress >= kContactProgressEpsilon) {
                gripper_close_progress_pos_ = q7_clamped;
                gripper_contact_candidate_time_ = 0.0f;
            } else if (close_travel_from_open > kContactMinCloseTravel && close_tracking_error > kContactMinTrackingError &&
                        std::fabs(dq7) < kContactMaxVelocity && filtered_tau_magnitude >= kContactMinFilteredTorque) {
                gripper_contact_candidate_time_ += dt;
            } else {
                gripper_contact_candidate_time_ = 0.0f;
            }
        } else if (!gripper_contact_hold_) {
            gripper_contact_candidate_time_ = 0.0f;
            gripper_close_progress_pos_ = q7_clamped;
        }

        if (!gripper_contact_hold_ && gripper_contact_candidate_time_ >= kContactConfirmTime) {
            gripper_contact_hold_ = true;
            gripper_hold_contact_pos_ = q7_clamped;
            gripper_hold_pos_ = ClampGripperPos(q7_clamped + close_dir * kHoldInitialPreload);
            gripper_hold_effort_target_ = kHoldEffort;
            gripper_hold_tff_ = 0.0f;
            gripper_contact_candidate_time_ = 0.0f;
            gripper_close_progress_pos_ = q7_clamped;
            std::cout << "[GRIP DATASET] contact confirmed, tau7=" << tau7
                        << ", filtered_abs_tau=" << filtered_tau_magnitude
                        << ", hold_q7=" << gripper_hold_pos_
                        << ", target_effort=" << gripper_hold_effort_target_ << ".\n";
        }

        if (gripper_contact_hold_) {
            const float hold_travel = close_dir * (gripper_hold_pos_ - gripper_hold_contact_pos_);
            const float open_drift = -close_dir * (q7_clamped - gripper_hold_contact_pos_);
            if (open_drift > kHoldRegraspOpenTravel && hold_travel < kHoldMaxExtraCloseTravel) {
                gripper_hold_pos_ = ClampGripperPos(gripper_hold_pos_ + close_dir * kHoldCloseReferenceRate * dt);
            }
            const float limited_hold_travel = Clampf(close_dir * (gripper_hold_pos_ - gripper_hold_contact_pos_), 0.0f, kHoldMaxExtraCloseTravel);
            gripper_hold_pos_ = ClampGripperPos(gripper_hold_contact_pos_ + close_dir * limited_hold_travel);
            gripper_cmd_pos_ = gripper_hold_pos_;
            gripper_cmd_vel_ = 0.0f;
            gripper_cmd_kp_ = cp_ptr_->arm_kp(6);
            gripper_cmd_kd_ = kHoldKd;
            const float hold_tff_target = close_dir * gripper_hold_effort_target_;
            const float max_tff_step = kHoldForceRampRate * dt;
            gripper_hold_tff_ += Clampf(hold_tff_target - gripper_hold_tff_, -max_tff_step, max_tff_step);
            gripper_cmd_tff_ = gripper_hold_tff_;
            LimitCommandEffort(gripper_cmd_pos_, gripper_cmd_vel_, gripper_cmd_kp_, gripper_cmd_kd_, gripper_cmd_tff_);
            return;
        }

        float target = raw_target;
        const bool opening_motion = opening_requested && !gripper_open_stall_ && close_dir * (target - q7_clamped) < -kHoldReleaseMargin;
        if (!opening_motion) {
            gripper_open_stall_candidate_time_ = 0.0f;
            gripper_open_progress_pos_ = q7_clamped;
        } else {
            const float open_progress = -close_dir * (q7_clamped - gripper_open_progress_pos_);
            if (open_progress >= kOpenProgressEpsilon) {
                gripper_open_progress_pos_ = q7_clamped;
                gripper_open_stall_candidate_time_ = 0.0f;
            } else if (filtered_tau_magnitude > kOpenStallTauThreshold) {
                gripper_open_stall_candidate_time_ += dt;
            } else {
                gripper_open_stall_candidate_time_ = 0.0f;
            }
        }

        if (!gripper_open_stall_ && gripper_open_stall_candidate_time_ >= kOpenStallConfirmTime) {
            gripper_open_stall_ = true;
            gripper_open_stall_pos_ = q7_clamped;
            gripper_open_stall_candidate_time_ = 0.0f;
            target = gripper_open_stall_pos_;
            gripper_cmd_pos_ = gripper_open_stall_pos_;
            gripper_cmd_vel_ = 0.0f;
            std::cout << "[GRIP DATASET] opening made no progress, tau7=" << tau7
                        << ", filtered_abs_tau=" << filtered_tau_magnitude
                        << ", unload at q7=" << gripper_open_stall_pos_ << ".\n";
        }

        if (gripper_open_stall_) {
            if (closing_requested && close_dir * (raw_target - gripper_open_stall_pos_) > kHoldReleaseMargin) {
                gripper_open_stall_ = false;
                gripper_open_stall_candidate_time_ = 0.0f;
                gripper_open_progress_pos_ = q7_clamped;
                target = raw_target;
                std::cout << "[GRIP DATASET] close retry requested, clear open stall.\n";
            } else {
                gripper_cmd_pos_ = gripper_open_stall_pos_;
                gripper_cmd_vel_ = 0.0f;
                gripper_cmd_kp_ = 0.0f;
                gripper_cmd_kd_ = kOpenStallKd;
                gripper_cmd_tff_ = 0.0f;
                return;
            }
        }

        const float previous_cmd_pos = gripper_cmd_pos_;
        const bool target_closing = IsGripperClosing(target, gripper_cmd_pos_);
        const float grip_vel_max = target_closing ? kGripCloseVelMax : kGripOpenVelMax;
        const float max_step = std::max(1.0e-6f, grip_vel_max * dt);
        const float delta = Clampf(target - gripper_cmd_pos_, -max_step, max_step);
        gripper_cmd_pos_ = ClampGripperPos(gripper_cmd_pos_ + delta);
        gripper_cmd_vel_ = Clampf((gripper_cmd_pos_ - previous_cmd_pos) / std::max(dt, 1.0e-3f), -grip_vel_max, grip_vel_max);
        gripper_cmd_kp_ = cp_ptr_->arm_kp(6);
        gripper_cmd_kd_ = cp_ptr_->arm_kd(6);
        gripper_cmd_tff_ = IsGripperClosing(gripper_cmd_pos_, q7_clamped) ? close_dir * kGripTffClose : 0.0f;
        gripper_cmd_tff_ = Clampf(gripper_cmd_tff_, -kGripTffMax, kGripTffMax);
        LimitCommandEffort(gripper_cmd_pos_, gripper_cmd_vel_, gripper_cmd_kp_, gripper_cmd_kd_, gripper_cmd_tff_);
    }
    void HandleAtomicActionKind(
        const drdds::msg::StdMsgInt32* msg) {
        if (msg == nullptr) return;
        if (msg->value() == 100 && !long_task_loop_enabled_) {
            std::cout << "[ATOMIC] ignore code=100 because --long-task-loop is OFF\n";
            return;
        }
        if (!IsSupportedAtomicActionCode(msg->value())) {
            std::cout << "[ATOMIC] ignore non-deployment action code="
                        << msg->value() << "\n";
            return;
        }
        if (!atomic_task_accept_enabled_.load()) {
            if (msg->value() == 100 && long_task_loop_enabled_) {
                if (!long_task_start_latched_.exchange(true)) {
                std::cout << "[LONG TASK] code=100 latched; waiting for READY gates\n";
                }
            }
            return;
        }
        std::lock_guard<std::mutex> lock(atomic_action_mutex_);
        atomic_action_inbox_.action_code = msg->value();
        ++atomic_action_inbox_.action_generation;
        atomic_action_inbox_.has_action = true;
    }
    void ResetAtomicSkillScheduler(bool publish_ready) {
        atomic_task_accept_enabled_.store(false);
        const bool start_long_task = long_task_loop_enabled_ && long_task_start_latched_.exchange(false);
        {
            std::lock_guard<std::mutex> lock(atomic_action_mutex_);
            atomic_action_inbox_ = AtomicActionInbox{};
            if (start_long_task) {
                atomic_action_inbox_.action_code = 100;
                atomic_action_inbox_.action_generation = 1;
                atomic_action_inbox_.has_action = true;
            }
        }
        active_atomic_action_code_ = 0;
        atomic_task_active_ = false;
        atomic_task_manual_triggered_ = false;
        long_task_manual_recovery_ = false;
        openpi_breaker_contact_enabled_ = true;
        atomic_service_request_ms_ = 0.0;
        atomic_skill_state_ = AtomicSkillState::kWaitingInput;
        atomic_task_accept_enabled_.store(true);
        if (publish_ready) PublishAtomicExecutorState(AtomicExecutorState::kReady);
        if (start_long_task) {
            std::cout << "[LONG TASK] latched code=100 released into READY scheduler\n";
        }
    }
    bool BeginAtomicAction(int32_t code, bool manual_triggered) {
        if (!IsSupportedAtomicActionCode(code) || atomic_task_active_ || openpi_burst_state_ != OpenPiBurstState::kIdle) {
            return false;
        }
        if (code == 100 && (!long_task_loop_enabled_ || manual_triggered)) {
            return false;
        }
        long_task_post_auto_home_reset_available_ = false;
        active_atomic_action_code_ = code;
        atomic_task_active_ = true;
        atomic_task_manual_triggered_ = manual_triggered;
        openpi_breaker_contact_enabled_ = code == 62;
        atomic_task_accept_enabled_.store(false);
        atomic_skill_state_ = AtomicSkillState::kWaitingServiceReady;
        RequestAtomicInferenceService();
        return atomic_skill_state_ != AtomicSkillState::kFault;
    }
    bool TryConsumeAtomicAction() {
        int32_t action_code = 0;
        {
            std::lock_guard<std::mutex> lock(atomic_action_mutex_);
            if (!atomic_action_inbox_.has_action ||
             atomic_action_inbox_.action_generation <= atomic_action_inbox_.consumed_action_generation ||
             atomic_task_active_) {
                return false;
            }
            action_code = atomic_action_inbox_.action_code;
            atomic_action_inbox_.consumed_action_generation = atomic_action_inbox_.action_generation;
            atomic_action_inbox_.has_action = false;
        }
        return BeginAtomicAction(action_code, false);
    }
    void ProcessAtomicSkillScheduler() {
        switch (atomic_skill_state_) {
        case AtomicSkillState::kInitializing:
            return;
        case AtomicSkillState::kWaitingInput:
            if (openpi_burst_state_ == OpenPiBurstState::kIdle) {
                TryConsumeAtomicAction();
            }
            return;
        case AtomicSkillState::kWaitingServiceReady: {
            if (AtomicMonotonicMs() - atomic_service_request_ms_ > atomic_service_ready_timeout_ms_) {
                std::cout << "[ATOMIC] service ready timeout code="
                            << active_atomic_action_code_ << "\n";
                atomic_skill_state_ = AtomicSkillState::kFault;
                PublishAtomicExecutorState(AtomicExecutorState::kFailed);
                return;
            }
            const bool bridge_selected = openpi_bridge_ && openpi_bridge_->IsAtomicActionSelected(PolicyActionCode());
            // The inference PC has no ROS2. Bridge selection is published only after
            // its TCP manager has started/probed the matching policy service.
            if (!bridge_selected) return;
            if (active_atomic_action_code_ == 100 && long_task_detector_enabled_) {
            if (!long_task_detector_bridge_ || !long_task_detector_bridge_->ready() ||
             !long_task_detector_bridge_->GetStageTimeouts( long_task_stage_timeouts_s_)) {
                return;
            }
            }
            if (!StartOpenPiBurst()) {
                atomic_skill_state_ = AtomicSkillState::kFault;
                PublishAtomicExecutorState(AtomicExecutorState::kFailed);
                return;
            }
            atomic_skill_state_ = AtomicSkillState::kRunningVla;
            PublishAtomicExecutorState(AtomicExecutorState::kRunning);
            return;
        }
        case AtomicSkillState::kRunningVla: {
            const AtomicSkillOutcome outcome = EvaluateAtomicSkillTermination();
            if (outcome == AtomicSkillOutcome::kSuccess) {
                FinishOpenPiBurst("atomic_skill_success");
            } else if (outcome == AtomicSkillOutcome::kFailed) {
                FinishOpenPiBurst("atomic_skill_failed");
            } else if (outcome == AtomicSkillOutcome::kAborted) {
                FinishOpenPiBurst("atomic_skill_aborted");
            }
            return;
        }
        case AtomicSkillState::kAwaitingRecovery:
        case AtomicSkillState::kFault:
            return;
        }
    }
    void PublishAtomicExecutorState(AtomicExecutorState state) {
        const int32_t value = static_cast<int32_t>(state);
        if (value == atomic_last_executor_state_) return;
        atomic_last_executor_state_ = value;
        if (atomic_executor_state_pub_ == nullptr || atomic_executor_state_pub_->data_ == nullptr) {
            std::cout << "[ATOMIC] executor-state publisher unavailable, state=" << value << "\n";
            return;
        }
        atomic_executor_state_pub_->data_->value(value);
        atomic_executor_state_pub_->Write();
        std::cout << "[ATOMIC] executor_state=" << value << "\n";
    }
    void PublishAtomicTaskResult(const std::string& result_bits) {
        if (long_task_timed_loop_enabled_) {
            const int32_t value = result_bits == "1" ? 1 : 0;
            if (!atomic_task_result_int_pub_ || !atomic_task_result_int_pub_->data_) {
                std::cout << "[LONG TASK TIMED] Int32 result publisher unavailable, value=" << value << "\n";
                return;
            }
        atomic_task_result_int_pub_->data_->value(value);
        atomic_task_result_int_pub_->Write();
        std::cout << "[LONG TASK TIMED] published /atomic_task_result=" << value << " (StdMsgInt32) after J2J home\n";
            return;
        }
        if (result_bits != "0000" && result_bits != "1000" && result_bits != "1100" && result_bits != "1110" && result_bits != "1111") {
            std::cout << "[LONG TASK] refuse invalid result bits=" << result_bits << "\n";
            return;
        }
        if (!atomic_task_result_pub_ || !atomic_task_result_pub_->data_) {
            std::cout << "[LONG TASK] result publisher unavailable, bits="
                        << result_bits << "\n";
            return;
        }
        atomic_task_result_pub_->data_->data(result_bits);
        atomic_task_result_pub_->Write();
        std::cout << "[LONG TASK] published /atomic_task_result=\"" << result_bits << "\" after J2J home\n";
    }
    void RequestAtomicInferenceService() {
        const std::string prompt = AtomicActionPrompt(active_atomic_action_code_);
        if (prompt.empty() || !openpi_bridge_) {
            std::cout << "[ATOMIC] cannot request service for code=" << active_atomic_action_code_ << "\n";
            atomic_skill_state_ = AtomicSkillState::kFault;
            PublishAtomicExecutorState(AtomicExecutorState::kFailed);
            return;
        }

        atomic_service_request_ms_ = AtomicMonotonicMs();
        const int32_t policy_code = PolicyActionCode();
        openpi_bridge_->SelectAtomicAction(policy_code, prompt);
        PublishAtomicExecutorState(AtomicExecutorState::kNotReady);
        std::cout << "[ATOMIC] requested code=" << active_atomic_action_code_
                << " policy_code=" << policy_code
                << " name=" << AtomicActionName(active_atomic_action_code_)
                << " prompt=\"" << prompt << "\"\n";
    }
    AtomicSkillOutcome EvaluateAtomicSkillTermination() {
        if (active_atomic_action_code_ != 100) {
            // Preserve the legacy 61/62/63/64 behavior exactly.
            return AtomicSkillOutcome::kRunning;
        }

        if (long_task_timed_loop_enabled_) {
            const double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - openpi_session_start_time_).count();
            if (elapsed_s >= long_task_timeout_s_) {
                long_task_result_bits_ = "1";
                std::cout << "[LONG TASK TIMED] timeout reached elapsed=" << elapsed_s << "s limit=" << long_task_timeout_s_
                        << "s; stopping policy and returning home as success\n";
                return AtomicSkillOutcome::kSuccess;
            }
            return AtomicSkillOutcome::kRunning;
        }

        auto BitsRank = [](const std::string& bits) -> int {
            if (bits == "0000") return 0;
            if (bits == "1000") return 1;
            if (bits == "1100") return 2;
            if (bits == "1110") return 3;
            if (bits == "1111") return 4;
            return -1;
        };

        LongTaskDetectorResult result;
        if (long_task_detector_bridge_ && long_task_detector_bridge_->GetLatestResult(result) &&
            result.request_id > long_task_last_detector_request_id_) {
            long_task_last_detector_request_id_ = result.request_id;
            if (result.valid && result.session_id == openpi_session_id_) {
                long_task_last_detector_probability_ = result.probability;
                long_task_last_detector_threshold_ = result.threshold;
                const int old_rank = BitsRank(long_task_result_bits_);
                const int new_rank = BitsRank(result.result_bits);
                const bool monotonic_bits = new_rank >= old_rank && old_rank >= 0;
                const bool stage_valid = result.active_stage_index >= 0 && result.active_stage_index < 4 && result.active_stage_generation > 0;
                const bool terminal_consistent = (!result.task_complete || (result.terminal && result.result_bits == "1111")) &&
                                                 (!result.task_failed || result.terminal) && (result.result_bits != "1111" || result.task_complete);
                if (monotonic_bits && stage_valid && terminal_consistent) {
                    if (result.result_bits != long_task_result_bits_) {
                        long_task_result_bits_ = result.result_bits;
                        std::cout << "[LONG TASK] progress=" << long_task_result_bits_
                                << " evaluated_stage=" << result.evaluated_stage_index
                                << " p=" << result.probability
                                << " threshold=" << result.threshold << "\n";
                    }
                    if (result.active_stage_index != long_task_active_stage_index_ || result.active_stage_generation != long_task_active_stage_generation_) {
                        if (result.active_stage_index >= long_task_active_stage_index_) {
                        long_task_active_stage_index_ = result.active_stage_index;
                        long_task_active_stage_generation_ = result.active_stage_generation;
                        long_task_stage_started_ms_ = AtomicMonotonicMs();
                        std::cout << "[LONG TASK] detector stage="
                                    << long_task_active_stage_index_
                                    << " generation="
                                    << long_task_active_stage_generation_
                                    << " timeout="
                                    << long_task_stage_timeouts_s_[
                                        static_cast<size_t>(long_task_active_stage_index_)]
                                    << "s\n";
                        }
                    }
                    if (result.terminal && result.task_complete && result.result_bits == "1111") {
                        return AtomicSkillOutcome::kSuccess;
                    }
                    if (result.terminal && result.task_failed) {
                        std::cout << "[LONG TASK] detector failure=" << result.failure_reason << " bits=" << long_task_result_bits_ << "\n";
                        return AtomicSkillOutcome::kFailed;
                    }
                }
            }
        }

        if (long_task_stage_started_ms_ > 0.0 && long_task_active_stage_index_ >= 0 && long_task_active_stage_index_ < 4) {
            const double elapsed_s = (AtomicMonotonicMs() - long_task_stage_started_ms_) / 1000.0;
            const double timeout_s = long_task_stage_timeouts_s_[static_cast<size_t>(long_task_active_stage_index_)];
            if (elapsed_s >= timeout_s) {
                std::cout << "[LONG TASK] local watchdog timeout stage="
                        << long_task_active_stage_index_ << " elapsed="
                        << elapsed_s << "s timeout=" << timeout_s
                        << "s bits=" << long_task_result_bits_ << "\n";
                return AtomicSkillOutcome::kFailed;
            }
        }
        return AtomicSkillOutcome::kRunning;
    }
    int32_t PolicyActionCode() const {
        return active_atomic_action_code_ == 100 ? manual_openpi_action_code_ : active_atomic_action_code_;
    }
    static bool IsSupportedAtomicActionCode(int32_t code) {
        return code == 61 || code == 62 || code == 63 || code == 64 || code == 100;
    }
    static const char* AtomicActionName(int32_t code) {
        switch (code) {
        case 61: return "press_button";
        case 62: return "flip_breaker";
        case 63: return "rotate_knob_1";
        case 64: return "rotate_knob_2";
        case 100: return "long_task_four_stage";
        default: return "unsupported";
        }
    }
    static std::string AtomicActionPrompt(int32_t code) {
        switch (code) {
        case 61:
            return GetEnvString("OPENPI_PROMPT_61", "Press the button.");
        case 62:
            return GetEnvString("OPENPI_PROMPT_62", "Turn on the circuit breaker.");
        case 63:
            return GetEnvString("OPENPI_PROMPT_63", "Rotate knob 1.");
        case 64:
            return GetEnvString("OPENPI_PROMPT_64", "Rotate knob 2.");
        case 100:
            return GetEnvString(
                "OPENPI_PROMPT_100",
                GetEnvString("OPENPI_PROMPT_64", GetEnvString("OPENPI_PROMPT", "long task")));
        default:
            return {};
        }
    }
    bool StartOpenPiBurst() {
        if (openpi_burst_state_ == OpenPiBurstState::kRunning || !openpi_bridge_) {
            return false;
        }
        openpi_burst_state_ = OpenPiBurstState::kRunning;
        ResetOpenPiTimedPlan();
        openpi_obs_decim_counter_ = 0;
        openpi_burst_steps_done_ = 0;
        openpi_session_id_ = 0;
        openpi_last_consumed_request_id_ = 0;
        openpi_active_request_id_ = 0;
        openpi_chunk_request_id_ = 0;
        openpi_action_chunk_.clear();
        openpi_base_action_chunk_.clear();
        openpi_action_chunk_index_ = 0;
        openpi_active_start_index_ = 0;
        openpi_active_steps_executed_ = 0;
        openpi_pending_action_ = OpenPiBridgeAction{};
        openpi_pending_action_valid_ = false;
        openpi_request_needed_ = true;
        openpi_roundtrip_history_ms_.clear();
        openpi_smoothed_policy_q_valid_ = false;
        openpi_previous_command_q_ = joint_pos_.segment(0, 6);
        openpi_previous_command_v_.setZero();
        openpi_previous_command_valid_ = false;
        openpi_last_chunk_step_time_ = std::chrono::steady_clock::now();
        openpi_burst_last_progress_time_ = openpi_last_chunk_step_time_;
        openpi_session_start_time_ = openpi_last_chunk_step_time_;
        ResetGripperStateFromFeedback();
        // Seed the fixed-rate history immediately.  Until two historical instants
        // exist, request construction repeats this first measured state, matching
        // the dataset's episode-start padding.
        UpdateTask3History2State();
        ResetOpenPiArmExecutionState(joint_pos_.segment(0, 6), joint_vel_.segment(0, 6), arm_ptr_->GetTorPlan());
        openpi_session_id_ = openpi_bridge_->BeginSession();
        if (openpi_session_id_ == 0) {
            openpi_burst_state_ = OpenPiBurstState::kIdle;
            return false;
        }
        if (active_atomic_action_code_ == 100) {
            long_task_active_stage_index_ = 0;
            long_task_active_stage_generation_ = 0;
            long_task_last_detector_request_id_ = 0;
            long_task_last_detector_probability_ = std::numeric_limits<double>::quiet_NaN();
            long_task_last_detector_threshold_ = std::numeric_limits<double>::quiet_NaN();
            long_task_stage_started_ms_ = AtomicMonotonicMs();
            long_task_result_bits_ = "0000";
            long_task_result_pending_ = false;
            long_task_terminal_success_ = false;
            if (long_task_detector_enabled_) {
                if (!long_task_detector_bridge_ || !long_task_detector_bridge_->BeginSession(openpi_session_id_)) {
                    openpi_bridge_->EndSession("long_task_detector_not_ready");
                    openpi_session_id_ = 0;
                    openpi_burst_state_ = OpenPiBurstState::kIdle;
                    return false;
                }
                std::cout << "[LONG TASK] code=100 accepted; motion starts with "
                            "open-door detector active, timeouts="
                        << long_task_stage_timeouts_s_[0] << ","
                        << long_task_stage_timeouts_s_[1] << ","
                        << long_task_stage_timeouts_s_[2] << ","
                        << long_task_stage_timeouts_s_[3] << "s\n";
            } else {
                std::cout << "[LONG TASK TIMED] code=100 accepted; detector=OFF, "
                            "wall-clock timeout="
                        << long_task_timeout_s_
                        << "s, result=1 (StdMsgInt32) after automatic J2J recovery\n";
            }
        }
        std::cout << "\n" << kOpenPiTag << " " << kOpenPiOk
                << (openpi_continuous_mode_ ? "START continuous OpenPI replay" : "START P2-B burst")
                << kOpenPiReset
                << " steps="
                << (openpi_continuous_mode_ ? "continuous" : std::to_string(openpi_burst_steps_target_))
                << " execute_env=" << ((openpi_bridge_ && openpi_bridge_->execute_enabled()) ? "ON" : "OFF")
                << " base_execute=" << (openpi_base_execute_enabled_ ? "ON" : "OFF")
                << " session=" << openpi_session_id_
                << " atomic_action=" << active_atomic_action_code_
                << " trigger=" << (atomic_task_manual_triggered_ ? "manual_v" : "topic")
                << " exec_window=" << openpi_exec_min_steps_ << "-"
                << openpi_exec_target_steps_ << "-" << openpi_exec_max_steps_
                << " timed_queue(lead,commit,handoff,startup,tail,rtc)="
                << openpi_request_lead_steps_ << "," << openpi_commit_steps_ << ","
                << openpi_handoff_blend_steps_ << "," << openpi_startup_blend_steps_ << ","
                << openpi_fallback_tail_steps_ << "," << openpi_rtc_prefix_steps_
                << " operator_confirmed=" << (openpi_p2b_operator_confirmed_ ? "YES" : "NO")
                << " gripper_initial="
                << (openpi_last_policy_gripper_ >= 0.5f ? "OPEN" : "CLOSED")
                << " startup_phase=INFERENCE"
                << " temporal_completion_history="
                << (openpi_temporal_completion_history_ ? "ON" : "OFF")
                << " task3_history2_state="
                << (openpi_task3_history2_state_ ? "ON" : "OFF")
                << "\n";
        return true;
    }
    void GetProprioceptiveData() {
        run_time_ = ri_ptr_->GetInterfaceTimeStamp();
        joint_pos_ = ri_ptr_->GetJointPosition();
        joint_vel_ = ri_ptr_->GetJointVelocity();
        joint_tau_ = ri_ptr_->GetJointTorque();
    }
    void RecordProprioceptiveData() {
        state_enter_time_ = run_time_;
        joint_pos_init_ = joint_pos_;
        joint_vel_init_ = joint_vel_;
    }
    void MaybeStartOpenPiBurst() {
        const uint32_t seq = uc_ptr_->GetUserCommand()->policy_replay_toggle_seq;
        if (seq == last_policy_replay_toggle_seq_) return;
        last_policy_replay_toggle_seq_ = seq;

        if (atomic_task_active_) {
            if (!atomic_task_manual_triggered_) {
                const bool topic_long_task = long_task_loop_enabled_ && active_atomic_action_code_ == 100;
                if (topic_long_task && openpi_burst_state_ == OpenPiBurstState::kRunning) {
                    // Safety stop for an OOD pose: end inference/detection immediately,
                    // then keep commanding the measured pose until D requests recovery.
                    FinishOpenPiBurst("manual_hold");
                    std::cout << "[LONG TASK] V safety hold active; press D for J2J recovery\n";
                } else if (topic_long_task && long_task_result_pending_ && !homing_) {
                    std::cout << "[LONG TASK] already holding; press D for J2J recovery\n";
                } else {
                    std::cout << "[ATOMIC] ignore v while a topic-triggered task owns the policy\n";
                }
                return;
            }
            if (openpi_burst_state_ == OpenPiBurstState::kRunning) {
                FinishOpenPiBurst("manual_stop");
            } else {
                if (openpi_bridge_) openpi_bridge_->PauseRequests("manual_service_wait_cancelled");
                PublishAtomicExecutorState(AtomicExecutorState::kAborted);
                ResetAtomicSkillScheduler(true);
                std::cout << "[ATOMIC] cancelled manual-v service request\n";
            }
            return;
        }

        if (openpi_burst_state_ == OpenPiBurstState::kRunning) {
            FinishOpenPiBurst("manual_stop");
            return;
        }

        if (atomic_skill_state_ != AtomicSkillState::kWaitingInput) {
            std::cout << "[ATOMIC] manual-v request rejected: executor is not READY\n";
            return;
        }
        if (BeginAtomicAction(manual_openpi_action_code_, true)) {
            std::cout << "[ATOMIC] manual-v requested code=" << manual_openpi_action_code_
                        << " name=" << AtomicActionName(manual_openpi_action_code_) << "\n";
        }
    }
    void FinishOpenPiBurst(const std::string& reason) {
        if (openpi_burst_state_ == OpenPiBurstState::kIdle) return;
        const bool finishing_long_task = long_task_loop_enabled_ && active_atomic_action_code_ == 100;
        const bool manual_stop_returns_ready = atomic_task_manual_triggered_ && reason == "manual_stop";
        openpi_burst_state_ = OpenPiBurstState::kIdle;
        if (finishing_long_task && long_task_detector_bridge_) {
            long_task_detector_bridge_->EndSession(reason.empty() ? "long_task_finished" : reason);
        }
        if (openpi_bridge_) {
            openpi_bridge_->EndSession(reason.empty() ? "p2b_burst_finished" : reason);
        }
        openpi_session_id_ = 0;
        openpi_request_needed_ = false;
        openpi_pending_action_ = OpenPiBridgeAction{};
        openpi_pending_action_valid_ = false;
        openpi_chunk_request_id_ = 0;
        openpi_action_chunk_.clear();
        openpi_base_action_chunk_.clear();
        openpi_action_chunk_index_ = 0;
        openpi_active_start_index_ = 0;
        openpi_active_steps_executed_ = 0;
        openpi_smoothed_policy_q_valid_ = false;
        openpi_previous_command_valid_ = false;
        openpi_previous_command_v_.setZero();
        ResetOpenPiTimedPlan();
        ApplyOpenPiBaseCommand({{0.0f, 0.0f, 0.0f}}, false);
        if (teleop_ptr_) teleop_ptr_->UpdateCurrent(joint_pos_.segment(0, 6));
        ResetGripperStateFromFeedback();
        if (atomic_task_active_) {
            atomic_task_accept_enabled_.store(false);
            atomic_skill_state_ = AtomicSkillState::kAwaitingRecovery;
            if (finishing_long_task) {
                const bool manual_hold = reason == "manual_hold";
                const bool manual_recovery = reason == "manual_recovery_requested";
                long_task_terminal_success_ = reason == "atomic_skill_success" && ((long_task_timed_loop_enabled_ && long_task_result_bits_ == "1") ||
                                                         (long_task_detector_enabled_ && long_task_result_bits_ == "1111"));
                if (long_task_terminal_success_) {
                    long_task_result_bits_ = long_task_timed_loop_enabled_ ? "1" : "1111";
                }
                long_task_result_pending_ = true;
                if (manual_hold) {
                    long_task_manual_recovery_ = false;
                    homing_ = false;
                    std::cout << "[LONG TASK] action stopped; holding current pose before "
                                "manual D recovery, bits=" << long_task_result_bits_ << "\n";
                } else {
                    long_task_manual_recovery_ = manual_recovery;
                    homing_ = true;
                    homing_enter_time_ = std::chrono::steady_clock::now();
                    homing_start_pos_ = joint_pos_;
                    std::cout << "[LONG TASK] action stopped; hold+J2J home starts before "
                                "final result, bits="
                                << long_task_result_bits_
                                << " success="
                                << (long_task_terminal_success_ ? "YES" : "NO") << "\n";
                }
            } else if (reason == "atomic_skill_success") {
                PublishAtomicExecutorState(AtomicExecutorState::kSuccess);
            } else if (reason == "atomic_skill_aborted" || reason == "manual_stop" ||
                        reason == "homing_requested" || reason == "robot_reset" || reason == "control_cycle_stall") {
                PublishAtomicExecutorState(AtomicExecutorState::kAborted);
            } else {
                // Chunk exhaustion is not task success. Codes 61-64 intentionally have no
                // skill-specific success detector until one is selected and calibrated.
                PublishAtomicExecutorState(AtomicExecutorState::kFailed);
                if (reason == "complete" || reason == "session_limit") {
                    std::cout << "[ATOMIC] action stream ended without a termination detector; "
                                "result=FAILED_UNVERIFIED\n";
                }
            }
        }
        std::cout << "\n" << kOpenPiTag << " "
                << (reason == "complete" || reason.empty() ? kOpenPiOk : kOpenPiErr)
                << (openpi_continuous_mode_ ? "END continuous OpenPI replay" : "END P2-B burst")
                << kOpenPiReset << " reason="
                << (reason.empty() ? "finished" : reason)
                << " steps=" << openpi_burst_steps_done_ << "/"
                << (openpi_continuous_mode_ ? "continuous" : std::to_string(openpi_burst_steps_target_))
                << ", holding current position.\n";
        if (manual_stop_returns_ready) {
            ResetAtomicSkillScheduler(true);
        }
    }
    void MaybeCapturePolicyImages() {
        const uint32_t seq = uc_ptr_->GetUserCommand()->policy_capture_seq;
        if (seq == last_policy_capture_seq_) return;
        last_policy_capture_seq_ = seq;

        if (openpi_camera_source_ == "ros2") {
            std::cout << "[CAPTURE] images are owned by openpi_ws_bridge.py in ROS2 camera mode; "
                        "use ros2 image_view or ros2 bag to inspect/capture them\n";
            return;
        }

        if (!collector_ptr_) {
            std::cout << "[CAPTURE] collector not ready\n";
            return;
        }

        utils::PolicyObservationSnapshot snapshot;
        const bool require_front = openpi_camera_mode_ == "triple";
        if (!collector_ptr_->GetLatestPolicyObservation(snapshot, require_front, false)) {
            std::cout << "[CAPTURE] failed: " << snapshot.fallback_reason << "\n";
            return;
        }
        if (snapshot.image_width <= 0 || snapshot.image_height <= 0) {
            std::cout << "[CAPTURE] failed: invalid image size\n";
            return;
        }

        const size_t expected = static_cast<size_t>(snapshot.image_width) *
                                static_cast<size_t>(snapshot.image_height) * 3;
        if (snapshot.rgb.size() != expected || snapshot.global_rgb.size() != expected ||
            (require_front && snapshot.front_rgb.size() != expected)) {
            std::cout << "[CAPTURE] failed: image buffer size mismatch"
                        << " wrist=" << snapshot.rgb.size()
                        << " global=" << snapshot.global_rgb.size()
                        << " front=" << snapshot.front_rgb.size()
                        << " expected=" << expected << "\n";
            return;
        }

        const auto repo_root = std::filesystem::current_path().filename() == "build"
                                ? std::filesystem::current_path().parent_path()
                                : std::filesystem::current_path();
        const auto out_dir = repo_root / "camera_captures" / "test_state";
        std::error_code ec;
        std::filesystem::create_directories(out_dir, ec);
        if (ec) {
            std::cout << "[CAPTURE] failed to create dir: " << out_dir
                        << " error=" << ec.message() << "\n";
            return;
        }

        const std::string stem = CaptureTimestampForPath() + "_seq_" + std::to_string(seq);
        const auto wrist_path = out_dir / (stem + "_wrist.jpg");
        const auto global_path = out_dir / (stem + "_global.jpg");
        const auto front_path = out_dir / (stem + "_front.jpg");

        cv::Mat wrist_rgb(snapshot.image_height, snapshot.image_width, CV_8UC3, const_cast<uint8_t*>(snapshot.rgb.data()));
        cv::Mat global_rgb(snapshot.image_height, snapshot.image_width, CV_8UC3, const_cast<uint8_t*>(snapshot.global_rgb.data()));
        cv::Mat wrist_bgr;
        cv::Mat global_bgr;
        cv::Mat front_bgr;
        cv::cvtColor(wrist_rgb, wrist_bgr, cv::COLOR_RGB2BGR);
        cv::cvtColor(global_rgb, global_bgr, cv::COLOR_RGB2BGR);
        if (require_front) {
            cv::Mat front_rgb(snapshot.image_height, snapshot.image_width, CV_8UC3, const_cast<uint8_t*>(snapshot.front_rgb.data()));
            cv::cvtColor(front_rgb, front_bgr, cv::COLOR_RGB2BGR);
        }

        const bool ok_wrist = cv::imwrite(wrist_path.string(), wrist_bgr);
        const bool ok_global = cv::imwrite(global_path.string(), global_bgr);
        const bool ok_front = !require_front || cv::imwrite(front_path.string(), front_bgr);
        if (!ok_wrist || !ok_global || !ok_front) {
            std::cout << "[CAPTURE] failed to write images"
                        << " wrist_ok=" << ok_wrist
                        << " global_ok=" << ok_global
                        << " front_ok=" << ok_front << "\n";
            return;
        }

        std::cout << "[CAPTURE] saved wrist=" << wrist_path << " global=" << global_path;
        if (require_front) std::cout << " front=" << front_path;
        std::cout << " ts=" << snapshot.rgb_ts_ms << "\n";
    }
    void UpdateTask3History2State() {
        if (!openpi_task3_history2_state_ || openpi_burst_state_ != OpenPiBurstState::kRunning || joint_pos_.rows() < 7) {
            return;
        }

        constexpr auto kPeriod = std::chrono::microseconds(66667);
        const auto now = std::chrono::steady_clock::now();
        if (!openpi_task3_history2_state_history_.empty() && now < openpi_task3_history2_next_sample_time_) {
            return;
        }

        Task3History2StateSample sample;
        sample.monotonic_ms = std::chrono::duration<double, std::milli>(now.time_since_epoch()).count();
        for (int i = 0; i < 6; ++i) {
            sample.arm_gripper[i] = joint_pos_(i);
        }
        sample.arm_gripper[6] = NormalizePolicyGripper(joint_pos_(6));
        openpi_task3_history2_state_history_.push_back(sample);
        while (openpi_task3_history2_state_history_.size() > 16) {
            openpi_task3_history2_state_history_.pop_front();
        }

        // Never fabricate catch-up samples after a delayed control iteration.  One
        // real feedback sample is recorded and the fixed-rate deadline is advanced.
        if (openpi_task3_history2_next_sample_time_.time_since_epoch().count() == 0 || now > openpi_task3_history2_next_sample_time_ + kPeriod) {
            openpi_task3_history2_next_sample_time_ = now + kPeriod;
        } else {
            openpi_task3_history2_next_sample_time_ += kPeriod;
        }
    }
    void PopulateTask3History2State(OpenPiBridgeObservation& obs) const {
        if (!openpi_task3_history2_state_) return;
        obs.task3_history2_state_enabled = true;

        std::array<float, 7> current = obs.arm_gripper;
        if (openpi_task3_history2_state_history_.empty()) {
            obs.arm_gripper_state_history[0] = current;
            obs.arm_gripper_state_history[1] = current;
            obs.arm_gripper_state_history_age_ms = {{0.0, 0.0}};
            return;
        }

        constexpr double kPeriodMs = 1000.0 / 15.0;
        const double now_ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now().time_since_epoch())
                                .count();
        for (size_t slot = 0; slot < 2; ++slot) {
            const double target_ms = now_ms - kPeriodMs * static_cast<double>(slot + 1);
            const Task3History2StateSample* nearest = &openpi_task3_history2_state_history_.front();
            double nearest_error = std::fabs(nearest->monotonic_ms - target_ms);
            for (const auto& sample : openpi_task3_history2_state_history_) {
                const double error = std::fabs(sample.monotonic_ms - target_ms);
                if (error < nearest_error) {
                    nearest = &sample;
                    nearest_error = error;
                }
            }
            obs.arm_gripper_state_history[slot] = nearest->arm_gripper;
            obs.arm_gripper_state_history_age_ms[slot] = std::max(0.0, now_ms - nearest->monotonic_ms);
        }
    }
    void UpdateOpenPiObservation() {
        if (!openpi_bridge_ || !collector_ptr_ || joint_pos_.rows() < 7) return;
        if ((++openpi_obs_decim_counter_ % 20) != 0) return;

        utils::PolicyObservationSnapshot snapshot;
        const bool require_front = openpi_camera_mode_ == "triple";
        if (!collector_ptr_->GetLatestPolicyObservation(snapshot, require_front, openpi_require_leg_state_)) {
            openpi_bridge_->ReportObservationUnavailable(snapshot.fallback_reason);
            return;
        }

        if (openpi_camera_source_ == "sdk") {
            const size_t expected = static_cast<size_t>(snapshot.image_width) * static_cast<size_t>(snapshot.image_height) * 3;
            if (snapshot.rgb.size() != expected || snapshot.global_rgb.size() != expected || (require_front && snapshot.front_rgb.size() != expected)) {
                openpi_bridge_->ReportObservationUnavailable("image_buffer_size_mismatch");
                return;
            }
        }

        OpenPiBridgeObservation obs;
        obs.obs_timestamp_ms = snapshot.rgb_ts_ms;
        obs.image_width = snapshot.image_width;
        obs.image_height = snapshot.image_height;
        obs.rgb = std::move(snapshot.rgb);
        obs.global_rgb = std::move(snapshot.global_rgb);
        obs.front_rgb = std::move(snapshot.front_rgb);
        obs.arm_gripper.fill(0.0f);
        for (int i = 0; i < 6; ++i) obs.arm_gripper[i] = joint_pos_(i);
        obs.arm_gripper[6] = NormalizePolicyGripper(joint_pos_(6));
        obs.wheel_leg_joints = snapshot.wheel_leg_joints;
        for (int i = 0; i < 6; ++i) obs.arm_torque[i] = joint_tau_(i);
        PopulateTask3History2State(obs);
        obs.obs_control_tick = openpi_policy_tick_;
        // The streaming Completion Head consumes the action actually being executed
        // at this tick. Before the first policy chunk, fall back to measured pose
        // (zero-motion); convert the measured gripper from client 1=open to the
        // training convention 0=open.
        obs.executed_action = obs.arm_gripper;
        obs.executed_action[6] = 1.0f - std::clamp(obs.arm_gripper[6], 0.0f, 1.0f);
        const auto executed_action_it = openpi_timed_actions_.find(obs.obs_control_tick);
        if (executed_action_it != openpi_timed_actions_.end()) {
            obs.executed_action = executed_action_it->second.arm_gripper;
        }
        obs.temporal_completion_history_enabled = openpi_temporal_completion_history_;
        if (openpi_temporal_completion_history_) {
            OpenPiTemporalHistorySample current_history;
            current_history.obs_timestamp_ms = obs.obs_timestamp_ms;
            current_history.obs_control_tick = obs.obs_control_tick;
            current_history.arm_gripper = obs.arm_gripper;
            current_history.wheel_leg_joints = obs.wheel_leg_joints;
            current_history.arm_torque = obs.arm_torque;
            // Update, rather than append, repeated 1 kHz snapshots belonging to the
            // same 15 Hz policy tick.  The request carries exactly t-4, t-2 and t.
            openpi_temporal_state_history_[obs.obs_control_tick] = current_history;
            while (!openpi_temporal_state_history_.empty() && openpi_temporal_state_history_.begin()->first < obs.obs_control_tick - 8) {
                openpi_temporal_state_history_.erase(openpi_temporal_state_history_.begin());
            }
            constexpr std::array<int64_t, 3> kHistoryOffsets{{-4, -2, 0}};
            for (const int64_t offset : kHistoryOffsets) {
                const auto it = openpi_temporal_state_history_.find(obs.obs_control_tick + offset);
                if (it != openpi_temporal_state_history_.end()) {
                    obs.temporal_history.push_back(it->second);
                }
            }
        }
        obs.rtc_enabled = openpi_rtc_prefix_steps_ > 0;
        obs.rtc_committed_actions.clear();
        for (int step = 0; step < openpi_rtc_prefix_steps_; ++step) {
            const auto it = openpi_timed_actions_.find(openpi_policy_tick_ + step);
            if (it == openpi_timed_actions_.end()) break;
            obs.rtc_committed_actions.push_back(it->second.model);
        }
        if (active_atomic_action_code_ == 100 && long_task_detector_bridge_) {
            // Separate worker/process/websocket: this only snapshots state and never
            // waits for port 8010 on the robot control thread.
            long_task_detector_bridge_->UpdateObservation(obs);
        }
        openpi_bridge_->UpdateObservation(std::move(obs));
        if (openpi_request_needed_) {
            openpi_request_needed_ = false;
            openpi_request_inflight_ = true;
            openpi_request_start_time_ = std::chrono::steady_clock::now();
            openpi_bridge_->RequestInference();
        }
    }
    bool MergeOpenPiTimedChunk(const OpenPiBridgeAction& action,
                                            const VecXf& current_arm_q) {
        if (action.action_chunk.empty() || action.model_action_chunk.empty()) return false;
        const size_t row_count = std::min(action.action_chunk.size(), action.model_action_chunk.size());
        if (row_count == 0) return false;
        const size_t usable_row_count = openpi_max_source_action_rows_ > 0
                                        ? std::min(row_count, static_cast<size_t>(openpi_max_source_action_rows_))
                                        : row_count;
        if (usable_row_count == 0) return false;

        const int64_t first_allowed_tick = openpi_policy_tick_;
        const int64_t last_allowed_tick = openpi_policy_tick_ + static_cast<int64_t>(openpi_fallback_tail_steps_ - 1);
        size_t first_index = usable_row_count;
        size_t last_index = usable_row_count;
        for (size_t i = 0; i < usable_row_count; ++i) {
            const int64_t target_tick = action.obs_control_tick + static_cast<int64_t>(i);
            if (target_tick < first_allowed_tick) {
                continue;
            }
            if (target_tick > last_allowed_tick) {
                break;
            }
            if (first_index == usable_row_count) {
                first_index = i;
            }
            last_index = i;
        }
        if (first_index == usable_row_count || last_index == usable_row_count) {
            std::cout << kOpenPiTag << " " << kOpenPiWarn << "DROP stale chunk"
                        << kOpenPiReset << " request_id=" << action.request_id
                        << " obs_tick=" << action.obs_control_tick
                        << " now_tick=" << openpi_policy_tick_
                        << " usable_source_rows=0-" << (usable_row_count - 1)
                        << std::endl;
            return false;
        }

        std::string validation_error;
        if (!ValidateOpenPiChunk(action, current_arm_q, first_index, last_index, validation_error)) {
            std::cout << kOpenPiTag << " " << kOpenPiErr << "REJECT unsafe chunk"
                        << kOpenPiReset << " request_id=" << action.request_id
                        << " checked_rows=" << first_index << "-" << last_index
                        << " reason=" << validation_error << std::endl;
            return false;
        }

        const bool queue_was_empty = openpi_timed_actions_.empty();
        if (queue_was_empty) {
            float start_error_max = 0.0f;
            for (int joint = 0; joint < 6; ++joint) {
                start_error_max = std::max(start_error_max, std::abs(action.action_chunk[first_index][joint] - current_arm_q(joint)));
            }
            if (start_error_max > openpi_max_start_joint_error_rad_) {
                std::cout << kOpenPiTag << " " << kOpenPiWarn << "LARGE initial policy offset"
                        << kOpenPiReset << " request_id=" << action.request_id
                        << " first_future_index=" << first_index
                        << " start_error_max=" << start_error_max
                        << " warning_limit=" << openpi_max_start_joint_error_rad_
                        << " hard_limit=" << openpi_max_start_joint_error_hard_rad_
                        << " (accepted inside hard limit; startup blend remains active)"
                        << std::endl;
            }
        }

        const int64_t commit_end_tick = openpi_policy_tick_ + static_cast<int64_t>(openpi_commit_steps_);
        const int64_t blend_end_tick = commit_end_tick + static_cast<int64_t>(openpi_handoff_blend_steps_);
        size_t inserted = 0;
        size_t preserved = 0;
        size_t blended = 0;
        int64_t first_merged_tick = std::numeric_limits<int64_t>::max();
        int64_t last_merged_tick = std::numeric_limits<int64_t>::min();

        for (size_t i = first_index; i < usable_row_count; ++i) {
            const int64_t target_tick = action.obs_control_tick + static_cast<int64_t>(i);
            if (target_tick > last_allowed_tick) break;
            if (target_tick < first_allowed_tick) continue;

            TimedOpenPiAction incoming;
            incoming.request_id = action.request_id;
            incoming.obs_control_tick = action.obs_control_tick;
            incoming.action_index = static_cast<int>(i);
            incoming.arm_gripper = action.action_chunk[i];
            incoming.model = action.model_action_chunk[i];
            incoming.base.fill(0.0f);
            if (i < action.base_action_chunk.size()) incoming.base = action.base_action_chunk[i];

            auto existing = openpi_timed_actions_.find(target_tick);
            if (existing != openpi_timed_actions_.end() && target_tick <= commit_end_tick) {
                ++preserved;
                continue;
            }
            if (existing != openpi_timed_actions_.end() && openpi_handoff_blend_steps_ > 0 && target_tick <= blend_end_tick) {
                float alpha = static_cast<float>(target_tick - commit_end_tick) / static_cast<float>(openpi_handoff_blend_steps_ + 1);
                alpha = std::clamp(alpha, 0.0f, 1.0f);
                alpha = alpha * alpha * (3.0f - 2.0f * alpha);
                for (size_t k = 0; k < incoming.arm_gripper.size(); ++k) {
                    incoming.arm_gripper[k] = (1.0f - alpha) * existing->second.arm_gripper[k] + alpha * incoming.arm_gripper[k];
                }
                for (size_t k = 0; k < incoming.base.size(); ++k) {
                    incoming.base[k] = (1.0f - alpha) * existing->second.base[k] + alpha * incoming.base[k];
                }
                for (size_t k = 0; k < incoming.model.size(); ++k) {
                    incoming.model[k] = (1.0f - alpha) * existing->second.model[k] + alpha * incoming.model[k];
                }
                ++blended;
            }

            openpi_timed_actions_[target_tick] = incoming;
            first_merged_tick = std::min(first_merged_tick, target_tick);
            last_merged_tick = std::max(last_merged_tick, target_tick);
            ++inserted;
        }

        if (inserted == 0 && preserved == 0) return false;
        if (queue_was_empty && openpi_burst_steps_done_ == 0 && inserted > 0) {
            openpi_startup_blend_active_ = true;
            openpi_startup_blend_tick_ = first_merged_tick;
            openpi_switch_from_q_ = current_arm_q;
            openpi_switch_from_gripper_ = NormalizePolicyGripper(joint_pos_(6));
            openpi_switch_from_nav_ = openpi_last_nav_action_;
        }
        ++openpi_burst_steps_done_;

        double observation_age_ms = OpenPiWallClockMs() - action.obs_timestamp_ms;
        if (!std::isfinite(observation_age_ms) || observation_age_ms < 0.0 || observation_age_ms > 10000.0) {
            observation_age_ms = std::max(0.0, action.roundtrip_ms);
        }
        std::cout << kOpenPiTag << " " << kOpenPiOk << "MERGE chunk" << kOpenPiReset
                << " session=" << action.session_id
                << " request_id=" << action.request_id
                << " chunk=" << openpi_burst_steps_done_ << "/"
                << (openpi_continuous_mode_ ? "continuous" :
                    std::to_string(openpi_burst_steps_target_))
                << " obs_tick=" << action.obs_control_tick
                << " now_tick=" << openpi_policy_tick_
                << " merged_tick=" << first_merged_tick << ".." << last_merged_tick
                << " inserted=" << inserted
                << " committed=" << preserved
                << " blended=" << blended
                << " future=" << OpenPiFutureActionCount()
                << " rtc=" << (action.rtc_applied ? "YES" : "NO")
                << " rtc_prefix=" << action.rtc_prefix_len
                << " obs_age=" << observation_age_ms << "ms"
                << " rt=" << action.roundtrip_ms << "ms"
                << " rt_p50=" << OpenPiRoundtripP50Ms() << "ms"
                << " rt_p95=" << OpenPiRoundtripP95Ms() << "ms"
                << " infer=" << action.server_infer_ms << "ms" << std::endl;
        return true;
    }
    bool SampleOpenPiTimedAction(
        float phase,
        std::array<float, 7>& arm_gripper,
        std::array<float, 3>& base) const {
        const auto current = openpi_timed_actions_.find(openpi_policy_tick_);
        if (current == openpi_timed_actions_.end()) return false;
        auto next = openpi_timed_actions_.find(openpi_policy_tick_ + 1);
        if (next == openpi_timed_actions_.end()) next = current;
        const float alpha = std::clamp(phase, 0.0f, 1.0f);
        for (size_t i = 0; i < arm_gripper.size(); ++i) {
            arm_gripper[i] = (1.0f - alpha) * current->second.arm_gripper[i] + alpha * next->second.arm_gripper[i];
        }
        for (size_t i = 0; i < base.size(); ++i) {
            base[i] = (1.0f - alpha) * current->second.base[i] + alpha * next->second.base[i];
        }
        return true;
    }
    size_t OpenPiFutureActionCount() const {
        return static_cast<size_t>(std::distance(openpi_timed_actions_.lower_bound(openpi_policy_tick_), openpi_timed_actions_.end()));
    }
    void RetireOpenPiTimedActions() {
        openpi_timed_actions_.erase(openpi_timed_actions_.begin(), openpi_timed_actions_.lower_bound(openpi_policy_tick_));
    }
    void ResetOpenPiTimedPlan() {
        openpi_timed_actions_.clear();
        openpi_temporal_state_history_.clear();
        openpi_task3_history2_state_history_.clear();
        openpi_task3_history2_next_sample_time_ = {};
        openpi_policy_tick_ = 0;
        openpi_request_inflight_ = false;
        openpi_startup_blend_active_ = false;
        openpi_startup_blend_tick_ = 0;
    }
    bool ActivatePendingOpenPiChunk(const VecXf& current_arm_q, const VecXf& current_arm_v) {
        if (!openpi_pending_action_valid_ || openpi_pending_action_.action_chunk.empty()) return false;

        OpenPiBridgeAction action = std::move(openpi_pending_action_);
        openpi_pending_action_ = OpenPiBridgeAction{};
        openpi_pending_action_valid_ = false;
        if (action.session_id != openpi_session_id_) return false;

        openpi_action_chunk_ = std::move(action.action_chunk);
        openpi_base_action_chunk_ = std::move(action.base_action_chunk);
        if (openpi_base_action_chunk_.size() < openpi_action_chunk_.size()) {
            const std::array<float, 3> zero_base{{0.0f, 0.0f, 0.0f}};
            openpi_base_action_chunk_.resize(openpi_action_chunk_.size(), zero_base);
        }

        double observation_age_ms = OpenPiWallClockMs() - action.obs_timestamp_ms;
        if (!std::isfinite(observation_age_ms) || observation_age_ms < 0.0 || observation_age_ms > 10000.0) {
            observation_age_ms = std::max(0.0, action.roundtrip_ms);
        }
        const int delay_steps = std::max(0, static_cast<int>(std::floor(std::max(0.0, observation_age_ms - openpi_latency_guard_ms_) / openpi_chunk_step_interval_ms_)));
        const size_t nominal_index = std::min(static_cast<size_t>(delay_steps), openpi_action_chunk_.size() - 1);
        size_t best_index = nominal_index;
        float best_cost = std::numeric_limits<float>::infinity();
        if (openpi_chunk_align_to_current_) {
            const size_t begin = nominal_index > static_cast<size_t>(openpi_alignment_search_back_)
                ? nominal_index - static_cast<size_t>(openpi_alignment_search_back_) : 0;
            const size_t end = std::min(openpi_action_chunk_.size() - 1, nominal_index + static_cast<size_t>(openpi_alignment_search_forward_));
            for (size_t idx = begin; idx <= end; ++idx) {
                VecXf chunk_q = VecXf::Zero(6);
                for (int i = 0; i < 6; ++i) chunk_q(i) = openpi_action_chunk_[idx][i];
                const size_t next_idx = std::min(idx + 1, openpi_action_chunk_.size() - 1);
                VecXf next_q = VecXf::Zero(6);
                for (int i = 0; i < 6; ++i) next_q(i) = openpi_action_chunk_[next_idx][i];
                const float step_sec = static_cast<float>(openpi_chunk_step_interval_ms_ / 1000.0);
                const VecXf candidate_v = (next_q - chunk_q) / std::max(step_sec, 1e-3f);

                const size_t after_next_idx = std::min(next_idx + 1, openpi_action_chunk_.size() - 1);
                VecXf after_next_q = VecXf::Zero(6);
                for (int i = 0; i < 6; ++i) after_next_q(i) = openpi_action_chunk_[after_next_idx][i];
                const VecXf next_v = (after_next_q - next_q) / std::max(step_sec, 1e-3f);
                const VecXf candidate_a = (next_v - candidate_v) / std::max(step_sec, 1e-3f);

                const float position_cost = (chunk_q - current_arm_q).squaredNorm();
                const float velocity_cost = openpi_alignment_velocity_weight_ * (candidate_v - current_arm_v).squaredNorm();
                const float acceleration_cost = openpi_alignment_acceleration_weight_ * candidate_a.squaredNorm();
                const float timing_cost = 0.01f * static_cast<float>(
                    idx > nominal_index ? idx - nominal_index : nominal_index - idx);
                const float cost = position_cost + velocity_cost + acceleration_cost + timing_cost;
                if (cost < best_cost) {
                    best_cost = cost;
                    best_index = idx;
                }
            }
        }

        VecXf aligned_q = VecXf::Zero(6);
        VecXf aligned_next_q = VecXf::Zero(6);
        VecXf aligned_after_next_q = VecXf::Zero(6);
        const size_t aligned_next_index = std::min(best_index + 1, openpi_action_chunk_.size() - 1);
        const size_t aligned_after_next_index = std::min(aligned_next_index + 1, openpi_action_chunk_.size() - 1);
        for (int i = 0; i < 6; ++i) {
            aligned_q(i) = openpi_action_chunk_[best_index][i];
            aligned_next_q(i) = openpi_action_chunk_[aligned_next_index][i];
            aligned_after_next_q(i) = openpi_action_chunk_[aligned_after_next_index][i];
        }
        const VecXf aligned_error = aligned_q - current_arm_q;
        const float aligned_error_max = aligned_error.cwiseAbs().maxCoeff();
        const float step_sec = static_cast<float>(openpi_chunk_step_interval_ms_ / 1000.0);
        const VecXf aligned_v = (aligned_next_q - aligned_q) / std::max(step_sec, 1e-3f);
        const VecXf aligned_next_v = (aligned_after_next_q - aligned_next_q) / std::max(step_sec, 1e-3f);
        const VecXf aligned_a = (aligned_next_v - aligned_v) / std::max(step_sec, 1e-3f);
        const float aligned_velocity_error_max = (aligned_v - current_arm_v).cwiseAbs().maxCoeff();
        if (aligned_error_max > openpi_max_start_joint_error_rad_) {
            std::cout << kOpenPiTag << " " << kOpenPiErr << "REJECT chunk"
                        << kOpenPiReset
                        << " request_id=" << action.request_id
                        << " aligned_start=" << best_index
                        << " start_error_max=" << aligned_error_max
                        << " limit=" << openpi_max_start_joint_error_rad_
                        << std::endl;
            ClearActiveOpenPiChunk();
            openpi_request_needed_ = true;
            return false;
        }

        openpi_action_chunk_index_ = best_index;
        openpi_active_start_index_ = best_index;
        openpi_active_steps_executed_ = 0;
        openpi_active_request_id_ = action.request_id;
        openpi_chunk_request_id_ = action.request_id;
        openpi_switch_from_q_ = current_arm_q;
        openpi_switch_from_gripper_ = NormalizePolicyGripper(joint_pos_(6));
        openpi_switch_from_nav_ = openpi_last_nav_action_;
        openpi_smoothed_policy_q_valid_ = false;
        openpi_last_chunk_step_time_ = std::chrono::steady_clock::now();
        openpi_burst_last_progress_time_ = openpi_last_chunk_step_time_;
        ++openpi_burst_steps_done_;

        if (openpi_continuous_mode_ || openpi_burst_steps_done_ < openpi_burst_steps_target_) {
            openpi_request_needed_ = true;
        }

        std::cout << kOpenPiTag << " " << kOpenPiOk << "ACTIVATE chunk"
                << kOpenPiReset
                << " session=" << action.session_id
                << " request_id=" << action.request_id
                << " chunk=" << openpi_burst_steps_done_ << "/"
                << (openpi_continuous_mode_ ? "continuous" : std::to_string(openpi_burst_steps_target_))
                << " len=" << openpi_action_chunk_.size()
                << " obs_age=" << observation_age_ms << "ms"
                << " delay_step=" << delay_steps
                << " aligned_start=" << best_index
                << " start_error_norm=" << aligned_error.norm()
                << " start_error_max=" << aligned_error_max
                << " aligned_v_max=" << aligned_v.cwiseAbs().maxCoeff()
                << " start_v_error_max=" << aligned_velocity_error_max
                << " aligned_a_max=" << aligned_a.cwiseAbs().maxCoeff()
                << " rt=" << action.roundtrip_ms << "ms"
                << " rt_p50=" << OpenPiRoundtripP50Ms() << "ms"
                << " rt_p95=" << OpenPiRoundtripP95Ms() << "ms"
                << " infer=" << action.server_infer_ms << "ms"
                << std::endl;
        return true;
    }
    void ClearActiveOpenPiChunk() {
        openpi_active_request_id_ = 0;
        openpi_chunk_request_id_ = 0;
        openpi_action_chunk_.clear();
        openpi_base_action_chunk_.clear();
        openpi_action_chunk_index_ = 0;
        openpi_active_start_index_ = 0;
        openpi_active_steps_executed_ = 0;
        openpi_smoothed_policy_q_valid_ = false;
        openpi_previous_command_valid_ = false;
        openpi_previous_command_v_.setZero();
        ApplyOpenPiBaseCommand({{0.0f, 0.0f, 0.0f}}, false);
    }
    void ResetOpenPiArmExecutionState(
        const VecXf& current_q,
        const VecXf& current_v,
        const Eigen::Matrix<float, 6, 1>& gravity_torque) {
        openpi_arm_phase_ = OpenPiArmPhase::kFreeSpace;
        openpi_contact_phase_ = false;
        if (current_q.size() >= 6) {
            openpi_q_reference_ = current_q.head(6);
        } else {
            openpi_q_reference_ = VecXf::Zero(6);
        }
        openpi_dq_reference_ = VecXf::Zero(6);
        openpi_contact_goal_q_ = openpi_q_reference_;
        openpi_q_reference_valid_ = false;
        openpi_previous_command_q_ = openpi_q_reference_;
        openpi_previous_command_v_ = VecXf::Zero(6);
        openpi_previous_command_valid_ = false;
        openpi_contact_candidate_elapsed_s_ = 0.0f;
        openpi_tracking_fault_elapsed_s_ = 0.0f;
        openpi_arm_phase_elapsed_s_ = 0.0f;
        openpi_contact_attempt_elapsed_s_ = 0.0f;
        openpi_contact_progress_confirm_elapsed_s_ = 0.0f;
        openpi_contact_force_magnitude_n_ = 0.0f;
        openpi_contact_progress_m_value_ = 0.0f;
        openpi_contact_progress_velocity_m_s_value_ = 0.0f;
        openpi_contact_entry_tcp_.setZero();
        openpi_contact_force_direction_.setZero();
        openpi_contact_assist_torque_.setZero();
        openpi_arm_gain_scale_.fill(1.0f);
        openpi_arm_gain_scale_active_ = false;
        openpi_contact_candidate_joints_.fill(false);
        openpi_arm_abort_requested_ = false;
        openpi_arm_abort_reason_.clear();

        openpi_torque_baseline_valid_ = joint_tau_.size() >= 6;
        for (int i = 0; i < 6; ++i) {
            const float measured = joint_tau_.size() >= 6 && std::isfinite(joint_tau_(i))
                                        ? joint_tau_(i)
                                        : gravity_torque(i);
            const float residual = std::abs(measured - gravity_torque(i));
            openpi_torque_residual_abs_[static_cast<size_t>(i)] = residual;
            openpi_torque_baseline_abs_[static_cast<size_t>(i)] = residual;
        }
        (void)current_v;
    }
    void SetOpenPiArmPhase(OpenPiArmPhase phase,
                                        const std::string& reason) {
        if (phase == openpi_arm_phase_) return;
        const std::string old_name = OpenPiArmPhaseName();
        const OpenPiArmPhase old_phase = openpi_arm_phase_;
        openpi_arm_phase_ = phase;
        openpi_arm_phase_elapsed_s_ = 0.0f;
        openpi_contact_phase_ = phase == OpenPiArmPhase::kContactCandidate ||
                                phase == OpenPiArmPhase::kContactPush ||
                                phase == OpenPiArmPhase::kVerify;

        if (phase == OpenPiArmPhase::kFreeSpace) {
            openpi_contact_candidate_elapsed_s_ = 0.0f;
            openpi_tracking_fault_elapsed_s_ = 0.0f;
            openpi_contact_attempt_elapsed_s_ = 0.0f;
            openpi_contact_progress_confirm_elapsed_s_ = 0.0f;
            openpi_contact_force_magnitude_n_ = 0.0f;
            openpi_contact_assist_torque_.setZero();
            openpi_contact_candidate_joints_.fill(false);
        } else if (phase == OpenPiArmPhase::kContactCandidate) {
            openpi_contact_candidate_elapsed_s_ = 0.0f;
            openpi_contact_progress_confirm_elapsed_s_ = 0.0f;
        if (old_phase == OpenPiArmPhase::kFreeSpace) {
            openpi_contact_attempt_elapsed_s_ = 0.0f;
        }
        } else if (phase == OpenPiArmPhase::kContactPush) {
            openpi_contact_progress_confirm_elapsed_s_ = 0.0f;
            openpi_contact_force_magnitude_n_ = 0.0f;
            openpi_contact_assist_torque_.setZero();
        } else if (phase == OpenPiArmPhase::kAbort) {
            openpi_contact_force_magnitude_n_ = 0.0f;
            openpi_contact_assist_torque_.setZero();
            openpi_arm_abort_requested_ = true;
            openpi_arm_abort_reason_ = reason.empty() ? "arm_contact_abort" : reason;
        }

        std::cout << "[ARM CONTACT] " << old_name << " -> " << OpenPiArmPhaseName();
        if (!reason.empty()) std::cout << " reason=" << reason;
        std::cout << " candidate_ms="
                << openpi_contact_candidate_elapsed_s_ * 1000.0f
                << " attempt_ms=" << openpi_contact_attempt_elapsed_s_ * 1000.0f
                << " progress=" << openpi_contact_progress_m_value_
                << "m\n";
    }
    const char* OpenPiArmPhaseName() const {
        switch (openpi_arm_phase_) {
        case OpenPiArmPhase::kFreeSpace: return "FREE_SPACE";
        case OpenPiArmPhase::kContactCandidate: return "CONTACT_CANDIDATE";
        case OpenPiArmPhase::kContactPush: return "CONTACT_PUSH";
        case OpenPiArmPhase::kVerify: return "VERIFY";
        case OpenPiArmPhase::kAbort: return "ABORT";
        }
        return "UNKNOWN";
    }
    void UpdateOpenPiArmReference(const VecXf& desired_q, const VecXf& current_q, const VecXf& current_v, float dt) {
        const float safe_dt = std::clamp(dt, 5.0e-4f, 2.0e-2f);
        const bool contact_motion = openpi_arm_phase_ == OpenPiArmPhase::kContactCandidate ||
                                    openpi_arm_phase_ == OpenPiArmPhase::kContactPush ||
                                    openpi_arm_phase_ == OpenPiArmPhase::kVerify;
        const float velocity_limit = contact_motion ? openpi_arm_contact_velocity_limit_rad_s_ : openpi_arm_velocity_limit_rad_s_;
        const float acceleration_limit = contact_motion ? openpi_arm_contact_acceleration_limit_rad_s2_ : openpi_arm_acceleration_limit_rad_s2_;

        if (!openpi_q_reference_valid_ || openpi_q_reference_.size() != 6 || openpi_dq_reference_.size() != 6) {
            openpi_q_reference_ = current_q.head(6);
            openpi_dq_reference_ = VecXf::Zero(6);
            openpi_q_reference_valid_ = true;
        }

        if (openpi_coordinated_arm_motion_) {
            VecXf safe_desired = VecXf::Zero(6);
            for (int i = 0; i < 6; ++i) {
                const float joint_lower = cp_ptr_->arm_joint_lower_(i) + 0.01f;
                const float joint_upper = cp_ptr_->arm_joint_upper_(i) - 0.01f;
                safe_desired(i) = std::clamp(desired_q(i), joint_lower, joint_upper);
            }

            const VecXf remaining = safe_desired - openpi_q_reference_;
            const VecXf raw_v = remaining / safe_dt;
            const float raw_v_max = raw_v.cwiseAbs().maxCoeff();
            const float velocity_scale = raw_v_max > velocity_limit ? velocity_limit / raw_v_max : 1.0f;
            const VecXf target_v = raw_v * velocity_scale;

            const VecXf delta_v = target_v - openpi_dq_reference_;
            const float max_delta_v = acceleration_limit * safe_dt;
            const float delta_v_max = delta_v.cwiseAbs().maxCoeff();
            const float acceleration_scale = delta_v_max > max_delta_v ? max_delta_v / delta_v_max : 1.0f;
            const VecXf limited_delta_v = delta_v * acceleration_scale;

            for (int i = 0; i < 6; ++i) {
                openpi_velocity_limited_[static_cast<size_t>(i)] = std::abs(raw_v(i) - target_v(i)) > 1.0e-6f;
                openpi_acceleration_limited_[static_cast<size_t>(i)] = std::abs(delta_v(i) - limited_delta_v(i)) > 1.0e-6f;
                openpi_dq_reference_(i) += limited_delta_v(i);

                const float joint_lower = cp_ptr_->arm_joint_lower_(i) + 0.01f;
                const float joint_upper = cp_ptr_->arm_joint_upper_(i) - 0.01f;
                const float remaining_i = safe_desired(i) - openpi_q_reference_(i);
                const float reference_step = openpi_dq_reference_(i) * safe_dt;
                if (std::abs(reference_step) >= std::abs(remaining_i) || reference_step * remaining_i <= 0.0f) {
                    openpi_q_reference_(i) = safe_desired(i);
                    openpi_dq_reference_(i) = 0.0f;
                } else {
                    openpi_q_reference_(i) = std::clamp(openpi_q_reference_(i) + reference_step, joint_lower, joint_upper);
                }
            }
            (void)current_v;
            return;
        }

        for (int i = 0; i < 6; ++i) {
            const float joint_lower = cp_ptr_->arm_joint_lower_(i) + 0.01f;
            const float joint_upper = cp_ptr_->arm_joint_upper_(i) - 0.01f;
            const float safe_desired = std::clamp(desired_q(i), joint_lower, joint_upper);
            const float remaining = safe_desired - openpi_q_reference_(i);
            const float raw_v = remaining / safe_dt;
            const float target_v = std::clamp(raw_v, -velocity_limit, velocity_limit);
            openpi_velocity_limited_[static_cast<size_t>(i)] = std::abs(raw_v - target_v) > 1.0e-6f;

            const float max_delta_v = acceleration_limit * safe_dt;
            const float delta_v = target_v - openpi_dq_reference_(i);
            const float limited_delta_v = std::clamp(delta_v, -max_delta_v, max_delta_v);
            openpi_acceleration_limited_[static_cast<size_t>(i)] = std::abs(delta_v - limited_delta_v) > 1.0e-6f;
            openpi_dq_reference_(i) += limited_delta_v;

            float reference_step = openpi_dq_reference_(i) * safe_dt;
            if (std::abs(reference_step) >= std::abs(remaining) || reference_step * remaining <= 0.0f) {
                openpi_q_reference_(i) = safe_desired;
                openpi_dq_reference_(i) = 0.0f;
            } else {
                openpi_q_reference_(i) = std::clamp(openpi_q_reference_(i) + reference_step, joint_lower, joint_upper);
            }
        }
        (void)current_v;
    }
    void UpdateOpenPiArmContactState(const VecXf& policy_q, const VecXf& current_q, const VecXf& current_v, const Eigen::Matrix<float, 6, 1>& gravity_torque, float dt) {
        const float safe_dt = std::clamp(dt, 5.0e-4f, 2.0e-2f);
        openpi_arm_phase_elapsed_s_ += safe_dt;
        openpi_contact_candidate_joints_.fill(false);

        bool any_contact_candidate = false;
        bool any_precontact_stall = false;
        bool any_geometric_stall = false;
        bool any_torque_rise = false;
        constexpr std::array<int, 3> kContactJoints{{1, 2, 4}};

        for (int i = 0; i < 6; ++i) {
            const float measured = joint_tau_.size() >= 6 && std::isfinite(joint_tau_(i)) ? joint_tau_(i) : gravity_torque(i);
            openpi_torque_residual_abs_[static_cast<size_t>(i)] = std::abs(measured - gravity_torque(i));
        }
        if (!openpi_torque_baseline_valid_) {
            openpi_torque_baseline_abs_ = openpi_torque_residual_abs_;
            openpi_torque_baseline_valid_ = true;
        }

        for (int joint : kContactJoints) {
            const float policy_error = policy_q(joint) - current_q(joint);
            const float reference_error = openpi_q_reference_(joint) - current_q(joint);
            const bool direction_consistent = policy_error * reference_error > 0.0f;
            const bool precontact_stall = std::abs(policy_error) > openpi_arm_contact_policy_error_rad_ &&
                                         std::abs(current_v(joint)) < openpi_arm_contact_velocity_threshold_rad_s_ && direction_consistent;
            const bool geometric_stall = precontact_stall && std::abs(reference_error) > openpi_arm_contact_command_error_rad_ && direction_consistent;
            const bool torque_rise = openpi_torque_residual_abs_[static_cast<size_t>(joint)] >
                                     openpi_torque_baseline_abs_[static_cast<size_t>(joint)] + openpi_arm_contact_torque_rise_nm_;
            const bool contact_candidate = geometric_stall && torque_rise;
            openpi_contact_candidate_joints_[static_cast<size_t>(joint)] = contact_candidate;
            any_precontact_stall = any_precontact_stall || precontact_stall;
            any_geometric_stall = any_geometric_stall || geometric_stall;
            any_torque_rise = any_torque_rise || (geometric_stall && torque_rise);
            any_contact_candidate = any_contact_candidate || contact_candidate;
        }

        if (openpi_arm_phase_ == OpenPiArmPhase::kFreeSpace && !any_precontact_stall) {
            constexpr float kBaselineTimeConstantS = 0.50f;
            const float alpha = 1.0f - std::exp(-safe_dt / kBaselineTimeConstantS);
            for (int i = 0; i < 6; ++i) {
                openpi_torque_baseline_abs_[static_cast<size_t>(i)] += alpha *
                 (openpi_torque_residual_abs_[static_cast<size_t>(i)] - openpi_torque_baseline_abs_[static_cast<size_t>(i)]);
            }
        }

        if ((openpi_arm_phase_ == OpenPiArmPhase::kFreeSpace || openpi_arm_phase_ == OpenPiArmPhase::kContactCandidate) && any_geometric_stall && !any_torque_rise) {
            openpi_tracking_fault_elapsed_s_ += safe_dt;
        } else {
            openpi_tracking_fault_elapsed_s_ = 0.0f;
        }
        if (openpi_tracking_fault_elapsed_s_ >= openpi_arm_tracking_fault_s_) {
            SetOpenPiArmPhase(OpenPiArmPhase::kAbort, "arm_tracking_fault_without_torque_rise");
            return;
        }

        switch (openpi_arm_phase_) {
        case OpenPiArmPhase::kFreeSpace:
            if (any_contact_candidate) {
                SetOpenPiArmPhase(OpenPiArmPhase::kContactCandidate, "J2/J3/J5 contact signature");
            }
            break;

        case OpenPiArmPhase::kContactCandidate:
            openpi_contact_attempt_elapsed_s_ += safe_dt;
            if (openpi_contact_attempt_elapsed_s_ >= openpi_arm_contact_attempt_timeout_s_) {
                SetOpenPiArmPhase(OpenPiArmPhase::kAbort, "arm_contact_attempt_timeout");
                return;
            }
            if (any_contact_candidate) {
                openpi_contact_candidate_elapsed_s_ += safe_dt;
            } else {
                openpi_contact_candidate_elapsed_s_ = 0.0f;
                if (!any_geometric_stall) {
                    SetOpenPiArmPhase(OpenPiArmPhase::kFreeSpace, "contact signature cleared");
                }
            }
            if (openpi_contact_candidate_elapsed_s_ >= openpi_arm_contact_candidate_s_) {
                openpi_contact_goal_q_ = openpi_q_reference_;
                Eigen::Matrix<float, 6, 1> q_fixed = current_q.head(6);
                const Eigen::Matrix<float, 6, 6> jacobian = arm_ptr_->GetJacobian(q_fixed);
                const Eigen::Vector3f delta_x = jacobian.topRows<3>() * (openpi_contact_goal_q_ - current_q);
                if (!delta_x.allFinite() || delta_x.norm() < 1.0e-5f) {
                    SetOpenPiArmPhase(OpenPiArmPhase::kAbort, "invalid_contact_force_direction");
                    return;
                }
                openpi_contact_force_direction_ = delta_x.normalized();
                const Eigen::Matrix4f contact_entry_transform = arm_ptr_->FK_T0E(q_fixed);
                openpi_contact_entry_tcp_ = contact_entry_transform.block<3, 1>(0, 3);
                openpi_contact_progress_m_value_ = 0.0f;
                openpi_contact_progress_velocity_m_s_value_ = 0.0f;
                SetOpenPiArmPhase(OpenPiArmPhase::kContactPush, "contact_confirmed");
            }
            break;

        case OpenPiArmPhase::kContactPush: {
            openpi_contact_attempt_elapsed_s_ += safe_dt;
            Eigen::Matrix<float, 6, 1> q_fixed = current_q.head(6);
            Eigen::Matrix<float, 6, 1> dq_fixed = current_v.head(6);
            const Eigen::Matrix<float, 6, 6> jacobian = arm_ptr_->GetJacobian(q_fixed);
            const Eigen::Matrix4f current_transform = arm_ptr_->FK_T0E(q_fixed);
            const Eigen::Vector3f current_tcp = current_transform.block<3, 1>(0, 3);
            openpi_contact_progress_m_value_ = openpi_contact_force_direction_.dot(current_tcp - openpi_contact_entry_tcp_);
            openpi_contact_progress_velocity_m_s_value_ = openpi_contact_force_direction_.dot(jacobian.topRows<3>() * dq_fixed);
            const bool progressing = openpi_contact_progress_m_value_ >= openpi_arm_contact_progress_m_ ||
                                     openpi_contact_progress_velocity_m_s_value_ >= openpi_arm_contact_progress_velocity_m_s_;
            openpi_contact_progress_confirm_elapsed_s_ = progressing ? openpi_contact_progress_confirm_elapsed_s_ + safe_dt : 0.0f;
            if (openpi_contact_progress_confirm_elapsed_s_ >= openpi_arm_contact_progress_confirm_s_) {
                SetOpenPiArmPhase(OpenPiArmPhase::kVerify, "forward_progress");
            } else if (openpi_arm_phase_elapsed_s_ >= openpi_arm_contact_push_timeout_s_ || 
                 openpi_contact_attempt_elapsed_s_ >= openpi_arm_contact_attempt_timeout_s_) {
                SetOpenPiArmPhase(OpenPiArmPhase::kAbort, "arm_contact_no_progress");
            }
            break;
        }

        case OpenPiArmPhase::kVerify:
            openpi_contact_attempt_elapsed_s_ += safe_dt;
            if (openpi_arm_phase_elapsed_s_ >= openpi_arm_contact_verify_s_ && openpi_contact_force_magnitude_n_ <= 0.1f) {
                if (any_geometric_stall) {
                    SetOpenPiArmPhase(OpenPiArmPhase::kContactCandidate,  "stall_returned_during_verify");
                } else {
                    SetOpenPiArmPhase(OpenPiArmPhase::kFreeSpace, "contact_motion_verified");
                }
            }
            break;

        case OpenPiArmPhase::kAbort:
            break;
        }
    }
    void UpdateOpenPiContactAssist( const VecXf& command_q, const VecXf& command_v, const VecXf& current_q, const VecXf& current_v, 
         const Eigen::Matrix<float, 6, 1>& gravity_torque, float dt) {
        const float safe_dt = std::clamp(dt, 5.0e-4f, 2.0e-2f);
        if (openpi_arm_phase_ == OpenPiArmPhase::kContactPush) {
            // Once measured motion recovers, hold the current force instead of
            // continuing to ramp while progress is being confirmed.
            if (openpi_contact_progress_confirm_elapsed_s_ <= 0.0f) {
                const float ramp_target = openpi_arm_contact_force_max_n_ * std::clamp(openpi_arm_phase_elapsed_s_ / openpi_arm_contact_force_ramp_s_, 0.0f, 1.0f);
                const float max_force_step = openpi_arm_contact_force_max_n_ / openpi_arm_contact_force_ramp_s_ * safe_dt;
                openpi_contact_force_magnitude_n_ = std::min(ramp_target, openpi_contact_force_magnitude_n_ + max_force_step);
            }
        } else if (openpi_arm_phase_ == OpenPiArmPhase::kVerify) {
            const float max_force_step = openpi_arm_contact_force_max_n_ / openpi_arm_contact_force_ramp_down_s_ * safe_dt;
            openpi_contact_force_magnitude_n_ = std::max(0.0f, openpi_contact_force_magnitude_n_ - max_force_step);
        } else {
            openpi_contact_force_magnitude_n_ = 0.0f;
            openpi_contact_assist_torque_.setZero();
            return;
        }

        Eigen::Matrix<float, 6, 1> q_fixed = current_q.head(6);
        const Eigen::Matrix<float, 6, 6> jacobian = arm_ptr_->GetJacobian(q_fixed);
        Eigen::Matrix<float, 6, 1> raw_assist = jacobian.topRows<3>().transpose() * (openpi_contact_force_direction_ * openpi_contact_force_magnitude_n_);
        if (!raw_assist.allFinite()) {
            openpi_contact_assist_torque_.setZero();
            SetOpenPiArmPhase(OpenPiArmPhase::kAbort, "nonfinite_contact_assist_torque");
            return;
        }

        float global_scale = 1.0f;
        for (int i = 0; i < 6; ++i) {
            const float position_torque = cp_ptr_->arm_kp(i) * openpi_arm_gain_scale_[static_cast<size_t>(i)] * (command_q(i) - current_q(i));
            const float damping_torque = cp_ptr_->arm_kd(i) * openpi_arm_gain_scale_[static_cast<size_t>(i)] * (command_v(i) - current_v(i));
            const float base_torque = gravity_torque(i) + position_torque + damping_torque;
            const float total_budget = kArmTotalTorqueEnvelope[static_cast<size_t>(i)] * openpi_arm_contact_torque_budget_ratio_;
            const float available = std::max(0.0f, total_budget - std::abs(base_torque) - openpi_arm_contact_torque_safety_margin_nm_);
            const float raw_abs = std::abs(raw_assist(i));
            if (raw_abs > 1.0e-6f) {
                global_scale = std::min(global_scale, std::min(openpi_arm_contact_assist_torque_max_nm_, available) / raw_abs);
            }
        }
        global_scale = std::clamp(global_scale, 0.0f, 1.0f);
        openpi_contact_assist_torque_ = raw_assist * global_scale;
        for (int i = 0; i < 6; ++i) {
            openpi_predicted_torque_[static_cast<size_t>(i)] += openpi_contact_assist_torque_(i);
        }
    }
    void FilterOpenPiArmCommand( const VecXf& desired_q, const VecXf& current_q, const VecXf& current_v,
         const Eigen::Matrix<float, 6, 1>& feedforward_torque, bool policy_execute, float dt, VecXf& command_q, VecXf& command_v) {
        const float safe_dt = std::clamp(dt, 5.0e-4f, 2.0e-2f);
        openpi_velocity_limited_.fill(false);
        openpi_acceleration_limited_.fill(false);
        openpi_tracking_limited_.fill(false);
        openpi_torque_budget_limited_.fill(false);
        openpi_predicted_torque_.fill(0.0f);

        if (!openpi_q_reference_valid_ || openpi_q_reference_.size() != 6 || openpi_dq_reference_.size() != 6) {
            openpi_q_reference_ = current_q.head(6);
            openpi_dq_reference_ = VecXf::Zero(6);
            openpi_q_reference_valid_ = true;
        }

        if (policy_execute) {
            UpdateOpenPiArmReference(desired_q, current_q, current_v, safe_dt);
            if (openpi_breaker_contact_enabled_) {
                UpdateOpenPiArmContactState(desired_q, current_q, current_v, feedforward_torque, safe_dt);
            } else {
                // Button/knob contact behavior has not been selected or calibrated yet.
                // Keep only the common reference trajectory and hard safety envelope.
                openpi_arm_phase_ = OpenPiArmPhase::kFreeSpace;
                openpi_contact_phase_ = false;
                openpi_contact_force_magnitude_n_ = 0.0f;
                openpi_contact_assist_torque_.setZero();
                openpi_arm_abort_requested_ = false;
                openpi_arm_abort_reason_.clear();
            }
        } else {
            const float acceleration_limit = openpi_arm_acceleration_limit_rad_s2_;
            for (int i = 0; i < 6; ++i) {
                const float max_delta_v = acceleration_limit * safe_dt;
                openpi_dq_reference_(i) += std::clamp(-openpi_dq_reference_(i), -max_delta_v, max_delta_v);
            }
            openpi_contact_force_magnitude_n_ = 0.0f;
            openpi_contact_assist_torque_.setZero();
        }

        command_q = openpi_q_reference_;
        command_v = openpi_dq_reference_;
        const bool contact_budget_active = openpi_breaker_contact_enabled_ && (openpi_arm_phase_ == OpenPiArmPhase::kContactPush ||
                                         openpi_arm_phase_ == OpenPiArmPhase::kVerify);
        openpi_arm_gain_scale_.fill(1.0f);
        openpi_arm_gain_scale_active_ = contact_budget_active;

        for (int i = 0; i < 6; ++i) {
            const float joint_lower = cp_ptr_->arm_joint_lower_(i) + 0.01f;
            const float joint_upper = cp_ptr_->arm_joint_upper_(i) - 0.01f;
            command_q(i) = std::clamp(command_q(i), joint_lower, joint_upper);

            const float position_torque = cp_ptr_->arm_kp(i) * (command_q(i) - current_q(i));
            const float damping_torque = cp_ptr_->arm_kd(i) * (command_v(i) - current_v(i));
            const float unscaled_pd_torque = position_torque + damping_torque;
            float gain_scale = 1.0f;
            float available_pd_torque = std::numeric_limits<float>::infinity();
            if (contact_budget_active) {
                const float torque_budget = kArmTotalTorqueEnvelope[static_cast<size_t>(i)] * openpi_arm_contact_torque_budget_ratio_;
                const float assist_reserve = std::min(openpi_arm_contact_assist_torque_max_nm_, torque_budget * 0.25f);
                available_pd_torque = std::max(0.0f, torque_budget - std::abs(feedforward_torque(i)) -
                                         openpi_arm_contact_torque_safety_margin_nm_ - assist_reserve);
                if (std::abs(unscaled_pd_torque) > available_pd_torque + 1.0e-6f) {
                    gain_scale = available_pd_torque / std::max(std::abs(unscaled_pd_torque), 1.0e-6f);
                }
            }
            gain_scale = std::clamp(gain_scale, 0.0f, 1.0f);
            openpi_arm_gain_scale_[static_cast<size_t>(i)] = gain_scale;
            const bool torque_limited = gain_scale < 1.0f - 1.0e-6f;
            openpi_tracking_limited_[static_cast<size_t>(i)] = torque_limited;
            openpi_torque_budget_limited_[static_cast<size_t>(i)] = torque_limited;
            openpi_effective_tracking_limits_[static_cast<size_t>(i)] = contact_budget_active && cp_ptr_->arm_kp(i) > 1.0e-6f
                                                                         ? available_pd_torque / cp_ptr_->arm_kp(i) : std::numeric_limits<float>::infinity();
            openpi_predicted_torque_[static_cast<size_t>(i)] = gain_scale * unscaled_pd_torque + feedforward_torque(i);
        }

        if (policy_execute && openpi_breaker_contact_enabled_) {
            UpdateOpenPiContactAssist(command_q, command_v, current_q, current_v, feedforward_torque, safe_dt);
        } else {
            openpi_contact_assist_torque_.setZero();
        }
        openpi_previous_command_q_ = command_q;
        openpi_previous_command_v_ = command_v;
        openpi_previous_command_valid_ = true;
    }
    bool ValidateOpenPiChunk(const OpenPiBridgeAction& action, const VecXf& current_arm_q, size_t first_index, size_t last_index, std::string& reason) const {
        if (action.action_chunk.empty() || first_index >= action.action_chunk.size() ||
         last_index >= action.action_chunk.size() || first_index > last_index || current_arm_q.size() < 6) {
            reason = "empty_or_incomplete_chunk";
            return false;
        }

        float start_error_max = 0.0f;
        for (int joint = 0; joint < 6; ++joint) {
            start_error_max = std::max(start_error_max, std::abs(action.action_chunk[first_index][static_cast<size_t>(joint)] - current_arm_q(joint)));
        }
        if (start_error_max > openpi_max_start_joint_error_hard_rad_) {
            reason = "initial_joint_error=" + std::to_string(start_error_max) + ">" + std::to_string(openpi_max_start_joint_error_hard_rad_);
            return false;
        }

        for (size_t row = first_index; row <= last_index; ++row) {
            const auto& values = action.action_chunk[row];
            for (int joint = 0; joint < 6; ++joint) {
                const float value = values[static_cast<size_t>(joint)];
                if (!std::isfinite(value)) {
                    reason = "non_finite_joint_target";
                    return false;
                }
                if (value < cp_ptr_->arm_joint_lower_(joint) || value > cp_ptr_->arm_joint_upper_(joint)) {
                    reason = "joint_target_out_of_limits row=" + std::to_string(row) +
                            " joint=" + std::to_string(joint) + " value=" + std::to_string(value);
                    return false;
                }
                if (row > first_index) {
                    const float step = std::abs(value - action.action_chunk[row - 1][static_cast<size_t>(joint)]);
                    if (step > openpi_max_action_step_rad_) {
                        reason = "joint_step_too_large row=" + std::to_string(row) +
                                " joint=" + std::to_string(joint) + " step=" + std::to_string(step);
                        return false;
                    }
                }
            }
            if (!std::isfinite(values[6]) || values[6] < -0.05f || values[6] > 1.05f) {
                reason = "gripper_target_out_of_range row=" + std::to_string(row) + " value=" + std::to_string(values[6]);
                return false;
            }
        }
        return true;
    }
    void OpenOpenPiControlTrace() {
        if (openpi_control_trace_) {
            openpi_control_trace_.flush();
            openpi_control_trace_.close();
        }
        const auto repo_root = std::filesystem::current_path().filename() == "build"
                                ? std::filesystem::current_path().parent_path()
                                : std::filesystem::current_path();
        const auto trace_dir = repo_root / "log" / "openpi_control";
        std::error_code ec;
        std::filesystem::create_directories(trace_dir, ec);
        if (ec) {
            std::cout << kOpenPiTag << " failed to create control trace directory: "
                        << ec.message() << "\n";
            return;
        }
        const auto trace_path = trace_dir / (CaptureTimestampForPath() + "_control.csv");
        openpi_control_trace_.open(trace_path, std::ios::out | std::ios::trunc);
        if (!openpi_control_trace_) {
            std::cout << kOpenPiTag << " failed to open control trace: "
                        << trace_path << "\n";
            return;
        }

        openpi_control_trace_ << "wall_ms,session_id,response_request_id,source_request_id,obs_tick,"
                                "policy_tick,action_index,execute,contact,arm_phase,image_max_age_ms,image_sync_ms,"
                                "roundtrip_ms,infer_ms";
        for (const char* prefix : {"q_policy", "q_command", "q_actual", "dq_actual",
                                "tau_actual", "policy_error", "command_error",
                                "predicted_torque", "tracking_limit"}) {
            for (int joint = 0; joint < 6; ++joint) {
                openpi_control_trace_ << ',' << prefix << '_' << joint;
            }
        }
        openpi_control_trace_ << ",velocity_limit_mask,acceleration_limit_mask,tracking_limit_mask,"
                                "torque_budget_mask,gripper_policy_raw,gripper_closure,gripper_q,"
                                "gripper_dq,gripper_tau,gripper_mode,contact_candidate_mask,"
                                "contact_candidate_ms,tracking_fault_ms";
        for (const char* prefix : {"q_reference", "tau_residual", "tau_baseline",
                                    "tau_assist", "arm_gain_scale"}) {
            for (int joint = 0; joint < 6; ++joint) {
                openpi_control_trace_ << ',' << prefix << '_' << joint;
            }
        }
        openpi_control_trace_ << ",contact_force_n,contact_progress_m,contact_progress_velocity_m_s,"
                                "arm_phase_elapsed_ms,contact_attempt_elapsed_ms,arm_abort_reason,"
                                "rtc_requested_prefix,rtc_applied,rtc_applied_prefix\n";
        openpi_control_trace_.flush();
        openpi_last_trace_tick_ = -1;
        std::cout << kOpenPiTag << " control trace=" << trace_path << "\n";
    }
    void OpenOpenPiStatusTrace() {
        if (openpi_status_trace_) {
            openpi_status_trace_.flush();
            openpi_status_trace_.close();
        }
        openpi_status_rows_since_flush_ = 0;
        const auto repo_root = std::filesystem::current_path().filename() == "build" ? std::filesystem::current_path().parent_path()
                                : std::filesystem::current_path();
        const auto trace_dir = repo_root / "log" / "openpi_status";
        std::error_code ec;
        std::filesystem::create_directories(trace_dir, ec);
        if (ec) {
            std::cout << kOpenPiTag << " failed to create status trace directory: "
                        << ec.message() << "\n";
            return;
        }
        const auto trace_path = trace_dir / (CaptureTimestampForPath() + "_status.csv");
        openpi_status_trace_.open(trace_path, std::ios::out | std::ios::trunc);
        if (!openpi_status_trace_) {
            std::cout << kOpenPiTag << " failed to open status trace: "
                        << trace_path << "\n";
            return;
        }
        openpi_status_trace_ << "wall_ms,mode,execute,recording,p2b_step,session,scheduler,policy_tick,"
                                "queue,inflight,request_id,rt_p50_ms,rt_p95_ms,request_rt_ms,infer_ms,"
                                "cmd_v_max,arm_error_max,raw_error_max,arm_phase,qref_error_max,"
                                "contact_force,contact_progress,assist_tau_max,gripper_mode,"
                                "gripper_policy_raw,gripper_policy_cmd,gripper_target_q,"
                                "gripper_actual_q,gripper_tff,operator_confirmed,operator_grip,"
                                "arm_tau_max,nav_x,nav_y,nav_yaw,base_execute,fallback_reason,"
                                "chunk_request_id,action_row,model_grip,scheduled_grip,detector_stage,"
                                "detector_generation,detector_elapsed_s,detector_probability,"
                                "detector_threshold,result_bits\n";
        openpi_status_trace_.flush();
        std::cout << kOpenPiTag << " status trace=" << trace_path << "\n";
    }
    void WriteOpenPiControlTrace(const OpenPiBridgeAction& latest_action, bool has_latest_action, bool policy_execute, const VecXf& policy_q,
         const VecXf& command_q, const VecXf& command_v, const VecXf& current_q, const VecXf& current_v, float policy_gripper) {
        if (!openpi_control_trace_ || openpi_last_trace_tick_ == openpi_policy_tick_ ||
            policy_q.size() < 6 || command_q.size() < 6 || command_v.size() < 6 ||
            current_q.size() < 6 || current_v.size() < 6 || joint_tau_.size() < 7) {
            return;
        }
        openpi_last_trace_tick_ = openpi_policy_tick_;

        uint64_t source_request_id = 0;
        int64_t source_obs_tick = 0;
        int source_action_index = -1;
        const auto timed = openpi_timed_actions_.find(openpi_policy_tick_);
        if (timed != openpi_timed_actions_.end()) {
            source_request_id = timed->second.request_id;
            source_obs_tick = timed->second.obs_control_tick;
            source_action_index = timed->second.action_index;
        }
        auto MakeMask = [](const std::array<bool, 6>& flags) {
            unsigned int mask = 0;
            for (size_t i = 0; i < flags.size(); ++i) {
                if (flags[i]) mask |= (1u << i);
            }
            return mask;
        };

        openpi_control_trace_ << std::fixed << std::setprecision(6)
                            << OpenPiWallClockMs() << ',' << openpi_session_id_ << ','
                            << (has_latest_action ? latest_action.request_id : 0) << ','
                            << source_request_id << ',' << source_obs_tick << ','
                            << openpi_policy_tick_ << ',' << source_action_index << ','
                            << (policy_execute ? 1 : 0) << ','
                            << (openpi_contact_phase_ ? 1 : 0) << ','
                            << OpenPiArmPhaseName() << ','
                            << (has_latest_action ? latest_action.image_max_age_ms : 0.0)
                            << ','
                            << (has_latest_action ? latest_action.image_sync_ms : 0.0)
                            << ','
                            << (has_latest_action ? latest_action.roundtrip_ms : 0.0)
                            << ','
                            << (has_latest_action ? latest_action.server_infer_ms : 0.0);
        for (int joint = 0; joint < 6; ++joint) openpi_control_trace_ << ',' << policy_q(joint);
        for (int joint = 0; joint < 6; ++joint) openpi_control_trace_ << ',' << command_q(joint);
        for (int joint = 0; joint < 6; ++joint) openpi_control_trace_ << ',' << current_q(joint);
        for (int joint = 0; joint < 6; ++joint) openpi_control_trace_ << ',' << current_v(joint);
        for (int joint = 0; joint < 6; ++joint) openpi_control_trace_ << ',' << joint_tau_(joint);
        for (int joint = 0; joint < 6; ++joint) {
            openpi_control_trace_ << ',' << policy_q(joint) - current_q(joint);
        }
        for (int joint = 0; joint < 6; ++joint) {
            openpi_control_trace_ << ',' << command_q(joint) - current_q(joint);
        }
        for (float value : openpi_predicted_torque_) openpi_control_trace_ << ',' << value;
        for (float value : openpi_effective_tracking_limits_) openpi_control_trace_ << ',' << value;
        openpi_control_trace_ << ',' << MakeMask(openpi_velocity_limited_)
                            << ',' << MakeMask(openpi_acceleration_limited_)
                            << ',' << MakeMask(openpi_tracking_limited_)
                            << ',' << MakeMask(openpi_torque_budget_limited_)
                            << ',' << policy_gripper
                            << ',' << 1.0f - std::clamp(policy_gripper, 0.0f, 1.0f)
                            << ',' << joint_pos_(6)
                            << ',' << joint_vel_(6)
                            << ',' << joint_tau_(6)
                                << ','
                                << (gripper_contact_hold_ ? "DIRECT_CONTACT_HOLD" :
                                    (IsGripperClosing(gripper_cmd_pos_, joint_pos_(6)) ?
                                        "DIRECT_CLOSE" : "DIRECT_OPEN"))
                            << ',' << MakeMask(openpi_contact_candidate_joints_)
                            << ',' << openpi_contact_candidate_elapsed_s_ * 1000.0f
                            << ',' << openpi_tracking_fault_elapsed_s_ * 1000.0f;
        for (int joint = 0; joint < 6; ++joint) {
            openpi_control_trace_ << ',' << (openpi_q_reference_valid_ ? openpi_q_reference_(joint) : std::numeric_limits<float>::quiet_NaN());
        }
        for (float value : openpi_torque_residual_abs_) {
            openpi_control_trace_ << ',' << value;
        }
        for (float value : openpi_torque_baseline_abs_) {
            openpi_control_trace_ << ',' << value;
        }
        for (int joint = 0; joint < 6; ++joint) {
            openpi_control_trace_ << ',' << openpi_contact_assist_torque_(joint);
        }
        for (float value : openpi_arm_gain_scale_) {
            openpi_control_trace_ << ',' << value;
        }
        openpi_control_trace_ << ',' << openpi_contact_force_magnitude_n_
                            << ',' << openpi_contact_progress_m_value_
                            << ',' << openpi_contact_progress_velocity_m_s_value_
                            << ',' << openpi_arm_phase_elapsed_s_ * 1000.0f
                            << ',' << openpi_contact_attempt_elapsed_s_ * 1000.0f
                            << ',' << openpi_arm_abort_reason_
                            << ',' << openpi_rtc_prefix_steps_
                            << ',' << (has_latest_action && latest_action.rtc_applied ? 1 : 0)
                            << ',' << (has_latest_action ? latest_action.rtc_prefix_len : 0)
                                << '\n';
        if ((openpi_policy_tick_ % 15) == 0) openpi_control_trace_.flush();
    }
    double OpenPiRoundtripP50Ms() const {
        if (openpi_roundtrip_history_ms_.empty()) return 0.0;
        std::vector<double> samples = openpi_roundtrip_history_ms_;
        std::sort(samples.begin(), samples.end());
        const size_t index = static_cast<size_t>(std::ceil(0.50 * static_cast<double>(samples.size()))) - 1;
        return samples[std::min(index, samples.size() - 1)];
    }
    double OpenPiRoundtripP95Ms() const {
        if (openpi_roundtrip_history_ms_.empty()) return 0.0;
        std::vector<double> samples = openpi_roundtrip_history_ms_;
        std::sort(samples.begin(), samples.end());
        const size_t index = static_cast<size_t>(std::ceil(0.95 * static_cast<double>(samples.size()))) - 1;
        return samples[std::min(index, samples.size() - 1)];
    }
    void SendArmCommand(const VecXf& arm_q, const VecXf& arm_v, const Eigen::Matrix<float, 6, 1>& six_dof_tor) {
        plan_traj_.col(1).segment(0, 6) = arm_v.segment(0, 6);
        plan_traj_.col(0).segment(0, 6) = arm_q.segment(0, 6);
        plan_traj_(6, 0) = gripper_cmd_pos_;
        plan_traj_(6, 1) = gripper_cmd_vel_;
        plan_traj_(6, 2) = 0.f;

        joint_cmd_.col(0) = cp_ptr_->arm_kp;
        joint_cmd_.col(1) = plan_traj_.col(0);
        joint_cmd_.col(2) = cp_ptr_->arm_kd;
        joint_cmd_.col(3) = plan_traj_.col(1);
        joint_cmd_.col(4).setZero();
        joint_cmd_.col(4).segment(0,6) = six_dof_tor;
        if (openpi_arm_gain_scale_active_) {
        for (int joint = 0; joint < 6; ++joint) {
            const float scale = std::clamp(openpi_arm_gain_scale_[static_cast<size_t>(joint)], 0.0f, 1.0f);
            joint_cmd_.col(0)(joint) *= scale;
            joint_cmd_.col(2)(joint) *= scale;
        }
        }
        joint_cmd_.col(1)(6) = gripper_cmd_pos_;
        joint_cmd_.col(3)(6) = gripper_cmd_vel_;
        joint_cmd_.col(4)(6) = gripper_cmd_tff_;
        if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::Reset)) {
            joint_cmd_.col(1)(6) = joint_pos_(6);
            joint_cmd_.col(3)(6) = 0.f;
            joint_cmd_.col(4)(6) = 0.f;
            joint_cmd_.col(0)(6) = 0.f;
            joint_cmd_.col(2)(6) = 0.f;
        } else {
            // Position, velocity, feed-forward torque and gains are computed as one
            // effort-limited command by the gripper controller.
            joint_cmd_.col(0)(6) = gripper_cmd_kp_;
            joint_cmd_.col(2)(6) = gripper_cmd_kd_;
        }
        ri_ptr_->SetJointCommand(joint_cmd_);
    }
    void ApplyOpenPiBaseCommand(const std::array<float, 3>& nav_action, bool execute) {
        if (!uc_ptr_) return;
        auto* cmd = uc_ptr_->GetUserCommand();
        if (cmd == nullptr) return;

        if (!execute) {
            if (openpi_base_command_active_) {
                cmd->forward_vel_scale = 0.0f;
                cmd->side_vel_scale = 0.0f;
                cmd->turnning_vel_scale = 0.0f;
                openpi_base_command_active_ = false;
            }
            return;
        }

        cmd->forward_vel_scale = std::clamp(nav_action[0], -openpi_base_vx_limit_, openpi_base_vx_limit_);
        cmd->side_vel_scale = std::clamp(nav_action[1], -openpi_base_vy_limit_, openpi_base_vy_limit_);
        cmd->turnning_vel_scale = std::clamp(nav_action[2], -openpi_base_yaw_rate_limit_, openpi_base_yaw_rate_limit_);
        openpi_base_command_active_ = true;
    }
    float GetHipYPosByHeight(float h);
    float GetKneePosByHeight(float h);
    // 指令：J2J，修改类变量plan_traj_，输入总时间，当前时间，起点位置，终点位置，选用三次多项式规划器
    int Command_J2J(float total_time, float time_in_task, VecXf start_joint_pos, VecXf tar_joint_pos){
        MatXf plan_traj = MatXf::Zero(7, 3);
        if(time_in_task <= total_time){
            
            plan_traj = Planner_Cubic_Joint(time_in_task, total_time, start_joint_pos, tar_joint_pos);
            
            // 赋值类变量：plan_traj_
            plan_traj_ = plan_traj;
            return true;
        }else{
            return false;
        }
    }
    // 循环时间调度器：修改类变量task_time_和cycle_
    int cycle_time_scheduler(){
        float now_task_time = 0.;
        if(run_time_ - state_enter_time_ < init_duration_){
            task_time_ = run_time_ - state_enter_time_ ;
            return 0;
        }else{
            now_task_time = fmod(run_time_ - state_enter_time_- init_duration_, total_duration_);
            cycle_ = (run_time_ - state_enter_time_- init_duration_ - now_task_time) / total_duration_;
            for(int i=0;i<time_list_.size();++i){
                if(now_task_time<time_list_(i)){
                    task_time_ = now_task_time;
                    return (i+1);
                }
                else{
                    
                    now_task_time-=time_list_(i);
                }
            }
        }
        
        return -1;
    }
    // 任务：连续动作，输入总时间阶段数和点位
    void Task_Serial_Joint(float total_time, float time_in_task, int phase, MatXf joint_list){
        int i = 0;
        int status = true;
        float time_per_phase = total_time/phase;
        float time_last_phase = total_time - time_per_phase * (phase - 1);

        for(i=0;i<(phase-1);++i){
            if(time_in_task <= time_per_phase){
                joint_pos_goal_ = joint_list.col(i);
                status = Command_J2J(time_per_phase, time_in_task, joint_pos_, joint_pos_goal_);

                if(status == false){
                    std::cout << i << " phase false!!!!! " << std::endl; 
                    return;  
                }else{
                    break;
                }
            }else{
            time_in_task -= time_per_phase;
            }
        }

        if(i==phase-1){
            joint_pos_goal_ = joint_list.col(i);
            status = Command_J2J(time_last_phase, time_in_task, joint_pos_, joint_pos_goal_);
            if(status == false){
                std::cout << "last phase false!!!!! " << std::endl; 
                return;  
            }
        }
    }
    MatXf Task_info_init(){
        MatXf init_joint= MatXf::Zero(7, 1);
        init_joint.col(0)(0) = 0/57.3;
        init_joint.col(0)(1) = -30/57.3;
        init_joint.col(0)(2) = 30/57.3;
        init_joint.col(0)(3) = 0/57.3;
        init_joint.col(0)(4) = 0/57.3;
        init_joint.col(0)(5) = 0/57.3;
        init_joint.col(0)(6) = 0/57.3;
        return init_joint;
    }
    MatXf Task_info_test(){
        MatXf test_list =  MatXf::Zero(7, 3);
        test_list.col(2) = test_list.col(0);
    
        return test_list;
    }
    MatXf Task_info_pick(){
        MatXf pick_list =  MatXf::Zero(7, 3);
        // HOME点(2026-10-26 task3 修改): 各关节弧度值, 与遥操端 rl_deploy_3cam/build_task3 对齐
        // J1=-5.5863° J2=-52.9429° J3=+49.3573° J4=-3.5172° J5=-31.2463° J6=-78.4628°
        // 原值: col(0) = [0, -45, 45, 0, 0, -90, 0] deg
        pick_list.col(0)(0) = -0.097499676;
        pick_list.col(0)(1) = -0.924028635;
        pick_list.col(0)(2) = 0.861448169;
        pick_list.col(0)(3) = -0.061386622;
        pick_list.col(0)(4) = -0.545350730;
        pick_list.col(0)(5) = -1.369433999;
        pick_list.col(0)(6) = 0.0;

        pick_list.col(1)(0) = 0/57.3;
        pick_list.col(1)(1) = -60/57.3;
        pick_list.col(1)(2) = 60/57.3;
        pick_list.col(1)(3) = 0/57.3;
        pick_list.col(1)(4) = 0/57.3;
        pick_list.col(1)(5) = -90/57.3;
        pick_list.col(1)(6) = 0/57.3;

        pick_list.col(2)(0) = 0/57.3;
        pick_list.col(2)(1) = 0/57.3;
        pick_list.col(2)(2) = 0/57.3;
        pick_list.col(2)(3) = 0/57.3;
        pick_list.col(2)(4) = 0/57.3;
        pick_list.col(2)(5) = -90/57.3;
        pick_list.col(2)(6) = 0/57.3;
    
        return pick_list;
    }
    MatXf Task_info_place(){
        MatXf place_list =  MatXf::Zero(7, 6);
        place_list.col(0)(0) = -1.809/57.3;
        place_list.col(0)(1) = -66.351/57.3;
        place_list.col(0)(2) = 6.654/57.3;
        place_list.col(0)(3) = 0.993/57.3;
        place_list.col(0)(4) = 62.069/57.3;
        place_list.col(0)(5) = -88.278/57.3;
        place_list.col(0)(6) = -27.1668/57.3;

        place_list.col(1)(0) = -0.283/57.3;
        place_list.col(1)(1) = -101.914/57.3;
        place_list.col(1)(2) = 31.258/57.3;
        place_list.col(1)(3) = 4.083/57.3;
        place_list.col(1)(4) = 71.243/57.3;
        place_list.col(1)(5) = -90.915/57.3;
        place_list.col(1)(6) = -27.1668/57.3;

        place_list.col(2)(0) = -1.869/57.3;
        place_list.col(2)(1) = -112.733/57.3;
        place_list.col(2)(2) = 42.818/57.3;
        place_list.col(2)(3) = -0.608/57.3;
        place_list.col(2)(4) = 72.042/57.3;
        place_list.col(2)(5) = -90.792/57.3;
        place_list.col(2)(6) = -27.1668/57.3;

        place_list.col(3) = place_list.col(2);
        place_list.col(3)(6) = -42.807/57.3;

        place_list.col(4) = place_list.col(1);
        place_list.col(4)(6) = -42.807/57.3;

        place_list.col(5) = place_list.col(0);
        place_list.col(5)(6) = -42.807/57.3;

        return place_list;
    }
};
}  // namespace manipulator

#endif  // TEST_STATE_HPP_
