#include "../../skill_stack/control_parameters.h"
#ifndef CHUNK_CONTROL_STATE_HPP_
#define CHUNK_CONTROL_STATE_HPP_

#include "state_base.h"
#include "recovery_reference.hpp"
#include "../../skill_stack/arm_kinematics.h"
#include "json.hpp"
#include <future>
#include <atomic>
#include <cerrno>
#include <cstdlib>
#include <signal.h>
#include <fstream>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
extern char **environ;
#include "arm_control.h"
#include "teleoperation.h"
#include "vla_data.h"
#include "vla_action_controller.hpp"
#include "vla_client/vla_websocket_client.hpp"
#include "camera/camera_interface.hpp"
#include "hardware/m20_hardware_interface.hpp"
#include "drdds/core/drdds_core.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <toml/toml.hpp>

namespace manipulator {
class ChunkControlState : public StateBase {
private:
    static constexpr float kGripperKp = 1.5f;
    static constexpr float kGripperKd = 0.08f;
    static constexpr float kPrepareDurationS = 4.0f;
    static constexpr float kReturnDurationS = 3.0f;
    static constexpr float kGravityFfLimitNm = 30.0f;
    static constexpr float kLimitMargin = 0.20f;

    struct ChunkControlConfig {
        VecXf prepared_pose;
        VlaClientConfig client;
        VlaObservationConfig observation;
        std::array<std::string, 3> camera_topics;
        double step_timeout_s = 15.0;
        double long_task_timeout_s = 65.0;

    };

    bool prepare_motion_done_ = false;  // 抬臂是否完成
    bool chunk_infer_ = false;  // 正在执行chunk
    std::future<int> reference_job_;
    std::shared_ptr<std::atomic<pid_t>> reference_pid_ = std::make_shared<std::atomic<pid_t>>(-1);
    std::shared_ptr<std::atomic<bool>> reference_cancelled_ = std::make_shared<std::atomic<bool>>(false);
    bool reference_pending_ = false;
    int reference_motion_ = 0;
    uint8_t queued_recovery_mode_ = 0;
    void LogObservationFailure(const char* reason, const VecXf& goal) const {
        std::cerr << "[DoorReference] " << reason << " goal=" << goal.transpose()
                  << " actual=" << joint_pos_.transpose()
                  << " error=" << (joint_pos_-goal).transpose()
                  << " velocity=" << joint_vel_.transpose() << std::endl;
        for (int i=0;i<7;++i)
            if ((i==6 && goal(6)<=cm1_skill::kGripperOpenAcceptancePosition ? joint_pos_(6)>cm1_skill::kGripperOpenAcceptancePosition : std::abs(joint_pos_(i)-goal(i))>.02f) || std::abs(joint_vel_(i))>(i==6?.05f:.02f))
                std::cerr << "[DoorReference] unsettled J" << i+1 << std::endl;
    }
    double reference_motion_start_ = 0., reference_stable_ = -1.;
    VecXf reference_motion_q_, reference_goal_;
    VecXf ObservationPose() const {
        static const VecXf goal = [] {
            cm1_skill::ControlParameters parameters(RobotName::CM1);
            VecXf result = parameters.joint_pos_home_;
            result(6) = parameters.skill_parameters_.gripper_open_position;
            return result;
        }();
        return goal;
    }
    void StartReferenceMotion(int phase) {
        reference_motion_ = phase;
        reference_motion_start_ = run_time_;
        reference_stable_ = -1.;
        reference_motion_q_ = joint_pos_;
        reference_goal_ = phase == 1 ? ObservationPose() : config_.prepared_pose;
    }
    std::string reference_output_;
    VecXf reference_q_;
    std::unique_ptr<cm1_skill::ArmKinematics> reference_kinematics_;
    bool returning_ = false;
    double return_stable_since_ = -1.;    // 正在回位

    ChunkControlConfig config_;
    std::unique_ptr<VlaActionController> action_controller_;
    VlaObservationSources observation_sources_;
    std::unique_ptr<VlaWebSocketClient> client_;
    std::unique_ptr<ChannelStdMsgInt32> task_result_pub_;
    uint64_t session_counter_ = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count());

    std::mutex monitor_mutex_;
    std::array<int64_t, 2> monitor_session_{};
    bool monitor_succeeded_ = false;
    std::unique_ptr<ChannelInt64MultiArray> monitor_session_pub_;
    std::unique_ptr<ChannelInt64MultiArray> monitor_success_sub_;

    bool request_inflight_ = false;
    double request_time_ = 0;

    std::shared_ptr<ArmControl> arm_ptr_;

    double run_time_ = 0;
    double prepare_start_time_ = 0;
    std::chrono::steady_clock::time_point return_start_time_;

    std::optional<types::TaskId> active_task_id_;
    bool task_success_ = false;
    std::chrono::steady_clock::time_point task_start_time_;

    VecXf joint_pos_, joint_vel_, joint_tau_;
    VecXf joint_pos_init_;
    MatXf joint_cmd_;

    VecXf return_start_q_;

    float gripper_hold_pos_ = 0.f;
    bool gripper_feedback_valid_ = true;
    bool motion_blocked_ = false;
    uint32_t last_replay_toggle_seq_ = 0;

public:
    static VecXf FindPose(const toml::value& table, const std::string& key) {
        const auto values = toml::find<std::vector<double>>(table, key);
        if (values.size() != 7) {
            throw std::runtime_error("config " + key + " must have 7 elements");
        }
        VecXf pose(7);
        for (int i = 0; i < 7; ++i) pose(i) = static_cast<float>(values[i]);
        return pose;
    }
    void LoadConfig() {
        const auto path = std::filesystem::current_path().parent_path() / "config" / "config.toml";
        const auto data = toml::parse(path.string());
        config_.prepared_pose = FindPose(data.at("execution"), "prepared_pose");
        config_.client.host = toml::find<std::string>(data, "client", "host");
        config_.client.port = toml::find<uint16_t>(data, "client", "port");
        config_.client.prompt = toml::find<std::string>(data, "task", "prompt");
        config_.client.request_timeout_ms = toml::find<int>(data, "client", "request_timeout_ms");
        config_.client.max_observation_age_s = toml::find<int>(data, "client", "observation_max_age_ms") / 1000.0;
        config_.step_timeout_s = toml::find<int>(data, "execution", "starvation_timeout_ms") / 1000.0;
        config_.client.action_code = toml::find<int>(data, "task", "manual_action_code");
        config_.long_task_timeout_s = toml::find<double>(data, "task", "long_task_timeout_s");
        config_.camera_topics = {
            toml::find<std::string>(data, "camera", "global_topic"),
            toml::find<std::string>(data, "camera", "wrist_topic"),
            toml::find<std::string>(data, "camera", "front_topic")};
        config_.observation.max_image_age_s = toml::find<int>(data, "camera", "max_age_ms") / 1000.0;
        config_.observation.max_sync_s = toml::find<int>(data, "camera", "max_sync_ms") / 1000.0;
    }
    
    ChunkControlState(const RobotName& robot_name, const std::string& state_name, std::shared_ptr<ControllerData> data_ptr)
    : StateBase(robot_name, state_name, data_ptr) {
        LoadConfig();
        reference_kinematics_ = std::make_unique<cm1_skill::ArmKinematics>(cm1_skill::ArmType::CM1ARM);

        action_controller_ = std::make_unique<VlaActionController>(cp_ptr_->arm_joint_lower_, cp_ptr_->arm_joint_upper_, config_.step_timeout_s);

        arm_ptr_ = data_ptr->arm_ptr;
        joint_cmd_ = MatXf::Zero(7, 5);

        joint_pos_ = VecXf::Zero(7);
        joint_vel_ = VecXf::Zero(7);
        joint_tau_ = VecXf::Zero(7);
        
        joint_pos_init_ = VecXf::Zero(7);
        return_start_q_ = VecXf::Zero(7);

        for (size_t i = 0; i < observation_sources_.cameras.size(); ++i)
            observation_sources_.cameras[i] = std::make_shared<interface::CameraInterface>(config_.camera_topics[i]);
        observation_sources_.body = std::make_shared<interface::M20HardwareInterface>();
        client_ = std::make_unique<VlaWebSocketClient>(config_.client, config_.observation, observation_sources_);
        task_result_pub_ = std::make_unique<ChannelStdMsgInt32>("/atomic_task_result", 0);
        monitor_session_pub_ = std::make_unique<ChannelInt64MultiArray>("/vla_task_monitor/session", 0);
        monitor_success_sub_ = std::make_unique<ChannelInt64MultiArray>(
            [this](const std_msgs::msg::Int64MultiArray* message) { OnMonitorSuccess(message); },
            "/vla_task_monitor/success", 0);
        
        std::cout << "[ChunkControl] configured prepared_pose=" << config_.prepared_pose.transpose()
                  << " prepare=" << kPrepareDurationS << "s"
                  << " return=" << kReturnDurationS << "s"
                  << " gravity_ff_limit=" << kGravityFfLimitNm << "Nm"
                  << std::endl;
    }

    ~ChunkControlState() {
        DisableTaskInput();
    }

    void OnEnter() {
        DisableTaskInput();
        active_task_id_.reset();
        GetProprioceptiveData();
        joint_pos_init_ = joint_pos_;
        prepare_motion_done_ = false;

        gripper_hold_pos_ = 0.f;
        if (joint_pos_(6) >= GripperLowerLimit() - kLimitMargin && joint_pos_(6) <= GripperUpperLimit() + kLimitMargin) {
            gripper_hold_pos_ = std::clamp(joint_pos_(6), GripperLowerLimit(), GripperUpperLimit());
        } else {
            gripper_hold_pos_ = joint_pos_(6);
            std::cout << "[ChunkControl OnEnter] gripper feedback outside range; holding measured q7 instead.\n";
        }

        motion_blocked_ = !ArmJointsWithinLimits();
        if (motion_blocked_) {
            if (uc_ptr_ && uc_ptr_->GetUserCommand()) {
                uc_ptr_->GetUserCommand()->safe_control_mode = 3;
            }
            std::cout << "[ChunkControl SAFETY] arm feedback out of joint limits; prepare motion blocked.\n";
        }

        last_replay_toggle_seq_ = uc_ptr_->GetUserCommand()->policy_replay_toggle_seq;
        returning_ = false;
        prepare_start_time_ = run_time_;
        StateBase::msfb_.UpdateCurrentState(RobotMotionState::ChunkControl);
        std::cout << "[ChunkControl] prepare start=" << joint_pos_init_.transpose()
                  << " q_goal=" << config_.prepared_pose.transpose() << std::endl;
    }

    void OnExit() {
        queued_recovery_mode_ = 0;
        reference_motion_ = 0;
        reference_pending_ = false;
        reference_cancelled_->store(true);
        const pid_t capture_pid = reference_pid_->load();
        if (capture_pid > 0) kill(capture_pid, SIGTERM);
        EndChunkSession();
        DisableTaskInput();
        active_task_id_.reset();
        returning_ = false;
    }

    void Run() {
        GetProprioceptiveData();

        if (!prepare_motion_done_) {
            RunPrepare();
            if (!prepare_motion_done_) return;
        }

        if (returning_) RunReturn();
        else if (chunk_infer_) RunInfer();
        else RunIdle();
    }

    bool LoseControlJudge() { return false; }

    StateName GetNextStateName() {
        if (uc_ptr_->GetUserCommand()->safe_control_mode != 0) {
            return StateName::kJointDamping;
        }

        if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::JointDamping)) {
            return StateName::kJointDamping;
        }else if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::WaitingForStand)) {
            return StateName::kIdle;
        } else if (uc_ptr_->GetUserCommand()->target_mode >= uint8_t(RobotMotionState::SkillBridge) &&
                   uc_ptr_->GetUserCommand()->target_mode <= uint8_t(RobotMotionState::Recovery8)) {
            // Queue the bridge transition until preparation/return finishes.
            // During inference, require an explicit stop before accepting it.
            if (chunk_infer_) {
                uc_ptr_->GetUserCommand()->target_mode = uint8_t(RobotMotionState::ChunkControl);
                std::cout << "[ChunkControl] stop inference with v before entering skill bridge" << std::endl;
                return StateName::kChunkControl;
            }
            if (cm1_skill::RecoveryTransitionBlocked(prepare_motion_done_, returning_, reference_pending_, reference_motion_)) {
                if (queued_recovery_mode_ != uc_ptr_->GetUserCommand()->target_mode) {
                    queued_recovery_mode_ = uc_ptr_->GetUserCommand()->target_mode;
                    std::cout << "[Recovery] queued state=" << int(queued_recovery_mode_) << "; waiting for active motion/capture" << std::endl;
                }
                return StateName::kChunkControl;
            }
            return static_cast<StateName>(uc_ptr_->GetUserCommand()->target_mode);
        } else if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::Reset)) {
            return StateName::kReset;
        }
        return StateName::kChunkControl;
    }

private:
    static float GripperOpenPosition() { return Trajectory::TELEOP_GRIPPER_JOINT_MIN; }
    static float GripperClosedPosition() { return Trajectory::TELEOP_GRIPPER_JOINT_MAX; }
    static float GripperLowerLimit() { return std::min(GripperOpenPosition(), GripperClosedPosition()); }
    static float GripperUpperLimit() { return std::max(GripperOpenPosition(), GripperClosedPosition()); }

    bool ArmJointsWithinLimits() const {
        if (joint_pos_.size() < 7) return false;
        for (int i = 0; i < std::min<int>(6, cp_ptr_->arm_joint_lower_.size()); ++i) {
            if (joint_pos_(i) < cp_ptr_->arm_joint_lower_(i) - kLimitMargin ||
                joint_pos_(i) > cp_ptr_->arm_joint_upper_(i) + kLimitMargin) {
                return false;
            }
        }
        return true;
    }

    void GetProprioceptiveData() {
        run_time_ = ri_ptr_->GetInterfaceTimeStamp();
        joint_pos_ = ri_ptr_->GetJointPosition();
        joint_vel_ = ri_ptr_->GetJointVelocity();
        joint_tau_ = ri_ptr_->GetJointTorque();
    }

    Eigen::Matrix<float, 6, 1> UpdateGravityTorque() {
        arm_ptr_->Update(joint_pos_.segment(0, 6), joint_vel_.segment(0, 6));
        return arm_ptr_->GetTorPlan();
    }

    void FillGripperCommand(float pos, float vel, float kp, float kd) {
        joint_cmd_(6, 0) = (reference_motion_ != 0 || reference_pending_ || returning_) ? 8.f : kp;
        joint_cmd_(6, 1) = pos;
        joint_cmd_(6, 2) = (reference_motion_ != 0 || reference_pending_ || returning_) ? .3f : kd;
        joint_cmd_(6, 3) = vel;
        joint_cmd_(6, 4) = 0.f;
    }

    void SendJ2JCommand(const VecXf& start, const VecXf& goal, float duration, float t, bool move_gripper = false) {
        const Eigen::Matrix<float, 6, 1> gravity = UpdateGravityTorque();
        const float limit = kGravityFfLimitNm;
        joint_cmd_.setZero();
        joint_cmd_.col(0) = cp_ptr_->arm_kp;
        joint_cmd_.col(2) = cp_ptr_->arm_kd;
        for (int i = 0; i < 6; ++i) {
            joint_cmd_(i, 1) = GetCubicSplinePos(start(i), 0., goal(i), 0, t, duration);
            joint_cmd_(i, 3) = GetCubicSplineVel(start(i), 0., goal(i), 0, t, duration);
            joint_cmd_(i, 4) = std::clamp(gravity(i), -limit, limit);
        }
        if (move_gripper) {
            gripper_hold_pos_ = GetCubicSplinePos(start(6), 0., goal(6), 0., t, duration);
            FillGripperCommand(gripper_hold_pos_, GetCubicSplineVel(start(6), 0., goal(6), 0., t, duration), kGripperKp, kGripperKd);
        } else FillGripperCommand(gripper_hold_pos_, 0.f, kGripperKp, kGripperKd);
        ri_ptr_->SetJointCommand(joint_cmd_);
    }

    void SendHoldCommand(const VecXf& position) {
        const Eigen::Matrix<float, 6, 1> gravity = UpdateGravityTorque();
        joint_cmd_.setZero();
        joint_cmd_.col(0) = cp_ptr_->arm_kp;
        joint_cmd_.col(1) = position;
        joint_cmd_.col(2) = cp_ptr_->arm_kd;
        joint_cmd_.col(4).segment(0, 6) = gravity;
        FillGripperCommand(gripper_hold_pos_, 0.f, kGripperKp, kGripperKd);
        ri_ptr_->SetJointCommand(joint_cmd_);
    }

    void OnMonitorSuccess(const std_msgs::msg::Int64MultiArray* message) {
        if (!message) return;
        const auto& data = message->data();
        if (data.size() != 2 || data[0] <= 0) return;
        std::lock_guard<std::mutex> lock(monitor_mutex_);
        if (data[0] == monitor_session_[0] && data[1] == monitor_session_[1])
            monitor_succeeded_ = true;
    }

    void PublishMonitorSession(bool start) {
        const auto session_id = static_cast<int64_t>(session_counter_);
        const auto task_id = static_cast<int64_t>(*active_task_id_);
        {
            std::lock_guard<std::mutex> lock(monitor_mutex_);
            monitor_session_ = start ? std::array<int64_t, 2>{session_id, task_id}
                                     : std::array<int64_t, 2>{};
            monitor_succeeded_ = false;
        }
        std_msgs::msg::Int64MultiArray message;
        message.data() = {session_id, task_id, start ? 1 : 0};
        std::cout <<"pubpub" << std::endl;
        if (!monitor_session_pub_->Write(&message))
            std::cerr << "[ChunkControl] task monitor publication failed, session="
                      << session_counter_ << " start=" << start << std::endl;
    }

    bool MonitorSucceeded() {
        std::lock_guard<std::mutex> lock(monitor_mutex_);
        return monitor_succeeded_;
    }

    void DisableTaskInput() {
        uc_ptr_->SetTaskRunning(false);
        uc_ptr_->SetTaskInputEnabled(false);
    }

    void PublishTaskResult(bool success) {
        task_result_pub_->data_->value(success ? 1 : 0);
        task_result_pub_->Write();
        uc_ptr_->SetTaskInputEnabled(true);
    }

    void BeginInference() {
        task_success_ = false;
        task_start_time_ = std::chrono::steady_clock::now();
        chunk_infer_ = true;
        uc_ptr_->SetTaskRunning(true);
        action_controller_->BeginSession(++session_counter_, run_time_, joint_pos_);
        client_->OpenSession(session_counter_);
        request_inflight_ = false;
        PublishMonitorSession(true);
        std::cout << "[ChunkControl] inference session=" << session_counter_ << std::endl;
    }

    void RunPrepare() {
        const float t = run_time_ - prepare_start_time_;
        if (t < kPrepareDurationS) {
            SendJ2JCommand(joint_pos_init_, config_.prepared_pose, kPrepareDurationS, t);
            return;
        }
        prepare_motion_done_ = true;
        uc_ptr_->SetTaskInputEnabled(true);
        std::cout << "[ChunkControl] prepare motion done\n";
    }

    void RunIdle() {
        if (reference_motion_ != 0) {
            const auto seq = uc_ptr_->GetUserCommand()->policy_replay_toggle_seq;
            if (seq != last_replay_toggle_seq_) {
                last_replay_toggle_seq_ = seq;
                active_task_id_.reset();
                if (reference_motion_ == 4) {
                    active_task_id_ = static_cast<types::TaskId>(config_.client.action_code);
                    recovery_reference_path.clear();
                    uc_ptr_->SetTaskInputEnabled(false);
                    StartReferenceMotion(1);
                } else StartReferenceMotion(3);
            }
            if (reference_motion_ == 4) { SendHoldCommand(reference_goal_); return; }
            const float elapsed = run_time_ - reference_motion_start_;
            const float duration = std::max(4.f, 1.5f * (reference_goal_ - reference_motion_q_).cwiseAbs().maxCoeff() / .2f);
            SendJ2JCommand(reference_motion_q_, reference_goal_, duration, std::min(elapsed, duration), true);
            if (elapsed < duration) return;
            const bool settled = cm1_skill::ObservationFeedbackSettled(joint_pos_, joint_vel_, reference_goal_);
            if (!settled) reference_stable_ = -1.;
            else if (reference_stable_ < 0.) reference_stable_ = run_time_;
            if (!settled || run_time_ - reference_stable_ < .2) {
                if (elapsed > duration + 8.) {
                    active_task_id_.reset();
                    reference_motion_ = 4;
                    uc_ptr_->SetTaskInputEnabled(true);
                    LogObservationFailure("observation move did not settle; v retries observation, digits select recovery", reference_goal_);
                }
                return;
            }
            if (reference_motion_ == 4) return;
            const int phase = reference_motion_;
            reference_motion_ = 0;
            if (phase == 1) {
                try { StartReferenceCapture(); }
                catch (const std::exception& error) {
                    active_task_id_.reset();
                    std::cerr << "[DoorReference] " << error.what() << std::endl;
                    StartReferenceMotion(3);
                }
            } else {
                uc_ptr_->SetTaskInputEnabled(true);
                if (active_task_id_) BeginInference();
            }
            return;
        }
        SendHoldCommand(reference_pending_ ? ObservationPose() : config_.prepared_pose);
        const auto seq = uc_ptr_->GetUserCommand()->policy_replay_toggle_seq;
        auto task_id = uc_ptr_->TakeTaskRequest();
        if (reference_pending_) {
            if (seq != last_replay_toggle_seq_) {
                last_replay_toggle_seq_ = seq;
                reference_pending_ = false;
                active_task_id_.reset();
                uc_ptr_->SetTaskInputEnabled(true);
                reference_cancelled_->store(true);
                const pid_t capture_pid = reference_pid_->load();
                if (capture_pid > 0) kill(capture_pid, SIGTERM);
                StartReferenceMotion(3);
                std::cout << "[DoorReference] capture cancelled" << std::endl;
                return;
            }
            if (reference_job_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
            const int result = reference_job_.get();
            reference_pending_ = false;
            if (result != 0 || !std::filesystem::exists(reference_output_) ||
                (joint_pos_.head<6>() - reference_q_.head<6>()).cwiseAbs().maxCoeff() > .005f ||
                joint_vel_.head<6>().cwiseAbs().maxCoeff() > .02f) {
                active_task_id_.reset();
                uc_ptr_->SetTaskInputEnabled(true);
                StartReferenceMotion(3);
                std::cerr << "[DoorReference] capture failed or observation pose changed; press v to retry" << std::endl;
                return;
            }
            recovery_reference_path = reference_output_;
            std::cout << "[DoorReference] saved " << recovery_reference_path << std::endl;
            const auto target = uc_ptr_->GetUserCommand()->target_mode;
            if (target >= uint8_t(RobotMotionState::SkillBridge) && target <= uint8_t(RobotMotionState::Recovery8)) {
                active_task_id_.reset();
                return;
            }
            StartReferenceMotion(3);
            return;
        }
        if (seq != last_replay_toggle_seq_) {
            last_replay_toggle_seq_ = seq;
            if (!task_id)
                task_id = static_cast<types::TaskId>(config_.client.action_code);
        }
        if (!task_id) return;
        uc_ptr_->SetTaskInputEnabled(false);
        if (joint_vel_.head<6>().cwiseAbs().maxCoeff() > .02f) {
            std::cout << "[DoorReference] observation not stable; press v after settling" << std::endl;
            uc_ptr_->SetTaskInputEnabled(true);
            return;
        }
        active_task_id_ = task_id;
        std::cout << "[ChunkControl] received task=" << static_cast<int>(*active_task_id_) << std::endl;
        recovery_reference_path.clear();
        try { StartReferenceMotion(1); }
        catch (const std::exception& error) {
            recovery_reference_path.clear();
            reference_pending_ = false;
            active_task_id_.reset();
            uc_ptr_->SetTaskInputEnabled(true);
            std::cerr << "[DoorReference] " << error.what() << std::endl;
        }
    }

    void StartReferenceCapture() {
        recovery_reference_path.clear();
        if (reference_job_.valid() && reference_job_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
            active_task_id_.reset();
            uc_ptr_->SetTaskInputEnabled(true);
            return;
        }
        char directory[] = "/tmp/cm1-door-reference-XXXXXX";
        if (!mkdtemp(directory)) throw std::runtime_error("cannot create reference directory");
        const auto dir = std::filesystem::path(directory);
        reference_output_ = (dir / "reference.json").string();
        reference_q_ = joint_pos_;
        nlohmann::json snapshot;
        std::ifstream calibration("../config/wrist_cam_tf.json");
        const auto wrist = nlohmann::json::parse(calibration).at("wrist");
        Eigen::Matrix4d transform;
        for (int i=0;i<4;++i) for (int j=0;j<4;++j) transform(i,j)=wrist.at(i).at(j).get<double>();
        transform = (reference_kinematics_->J6Transform(joint_pos_.head<6>()) * transform).eval();
        for (int i=0;i<4;++i) {
            snapshot["base_from_camera"].push_back({transform(i,0),transform(i,1),transform(i,2),transform(i,3)});
        }
        snapshot["grasp_x"] = .01;
        snapshot["grasp_y"] = -.05;
        snapshot["radius"] = .08;
        snapshot["angle"] = 1.5707963267948966;
        snapshot["round_id"] = dir.filename().string();
        snapshot["calibration"] = wrist;
        for (int i=0;i<7;++i) snapshot["capture_q"].push_back(joint_pos_(i));
        const auto input = (dir / "snapshot.json").string();
        std::ofstream(input) << snapshot.dump();
        auto executable = std::filesystem::canonical("/proc/self/exe");
        auto root = executable.parent_path().parent_path().parent_path().parent_path().parent_path();
        const std::string script = (root / "cm1_api/capture_door_reference.sh").string();
        const std::string output = reference_output_;
        reference_cancelled_->store(false);
        const auto cancelled = reference_cancelled_;
        const auto job_pid = reference_pid_;
        reference_job_ = std::async(std::launch::async, [script,input,output,job_pid,cancelled] {
            if (cancelled->load()) return -1;
            pid_t pid;
            char* args[] = {const_cast<char*>("bash"),const_cast<char*>(script.c_str()),const_cast<char*>(input.c_str()),const_cast<char*>(output.c_str()),nullptr};
            const int error = posix_spawnp(&pid,"bash",nullptr,nullptr,args,environ);
            if (error) return error;
            job_pid->store(pid);
            if (cancelled->load()) kill(pid, SIGTERM);
            int status;
            while (waitpid(pid,&status,0)<0) { if (errno!=EINTR) { job_pid->store(-1); return -1; } }
            job_pid->store(-1);
            return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
        });
        reference_pending_ = true;
        std::cout << "[DoorReference] capturing at held observation pose" << std::endl;
    }

    void EndChunkSession() {
        uc_ptr_->SetTaskRunning(false);
        if (chunk_infer_) {
            client_->CloseSession();
            PublishMonitorSession(false);
        }
        action_controller_->EndSession();
        chunk_infer_ = request_inflight_ = false;
    }

    void FinishInference(bool success) {
        task_success_ = success;
        gripper_hold_pos_ = std::clamp(joint_pos_(6), GripperLowerLimit(), GripperUpperLimit());
        EndChunkSession();
        returning_ = true;
        return_stable_since_ = -1.;
        return_start_time_ = std::chrono::steady_clock::now();
        return_start_q_ = joint_pos_;
        SendHoldCommand(return_start_q_);
        std::cout << "[ChunkControl] return start=" << return_start_q_.transpose()
                  << " goal=" << config_.prepared_pose.transpose() << std::endl;
    }

    void RunInfer() {
        // 键盘 v 与 DDS 任务码 0 共用中止回位流程。
        const auto seq = uc_ptr_->GetUserCommand()->policy_replay_toggle_seq;
        const bool stop_requested = uc_ptr_->TakeTaskStopRequest();
        if (stop_requested || seq != last_replay_toggle_seq_) {
            last_replay_toggle_seq_ = seq;
            FinishInference(false);
            return;
        }

        const double now = run_time_;
        const auto control = action_controller_->Update(now, joint_pos_, client_->TakeChunk());
        if (control.chunk_received) request_inflight_ = false;
        if (!control.error.empty()) std::cout << "[ChunkControl] control: " << control.error << '\n';
        if (control.status == VlaControlStatus::kFault) {
            FinishInference(false);
            return;
        }
        if (/* active_task_id_ == types::TaskId::kVlaLongTask && */
            MonitorSucceeded() ||
            std::chrono::duration<double>(std::chrono::steady_clock::now() - task_start_time_).count() >= config_.long_task_timeout_s) {
            FinishInference(true);
            return;
        }
        RequestChunk(now);
        if (control.status == VlaControlStatus::kWaiting) {
            const VecXf hold_position = joint_cmd_.col(1);
            SendHoldCommand(hold_position);
            return;
        }
        SendInferCommand(control);
    }

    void RequestChunk(double now) {
        if (request_inflight_ && now - request_time_ >= config_.client.request_timeout_ms / 1000.0)
            request_inflight_ = false;
        if (request_inflight_ || !action_controller_->NeedsChunk()) return;
        VlaChunkRequest request;
        request.session_id = session_counter_;
        request.action_code = static_cast<int>(*active_task_id_);
        request.control_tick = action_controller_->CurrentTick();
        request.measured = action_controller_->NormalizeAction(joint_pos_);
        request.arm_torque = joint_tau_.head<6>();
        client_->SubmitRequest(std::move(request));
        request_inflight_ = true;
        request_time_ = now;
    }

    void SendInferCommand(const VlaControlResult& control) {
        const auto gravity = UpdateGravityTorque();
        joint_cmd_.setZero();
        joint_cmd_.col(0) = cp_ptr_->arm_kp;
        joint_cmd_.col(2) = cp_ptr_->arm_kd;
        joint_cmd_.col(1) = control.position;
        joint_cmd_.col(3) = control.velocity;
        joint_cmd_.col(4).head<6>() = gravity.cwiseMax(-kGravityFfLimitNm).cwiseMin(kGravityFfLimitNm);
        // 本阶段仅保留软保持，接触夹持留待后续。
        joint_cmd_(6, 0) = kGripperKp;
        joint_cmd_(6, 2) = kGripperKd;
        ri_ptr_->SetJointCommand(joint_cmd_);
    }

    void RunReturn() {
        const float t = std::chrono::duration<float>(std::chrono::steady_clock::now() - return_start_time_).count();
        // const bool long_task = active_task_id_ == types::TaskId::kVlaLongTask;
        const float hold_s = 0.25f;
        const float settle_s = 1.f;
        const float gripper_goal = std::clamp(config_.prepared_pose(6), GripperLowerLimit(), GripperUpperLimit());
        const float gripper_start = std::clamp(return_start_q_(6), GripperLowerLimit(), GripperUpperLimit());
        const float gripper_speed = 3.f;
        gripper_hold_pos_ = gripper_start + std::clamp(gripper_goal - gripper_start, -gripper_speed * t, gripper_speed * t);
        if (t < hold_s) {
            SendJ2JCommand(return_start_q_, return_start_q_, kReturnDurationS, 0.f);
            return;
        }
        if (t < hold_s + kReturnDurationS + settle_s) {
            SendJ2JCommand(return_start_q_, config_.prepared_pose, kReturnDurationS,
                           std::min(t - hold_s, kReturnDurationS));
            return;
        }
        SendHoldCommand(config_.prepared_pose);
        const bool settled = cm1_skill::ObservationFeedbackSettled(joint_pos_, joint_vel_, config_.prepared_pose);
        if (!settled) return_stable_since_ = -1.;
        else if (return_stable_since_ < 0.) return_stable_since_ = run_time_;
        if (!settled || run_time_ - return_stable_since_ < .2) {
            if (t > hold_s + kReturnDurationS + settle_s + 8.f) {
                LogObservationFailure("return did not settle; digits select recovery from current feedback", config_.prepared_pose);
                reference_goal_ = config_.prepared_pose;
                reference_motion_ = 4;
                returning_ = false;
                active_task_id_.reset();
                uc_ptr_->SetTaskInputEnabled(true);
            }
            return;
        }
        PublishTaskResult(task_success_);
        std::cout << "[ChunkControl] task=" << static_cast<int>(*active_task_id_) << " result=" << (task_success_ ? 1 : 0) << std::endl;
        active_task_id_.reset();
        returning_ = false;
        last_replay_toggle_seq_ = uc_ptr_->GetUserCommand()->policy_replay_toggle_seq;
        std::cout << "[ChunkControl] return motion done\n";
    }
};
};  // namespace manipulator

#endif  // CHUNK_CONTROL_STATE_HPP_
